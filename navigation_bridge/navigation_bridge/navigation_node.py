import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time
from rclpy.duration import Duration


import math
from time import sleep
from enum import Enum

from geometry_msgs.msg import Twist, PoseStamped, Pose
from nav_msgs.msg import Odometry
from robot_7wa.action import Navigate  


class ControllerMode(Enum):
    """ Control Modes Classes """
    IDLE           = 0
    HEADING_ALIGN  = 1
    KANAYAMA_TRACK = 2
    FINAL_ALIGN    = 3
    COMPLETED      = 4


# QoS profile
qos_profile = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.BEST_EFFORT
)


class KanayamaController(Node):
    def __init__(self):
        super().__init__('kanayama_controller')
        
        # Paramètres
        self.declare_parameters(
            namespace='',
            parameters=[
                ('k_theta', 4.0),      # Gain en mode Heading
                ('k1', 2.5),           # Gain Kx      
                ('k2', 2.5),           # Gain Ky
                ('k3', 2.5),           # Gain theta
                ('theta_enter', 0.5),  # Seuil pour entrer dans le mode Track
                ('theta_exit', 0.03),   # Seuil pour entrer dans le mode Heading
                ('v_max', 1.0),        # Vitesse Linéaire Maximale (Saturation)
                ('w_max', 1.5),        # Vitesse Angulaire Maximale (Saturatin)
                ('Vmax', 0.35),         # Vitesse Linéaire Maximale pour la planification 
                ('Amax', 0.4),         # Accéleratiion Linéaire Maximale pour la planification
                ('seuil', 0.005),       # Seuil pour Sortir du mode Track
                ('eps', 0.002)          # Exit condition
            ]
        )
        
        # Récupération des paramètres
        self.k_theta : float    = self.get_parameter('k_theta').value
        self.k1 : float         = self.get_parameter('k1').value
        self.k2 : float         = self.get_parameter('k2').value
        self.k3 : float         = self.get_parameter('k3').value

        # in rad
        self.theta_enter : float    = self.get_parameter('theta_enter').value
        self.theta_exit : float     = self.get_parameter('theta_exit').value

        # for saturation
        self.v_max : float  = self.get_parameter('v_max').value
        self.w_max : float  = self.get_parameter('w_max').value

        # espilon
        self.eps : float    = self.get_parameter('eps').value

        # for trajectory planning
        self.Vmax : float   = self.get_parameter('Vmax').value
        self.Amax : float   = self.get_parameter('Amax').value

        self.seuil : float          = self.get_parameter('seuil').value
        
        # État Actuel du robot 
        self.x : float      = 0.0
        self.y : float      = 0.0
        self.theta : float  = 0.0
        self.w : float      = 0.0
        self.v : float      = 0.0

        
        # Pose Cible (Initialisé par l'action)
        self.x_target : float       = 0.0
        self.y_target : float       = 0.0
        self.theta_target : float   = 0.0
        
        # Point de départ de la trajectoire
        self.x_start : float    = 0.0
        self.y_start : float    = 0.0
        self.start_time : Time = Time()
        
        # Paramètres trajectoire
        self.traj_time : Time   = Time()
        self.L : float          = 0.0
        self.L_traj : float     = 0.0
        self.theta_ref : float  = 0.0
        self.ux : float         = 0.0
        self.uy : float         = 0.0
        self.t_acc : float      = self.Vmax / self.Amax
        self.s_acc : float      = 0.5 * self.Amax * (self.t_acc**2)
        
        # Signal de commande
        self.v_cmd : float  = 0.0
        self.w_cmd : float  = 0.0
        
        self.mode : ControllerMode = ControllerMode.IDLE

        self.busy_executing_goal : bool = False

        # in Hz
        self.execute_frequency : float = 0.5

        # Variable pour message de résultat
        self.result = Navigate.Result()
        
        # Subscriber odométrie
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odometry/filtered',
            self.odom_callback,
            qos_profile
        )
        
        # Publisher commande vitesse
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # Serveur d'actions
        self.action_server = ActionServer(
            self,
            Navigate,
            'navigate',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback 
        )

        self.get_logger().info('Kanayama Controller avec action "navigate" démarré')

    
    # ------------------------------------------------------
    # CALLBACKS
    # ------------------------------------------------------
    
    def odom_callback(self, msg):
        """
        Callback Function for Odometry subscriber.

        Nav_msgs/Odometry Message Definition:   \\
        // ---------------- //                  \\
        std_msgs/Header header                  \\
        string child_frame_id                   \\
        geometry_msgs/PoseWithCovariance pose   \\
        geometry_msgs/TwistWithCovariance twist \\
        // --------------- //
        return: None
        """

        # Pose 
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        try:
            self.theta = 2 * math.atan(q.z / q.w) # Calcul de theta
        except ZeroDivisionError:
            self.theta = math.pi if q.z > 0 else -math.pi

        # Twist
        self.v = msg.twist.twist.linear.x
        self.w = msg.twist.twist.angular.z

        # Control
        self.control_callback()
        return

    def goal_callback(self, goal_request : Navigate.Goal) -> GoalResponse:
        """
        Callback Function for Send_Goal Request, accept if not busy.
        """
        self.get_logger().info("Goal request Catched")

        if self.busy_executing_goal:
            self.get_logger().info("Goal request Rejected")
            return GoalResponse.REJECT

        self.get_logger().info("Goal request Accepted")
        self.busy_executing_goal = True
        
        return GoalResponse.ACCEPT
    
    async def execute_callback(self, goal_handle : ServerGoalHandle):
        """
        Callback function for Executing Navigation.
        """

        # Setting new goal
        self.x_target = goal_handle.request.target_pose.position.x 
        self.y_target = goal_handle.request.target_pose.position.y
        q = goal_handle.request.target_pose.orientation
        self.theta_target = 2 * math.atan2(q.z, q.w)
            
        self.get_logger().info('Nouveau goal raccépté, cible: (%.2f, %.2f, %.2frad)' % (
            self.x_target, self.y_target, self.theta_target
        ))

        # Initialiser la trajectoire
        self.start_new_trajectory()

        self.start_time = self.get_clock().now()
        
        while rclpy.ok(): 
            # Publishing to the feedback topic
            feedback = Navigate.Feedback()
            dx = self.x_target - self.x
            dy = self.y_target - self.y
            feedback.distance_to_goal = math.hypot(dx, dy)
            goal_handle.publish_feedback(feedback)

            # cancel support
            if goal_handle.is_cancel_requested:
                self.v_cmd = 0.0
                self.w_cmd = 0.0
                self.publish_cmd_vel() 

                self.mode = ControllerMode.IDLE

                self.get_logger().info('Goal cancelled by client')

                self.finish_goal(success=False, message='Goal cancelled by client')

                goal_handle.canceled()
                return self.result

            # logging switch case
            match self.mode:
                case ControllerMode.HEADING_ALIGN:
                    self.get_logger().info('Mode: ALIGN , Heading: %.2frad, Seuil de sortie: %.2frad' % (self.theta, self.theta_exit))
                case ControllerMode.FINAL_ALIGN:
                    self.get_logger().info('Mode: FINAL ALIGN , Heading: %.2frad, Seuil de sortie: %.2frad' % (self.theta, self.theta_exit))
                case ControllerMode.KANAYAMA_TRACK:
                    self.get_logger().info('Mode: TRACK , time: %.2fs, v_cmd: %.2fm/s, w_cmd: %.2frad/s, L: %.2fm' % ((self.get_clock().now() - self.traj_time).nanoseconds / 1e9, self.v_cmd, self.w_cmd, self.L))
                case ControllerMode.COMPLETED:
                    if self.result.success:
                        self.get_logger().info('Mode: COMPLETED, objectif atteint')
                        goal_handle.succeed()
                    else:
                        self.get_logger().info('Mode: COMPLETED, objectif non atteint')
                        goal_handle.succeed()

                    self.mode = ControllerMode.IDLE   
                    return self.result
                case _:
                    self.get_logger().info('Mode: {self.mode.name}')

            sleep(self.execute_frequency)

        self.result.message = "Executed interpted rclpy.ok() returned False"
        return self.result

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Cancel Request catched')
        return CancelResponse.ACCEPT
    
    # ------------------------------------------------------
    # FONCTIONS DE CONTRÔLE
    # ------------------------------------------------------
    
    def start_new_trajectory(self):
        """
        Initialize trajectory parameters
        """
        # Set Starting Point
        self.x_start = self.x
        self.y_start = self.y    
        
        self.mode = ControllerMode.HEADING_ALIGN
        
        # Distance Calculation
        dx = self.x_target - self.x_start
        dy = self.y_target - self.y_start
        self.L_traj = self.L = math.hypot(dx, dy)
        
        if self.L >= self.seuil:
            # Direction vector Calculation
            self.ux = dx / self.L 
            self.uy = dy / self.L 
        else:
            # Position already reached
            self.get_logger().info('Objectif déjà atteint en position')
            self.mode = ControllerMode.FINAL_ALIGN


            return
        
        self.theta_ref = math.atan2(dy, dx)
        
        self.mode = ControllerMode.HEADING_ALIGN
        
        self.get_logger().info(f'Trajectoire calculée: L={self.L:.2f}m, θ={self.theta_ref:.2f}rad')
        self.get_logger().info('Mode: HEADING_ALIGN (alignement en cours)')

        self.traj_time = self.get_clock().now() 
        return
    
    def wrap_angle(self, angle):
        return ((angle + math.pi) % (2 * math.pi)) - math.pi
    
    def trapezoid_profile(self, t : Duration):
        t = t.nanoseconds * 1e-9
        if self.L_traj >= 2 * self.s_acc:
            # Trapezoid Case
            t_const = (self.L_traj - 2 * self.s_acc) / self.Vmax
            T_total = 2 * self.t_acc + t_const

            if t <= 0.0:
                # before t = 0
                v = 0.0
                s = 0.0

            elif t <= self.t_acc:
                # acceleration
                v = self.Amax * t
                s = 0.5 * self.Amax * (t**2)

            elif t <= self.t_acc + t_const:
                # Constant velocity

                v = self.Vmax
                s = self.s_acc + self.Vmax * (t - self.t_acc)

            elif t <= T_total:
                # decceleration
                tau = T_total - t
                v = self.Amax * tau
                s = self.L_traj - 0.5 * self.Amax * tau**2

            else:
                # after t > T_total
                v = 0.0
                s = self.L_traj

        else:
            # Triangular Case
            Vm = math.sqrt(self.Amax * self.L_traj)
            t_acc = Vm / self.Amax
            T_total = 2 * t_acc

            if t <= 0.0:
                # before t = 0
                v = 0.0
                s = 0.0

            elif t < t_acc:
                # acceleration
                v = self.Amax * t
                s = 0.5 * self.Amax * t**2

            elif t <= T_total:
                # decceleration
                tau = T_total - t
                v = self.Amax * tau
                s = self.L_traj - 0.5 * self.Amax * tau**2
            else:
                # t >= t_total
                v = 0.0
                s = self.L_traj

        return s, v
    
    def finish_goal(self, success=True, message='Goal Reached !'):
        """ Termine le goal actuel avec le résultat. """
        # Reset flags 
        self.busy_executing_goal = False

        # Compute totale time taken for the trajectory
        total_time = (self.get_clock().now() - self.start_time).nanoseconds / 1e9

        # Set mode to COMPLETED and fill result
        self.mode = ControllerMode.COMPLETED

        self.result.success = success
        self.result.message = message
        self.result.total_time = total_time

        self.get_logger().info(f'Goal terminé: success={success}, message="{message}", total_time={total_time:.2f}s')
    
        return 

    def control_callback(self):
        """
        Control loop
        """
        # Calculation of errors
        e_theta = self.wrap_angle(self.theta_ref - self.theta)
        dx = self.x_target - self.x
        dy = self.y_target - self.y
        self.L = math.hypot(dx, dy)
        
        match self.mode:
            case ControllerMode.IDLE | ControllerMode.COMPLETED:
                self.v_cmd = 0.0
                self.w_cmd = 0.0
                self.publish_cmd_vel()
                return
            
            case ControllerMode.HEADING_ALIGN:
                # Default Controller
                self.v_cmd = 0.0
                self.w_cmd = self.k_theta * e_theta 

                # Exit Condition to enter Kanayama Track
                if abs(e_theta) < self.theta_exit:

                    # Stops the robot
                    self.v_cmd = 0.0
                    self.w_cmd = 0.0
                    self.publish_cmd_vel()

                    if abs(self.w) < self.eps:
                        # Set Starting point  (This code works only if we return from kanyama TRACK)
                        self.x_start = self.x
                        self.y_start = self.y

                        try:
                            self.ux = dx / self.L
                            self.uy = dy / self.L
                            self.L_traj = self.L
                            self.mode = ControllerMode.KANAYAMA_TRACK
                            self.get_logger().info('Alignement atteint! Nouvelle trajectoire calculée, mode KANAYAMA_TRACK')
                            self.theta_ref = math.atan2(dy, dx)
                            self.traj_time = self.get_clock().now() 
                        except ZeroDivisionError:
                            # should be impossible cause self.L = 0 => final align
                            self.mode = ControllerMode.FINAL_ALIGN
                            self.get_logger().info('Position atteinte! mode FINAL ALIGN')
                            self.ux = 0.0
                            self.uy = 0.0

                    return                    

            case ControllerMode.KANAYAMA_TRACK:
                # Update time and compute reference point on the trajectory
                s_ref, v_ref = self.trapezoid_profile((self.get_clock().now() - self.traj_time))

                ref_x = self.x_start + self.ux * s_ref
                ref_y = self.y_start + self.uy * s_ref

                # Compute Errors (in odom frame)
                dxx = ref_x - self.x
                dyy = ref_y - self.y

                # Compute Errors (in base frame)
                ex = math.cos(self.theta) * dxx + math.sin(self.theta) * dyy
                ey = -math.sin(self.theta) * dxx + math.cos(self.theta) * dyy

                
                # Kamayama Controller (Default)
                self.v_cmd = v_ref * math.cos(e_theta) + self.k1 * ex
                self.w_cmd = v_ref * self.k2 * ey + self.k3 * math.sin(e_theta)
                
                # Heading Correction (Special) 
                if abs(e_theta) > self.theta_enter:
                    # Stops the robot
                    self.v_cmd = 0.0
                    self.w_cmd = 0.0
                    self.publish_cmd_vel()

                    self.mode = ControllerMode.HEADING_ALIGN
                    self.get_logger().warning('Désalignement! Retour en mode HEADING_ALIGN')
                    self.v_cmd = 0.0
                    self.w_cmd = self.k_theta * math.sin(e_theta)

                # Exit Condition (to Final Align)
                elif (abs(ex) < self.seuil and v_ref == 0.0 and s_ref == self.L_traj):
                    # Stops the robot
                    self.v_cmd = 0.0
                    self.w_cmd = 0.0
                    self.publish_cmd_vel()

                    if abs(self.v) < self.eps:
                        self.mode = ControllerMode.FINAL_ALIGN
                        self.get_logger().info('Position atteinte, alignement final...')

                    return
                
            case ControllerMode.FINAL_ALIGN:
                e_theta_final = self.wrap_angle(self.theta_target - self.theta)

                # Default Controller
                self.v_cmd = 0.0
                self.w_cmd = self.k_theta * e_theta_final

                # Finish Goal if already aligned
                if abs(e_theta_final) < self.theta_exit:
                    self.v_cmd = 0.0
                    self.w_cmd = 0.0
                    self.publish_cmd_vel()
                    if abs(self.w) < self.eps:
                        self.get_logger().info('Alignement final atteint, objectif terminé')
                        if self.L < self.seuil:
                            self.finish_goal(success=True, message='Goal reached')
                        else:
                            self.finish_goal(success=False, message='Goal not reached, y position error too high')
                    return

        # Saturation des commandes        
        self.v_cmd = max(min(self.v_cmd, self.v_max), -self.v_max)
        self.w_cmd = max(min(self.w_cmd, self.w_max), -self.w_max)

        self.publish_cmd_vel()

        return
    
    def publish_cmd_vel(self):
        twist_msg = Twist()
        twist_msg.linear.x = float(self.v_cmd)
        twist_msg.angular.z = float(self.w_cmd)
        self.cmd_vel_pub.publish(twist_msg)
        return

def main(args=None):
    rclpy.init(args=args)
    controller = KanayamaController()
    executor = MultiThreadedExecutor()
    try:
        rclpy.spin(controller, executor=executor)
    except KeyboardInterrupt:
        controller.get_logger().info('Arrêt du contrôleur (KeyboardInterrupt)')
    finally:
        twist_msg = Twist()
        controller.cmd_vel_pub.publish(twist_msg) 
        rclpy.shutdown()
