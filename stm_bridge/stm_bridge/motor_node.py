import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TwistWithCovarianceStamped, Twist
from robot_7wa.srv import Ping, MotorConfig

from .uart_interface import UARTInterface
from .byte_converter import ByteConverter as bc

CMD_CODE_MAP = {
    "CMD_SET_WHEEL_SPEED" : 0x01, # rpi -> motor
    "CMD_GET_WHEEL_SPEED" : 0x02, # motor -> rpi
    "CMD_PING"            : 0x10, # rpi -> motor
    "CMD_PONG"            : 0x11,
    "CMD_CONFIG"          : 0x03, # rpi -> motor
    "CMD_MOTOR_ENB"       : 0x04,
    "CMD_ERROR"           : 0x40
}

class MotorNode(Node):
    def __init__(self):
        super().__init__("motor_node")

        ## Declare parameters
        # UART
        self.declare_parameter("port", "/dev/ttyAMA0")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("timeout", 0.01) # In Seconds

        # Motor Enable
        self.declare_parameter("motor_enable", True)
        self.declare_parameter("motor_pid_enable", True)

        # Mecanical Parameterds
        self.declare_parameter("wheel_radius", 3.5175) # In centimeter
        self.declare_parameter("length_diff", 30.2) # In centimeter # 30.5 => 30.65 =>
        self.declare_parameter("wheel_radius_coefficient", 0.99) # without units
        
        # Ros parameters
        self.port = self.get_parameter("port").value
        self.baudrate = self.get_parameter("baudrate").value
        self.timeout = self.get_parameter("timeout").value

        self.motor_enable = self.get_parameter("motor_enable").value
        self.pid_enable = self.get_parameter("motor_pid_enable").value
        
        self.R = self.get_parameter("wheel_radius").value * 10**-2    # Convert to meters
        self.L = self.get_parameter("length_diff").value  * 10**-2    # Convert to meters
        self.a = self.get_parameter("wheel_radius_coefficient").value
        self.xvar = (2.50e-5) * 10
        self.yvar = 1.00e-6  # * dehman
        self.zvar = (6.25e-4) * 100

        self.uart = UARTInterface(self.port, self.baudrate, self.timeout, cmap=CMD_CODE_MAP)

        # ROS2 IO
        self.timer_frequency = 50.0 # 20ms
        self.create_subscription(Twist, "cmd_vel", self.set_velocity_callback, 10)
        self.pub_velocity = self.create_publisher(TwistWithCovarianceStamped, "wheel/odom", 10)
        self.timer = self.create_timer(1/self.timer_frequency, self.get_velocity_callback) 


        # Service
        self.create_service(Ping, "motor/ping", self.srv_ping)
        self.create_service(MotorConfig, "motor/config/enable", self.srv_config)

        # Temporary Data
        self.previous_vx : float = 0.0
        self.ax_threshold : float = 3.0
        self.counter : int = 1

        # Log
        self.get_logger().info(f"Motor Node started, Port: {self.port}, Baudrate: {self.baudrate}, Timeout: {self.timeout*1000} ms")


    def get_velocity_callback(self):
        """
        Send a GET_WHEEL_SPEED by UART and publish the measured wheel's speed from UART response

        TwistStampedWithCovariance Message Structure:                                        \\
        // ----------------------- //                                                        \\
        This expresses velocity in free space broken into its linear and angular parts.      \\
        NOTES: Twist has to expressed in Base_link frame                                     \\
        Header                                                                               \\
        Vector3 linear (Right)                                                               \\
        Vector3 angular (Left)                                                               \\
        float64 Covariance[36]                                                               \\
        // ---------------------- // 

        :param self: Self instance of motor_node
        """

        # UART Transmission
        byte_sent : int = self.uart.transmit(CMD_CODE_MAP["CMD_GET_WHEEL_SPEED"], b"")
        if (byte_sent == -1): 
            self.get_logger().warn("Error: Transmitter is busy, from get_Velocity_callback() in motor_node")
            return
        # self.get_logger().info(f"Get_Velocity Request Sent")
        stamp = self.get_clock().now()

        # UART Reception        
        cmd_code, data = self.uart.receive(32)

        # Protocol Error
        match cmd_code:
            case -1:
                self.get_logger().warn(f"Timeout Error {data} bytes read, {byte_sent} bytes sent, from get_Velocity_callback() in motor_node")
                return
            case -2:
                self.get_logger().warn("Packet Error: Incorrect Header, from get_Velocity_callback() in motor_node")
                return 
            case -3:
                self.get_logger().warn("Packet Error: Unknown Command, from get_Velocity_callback() in motor_node")
                return
            case -4:
                self.get_logger().warn("Packet Error: Incorrect Checksum, from get_Velocity_callback() in motor_node")
                return
            case -5:
                self.get_logger().warn("Packet Error: Incorrect Footer, from get_Velocity_callback() in motor_node")
                return
            case _ if cmd_code == CMD_CODE_MAP["CMD_GET_WHEEL_SPEED"]:
                pass
            case _:
                self.get_logger().warn(f"Command Error: Incorrect Command: {cmd_code} Catched, from get_Velocity_callback in motor_node")
                return
        
        
        # Encoder Header
        # self.get_logger().info(f"Get_Velocity Request Received")
        msg = TwistWithCovarianceStamped()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = 'wheel_encoder_link'

        # msg.linear_velocity = bc.bytes_to_float32(data[0:4])
        # msg.angular_velocity = bc.bytes_to_float32(data[4:8])

        # Velocity
        right  = (bc.bytes_to_float32(data[0:4]))*self.R
        left = (bc.bytes_to_float32(data[4:8]))*self.R*self.a

        if (not self.pid_enable): self.get_logger().info(f"Right Wheel Speed (negatif): {right}, Left Wheel Speed: {left}")

        msg.twist.twist.linear.x = (left + right)/2
        msg.twist.twist.linear.y = 0.0
        msg.twist.twist.linear.z = 0.0

        msg.twist.twist.angular.x = 0.0
        msg.twist.twist.angular.y = 0.0
        msg.twist.twist.angular.z = (right - left)/self.L

        if abs((msg.twist.twist.linear.x - self.previous_vx)*self.timer_frequency/self.counter) > self.ax_threshold:
            self.counter += 1
            self.get_logger().warning("Threshold Reached !")
            return
        else:
            self.previous_vx = msg.twist.twist.linear.x
            self.counter = 1

        msg.twist.covariance = [self.xvar, 0.0, 0.0, 0.0, 0.0, 0.0,
                                 0.0, self.yvar , 0.0, 0.0, 0.0, 0.0,
                                 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                 0.0, 0.0, 0.0, 0.0, 0.0, self.zvar]
        
        # Publish
        self.pub_velocity.publish(msg)

        return


    def set_velocity_callback(self, msg):
        """
        Send Velocity command by UART                                                        \\

        Twist Message Structure:                                                             \\
        // ----------------------- //                                                        \\
        This expresses velocity in free space broken into its linear and angular parts.      \\
        NOTES: Twist has to expressed in Base_link frame                                     \\
        Vector3 linear (Right)                                                               \\
        Vector3 angular (Left)                                                               \\
        // ---------------------- //       

        :param self: Self Instance of motor_node
        :param msg: Twist message
        """
        # Parsing Message
        v : float = msg.linear.x
        w : float = msg.angular.z

        # Caluclate Velocities
        if (self.pid_enable): # Default case
            V_left = (v - w * self.L/2) / (self.R*self.a)
            V_right = (v + w * self.L/2) / (self.R)
        else: # For Test case
            V_left = w
            V_right = v

        print(V_right, V_left)
        # Building Data Bytes
        payload = bytes(
            bc.float32_to_bytes(V_right) +
            bc.float32_to_bytes(V_left)
        )

        # UART Transmission
        self.uart.transmit(CMD_CODE_MAP["CMD_SET_WHEEL_SPEED"], payload)

        # UART Response
        cmd_code, data = self.uart.receive(32)
                
                
        # Protocol Error
        match cmd_code:
            case -1:
                self.get_logger().warn("Timeout Error, from set_velocity() in motor_node")
                return 
            case -2:
                self.get_logger().warn("Packet Error: Incorrect Header, from set_velocity() in motor_node")
                return 
            case -3:
                self.get_logger().warn("Packet Error: Unknown Command, from set_velocity() in motor_node")
                return 
            case -4:
                self.get_logger().warn("Packet Error: Incorrect Checksum, from set_velocity() in motor_node")
                return 
            case -5:
                self.get_logger().warn("Packet Error: Incorrect Footer, from set_velocity() in motor_node")
                return
            case _ if cmd_code == CMD_CODE_MAP["CMD_SET_WHEEL_SPEED"]:
                pass
            case _:
                self.get_logger().warn(f"Command Error: Incorrect Command: {cmd_code} Catched, from get_Velocity_callback in motor_node")
                return 
        
        #self.get_logger().info(f"SET Velocity request catched")

        return 

    def srv_ping(self, req, resp):
        """
        PING Service: Send a PING request UART and Wait for PONG response \\

        Ping Service Structure:                                           \\
        // ----------------------- //                                     \\
        ---                                                               \\
        bool success                                                      \\
        builtin_interfaces/Time stamp                                     \\
        string message                                                    \\
        // ---------------------- //                                      \\
        
        :param self: Self instance of motor_node
        :param req: Request Part of Ping Service
        :param resp: Response Part of Ping Service
        :param timeout: Timeout for UART Reception in milliseconds
        """

        # Send UART Ping Request
        self.get_logger().info(f"Ping Request Sent")
        self.uart.transmit(CMD_CODE_MAP["CMD_PING"], b"")
        start_time = self.get_clock().now().to_msg()
        
        # UART Transmission
        cmd_code, data = self.uart.receive(32)
        stamp = self.get_clock().now().to_msg()
        resp.success = False
                
        # Protocol Error
        match cmd_code:
            case -1: msg = "Timeout Error, from srv_ping()) in motor_node"

            case -2: msg ="Packet Error: Incorrect Header, from srv_ping() in motor_node"

            case -3: msg = "Packet Error: Unknown Command, from srv_ping() in motor_node"
                
            case -4: msg ="Packet Error: Incorrect Checksum, from srv_ping() in motor_node"
                
            case -5: msg ="Packet Error: Incorrect Footer, from srv_ping() in motor_node"
            
            case _ if cmd_code == CMD_CODE_MAP["CMD_PING"]: 
                msg = f"Ping Request Catched, '{str(data)}' message received"
                resp.success = True
                
            case _: msg = f"Command Error: Incorrect Command: {cmd_code} Catched, from get_Velocity_callback in motor_node"
        
        # Compute latency
        latency         = stamp
        latency.nanosec = stamp.nanosec- start_time.nanosec if stamp.sec >= start_time.sec else 1000000000 + stamp.nanosec - start_time.nanosec
        latency.sec     = 0

        # Build Response
        resp.stamp = latency
        resp.message = msg

        return resp


    def srv_config_old(self, req, resp, timeout = 100):
        """
        Congiguration Service: Send Motor Configuration Request by UART \\
        
        MotorConfig_old Serice Structure:                         \\
        // -------------------------- //                          \\
        bool enable                                               \\
        float32 kp                                                \\
        float32 ki                                                \\
        float32 ka                                                \\ 
        ---                                                       \\
        bool success                                              \\
        builtin_interfaces/Time stamp                             \\
        string message                                            \\
        // -------------------------- //                          \\
        
        :param self: Self instance of motor_node
        :param req: Request Part of MotorConfig Service
        :param resp: Response Part of MotorConfig Service
        :param timeout: Timeout for UART Reception in milliseconds
        """
        
        # Building Data Bytes
        payload = bytes(
            (b"\x01" if req.enable else b"\x00") +
            bc.float32_to_bytes(req.kp) +
            bc.float32_to_bytes(req.ki) +
            bc.float32_to_bytes(req.ka)
            )

        # send UART Motor Configuration Request
        self.uart.transmit(CMD_CONFIG, payload)
        self.get_logger().info(f"Motor Configuration Request Sent")
        start_time = self.get_clock().now()
        reception_succes : bool = False


        # Waiting for UART Response
        while self.get_clock().now().nanoseconds - start_time.nanoseconds < timeout * (10**6) :
            if self.uart.serial.in_waiting >= 32: # wait for buffer completion
                cmd_code, data = self.uart.receive(32)
                stamp = self.get_clock().now()
                reception_succes = True
                break

        # Reception Error
        if not reception_succes:
            self.get_logger().info("Error: Request Timeout for Motor Config Response, UART didn't respond back")
            return resp
        
        # Protocol Error
        match cmd_code:
            case -1:
                self.get_logger().info("Error: Incorrect Packet Structure, too few bytes in Motor Configuration Response")
                return resp
            case -2:
                self.get_logger().info("Error: Incorrect Packet Structure, no Start Byte in Motor Configuration Response")
                return resp
            case -3:
                self.get_logger().info("Error: Incorrect Packet Structure, Invalid Checksum in Motor Configuration Response")
                return resp
            case _ if cmd_code == CMD_CONFIG:
                pass
            case _:
                self.get_logger().info("Error: Incorrect Packet Structure, Incorrect Command code for Configuration Response")
                return resp
        
        latency = stamp.to_msg() 

        latency.nanosec -= start_time.nanoseconds if latency.nanosec >= start_time.nanoseconds else 0
        latency.sec    -= start_time.to_msg().sec

        resp.success = True
        resp.stamp = latency
        resp.message = str(data) if data else ""

        self.get_logger().info(f"Motor Configuration Request Catched, '{resp.message}' message received")

        return resp
    
    def srv_config(self, req, resp):
        """
        CONFIG SERVICE: Enabling Motor/PID request by UART        \\
        Notes: Enabling/Disabling for both Motors                 \\

        MotorConfig Service Structure:                            \\
        // -------------------------- //                          \\
        bool motor_enable                                         \\
        bool pid_enable                                           \\ 
        ---                                                       \\
        bool success                                              \\
        builtin_interfaces/Time stamp                             \\
        string message                                            \\
        // -------------------------- //                          \\
        
        :param self: Self instance of motor_node
        :param req: Request Part of MotorConfig Service
        :param resp: Response Part of MotorConfig Service
        :param timeout: Timeout for UART Reception in milliseconds
        """

        # Building Data Bytes
        payload = bytes(
            (b"\x01" if req.motor_enable else b"\x00")+
            (b"\x01" if req.pid_enable else b"\x00")
            )
        
        # send UART Motor Configuration Request
        start_time = self.get_clock().now().to_msg()
        self.uart.transmit(CMD_CODE_MAP["CMD_CONFIG"], payload)
        self.get_logger().info(f"Enable Motor Configuration Request Sent")

        # UART Response
        cmd_code, data = self.uart.receive(32)
        stamp = self.get_clock().now().to_msg()
        resp.success = False
                
        # Protocol Error
        match cmd_code:
            case -1: msg = "Timeout Error, from srv_config() in motor_node"
                
            case -2: msg = "Packet Error: Incorrect Header, from srv_config() in motor_node"
                
            case -3: msg = "Packet Error: Unknown Command, from srv_congif() in motor_node"
    
            case -4: msg = "Packet Error: Incorrect Checksum, from srv_config() in motor_node"
        
            case -5: msg = "Packet Error: Incorrect Footer, from srv_config() in motor_node"
                
            case _ if cmd_code == CMD_CODE_MAP["CMD_CONFIG"]:
                msg = f"Motor Configuration Request Catched, '{str(data)}' message received"
                resp.success = True
            case _: msg = f"Command Error: Incorrect Command: {cmd_code} Catched, from get_Velocity_callback in motor_node"
            
        
        # Compute latency
        latency         = stamp
        latency.nanosec = stamp.nanosec- start_time.nanosec if stamp.sec >= start_time.sec else 1000000000 + stamp.nanosec - start_time.nanosec
        latency.sec     = 0

        # Build Response
        resp.stamp = latency
        resp.message = msg

        # Setting the new Ros Parameters
        self.set_parameters([
            rclpy.parameter.Parameter("motor_enable", rclpy.Parameter.Type.BOOL, req.motor_enable),
            rclpy.parameter.Parameter("motor_pid_enable", rclpy.Parameter.Type.BOOL, req.pid_enable)
        ])
        
        # Reading Ros Parameters
        self.motor_enable = self.get_parameter("motor_enable").value
        self.pid_enable = self.get_parameter("motor_pid_enable").value

        return resp

def main(args=None):
    rclpy.init(args=args)
    node = MotorNode()
    rclpy.spin(node)
    rclpy.shutdown()