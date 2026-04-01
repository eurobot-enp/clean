import rclpy
from rclpy.node import Node 
from std_srvs.srv import Trigger

from .ProcessHandler import Process

from time import sleep


class SupervisorNode(Node):
    def __init__(self):
        super().__init__("supervisor_node")

        # Status Flags
        self.is_awake : bool    = False
        self.is_started : bool  = False 

        # Constantes 
        self._time_cycle : float = 5.0 # in second
        self._restart_time : float = 0.5
    
        # Processes
        self.process_list : dict = {
            "Imu"   : Process("Imu", "imu_bridge", "imu.launch.py"),
            "Motor" : Process("Motor", "motor_bridge", "motor.launch.py")
            # "Ekf" : Process("Ekf", "localization_pkg", "localization.launch.py", self.get_logger())
        }

        self.process_list_awake_status : dict = {prc : False for prc in self.process_list.keys()}
        self.process_list_started_status : dict = {prc : False for prc in self.process_list.keys()}

        # check_timer
        self.watchdog_timer = self.create_timer(self._time_cycle, self.watchdog_timer_callback)

        # Services Servers
        self.wake_srv = self.create_service(
            Trigger,
            "supervisor/wake",
            self.wake_callback
        )

        self.terminate_srv = self.create_service(
            Trigger,
            "supervisor/terminate",
            self.terminate_callback
        )

        self.start_srv = self.create_service(
            Trigger,
            "supervisor/start",
            self.start_callback
        )

        self.stop_srv = self.create_service(
            Trigger,
            "supervisor/stop",
            self.stop_callback
        )

        self.get_logger().info("Supervisor Node Initialized Succesfully")


    def wake_callback(self, req, resp):
        """
        This function turns on the mode awake, it starts all the processes should be called in First
        """
        # Catch log
        self.get_logger().info("Wake Service Received")

        # not Started check
        if self.is_started:
            self.get_logger().warning("Wake Service Failed, Supervisor is already started")
            resp.success = False
            resp.message = "Wake Service Failed, Supervisor is already started"
            return resp

        # not Awake check
        if self.is_awake:
            self.get_logger().warning("Wake Service failed, Supervisor is already awake")
            resp.success = False
            resp.message = "Wake Service failed, Supervisor is already awake"
            return resp

        # Starting all the processes
        for prc_name, prc in self.process_list.items():
            if prc.start() == 0:
                self.process_list_awake_status[prc_name] = True
                self.get_logger().info(f"{prc_name} process woke up successfully")
            else:
                self.process_list_awake_status[prc_name] = False
                self.get_logger().warning(f"{prc_name} process wake failed")
                if prc.has_to_start:
                    self.is_awake = False
                    self.get_logger().warning(f"Wake service failed, {prc_name} process could not wake up")

                    resp.success = False
                    resp.message = f"Wake service failed, {prc_name} process could not wake up"

                    self.get_logger().warning(f"Supervisor is in a semi-started mode, please perform a proprer terminate() service")
                    return resp
                else:
                    self.get_logger().info(f"{prc_name} not critical, Supervisor will still try to wake up")
            

        # set the flags
        self.is_awake = True

        resp.success = True
        resp.message = "Wake Service successeded"
        return resp
        

    def terminate_callback(self, req, resp):
        """
        This function turns off the mode awaken, it terminates all the processes
        """
        self.get_logger().info("Terminate Service Received")

        # Started
        if self.is_started:
            self.get_logger().warning("Supervisor is started, stop request is requested")
            self.stop_callback(Trigger.Request(),Trigger.Response())

        # Turns on all the nodes
        if not self.is_awake:
            self.get_logger().warning("Terminate Service failed, Supervisor is already terminated")
            resp.success = False
            resp.message = "Terminate Service failed, Supervisor is already terminated"
            return resp

        
        for prc_name, prc in self.process_list.items():
            if self.process_list_awake_status[prc_name] == False:
                self.get_logger().warning(f"{prc_name} process is already terminated")
            elif prc.terminate() in [0, 1]:
                self.get_logger().info(f"{prc_name} process terminated Successfully")
                self.process_list_awake_status[prc_name] = False
            else:
                self.get_logger().warning(f"{prc_name} process terminate failed, Supervisor will still try to terminate other processes")

        # set the flags
        self.is_awake = any((self.process_list_awake_status).values())

        if self.is_awake:
            self.get_logger().warning(f"Terminate Service Failed")
            resp.success = False
            resp.message = "Terminate Service Failed"
        else:
            self.get_logger().info(f"Terminate Service Succeded")
            resp.success = True
            resp.message = "Terminate Service Succeded"
        return resp


    def start_callback(self, req, resp):
        """
        This function turns on the mode started, it starts the whole ecosystem 
        """
        self.get_logger().info("Start Service Received")

        if not self.is_awake:
            self.get_logger().warn("Can not Start the Supervisor, Supervisor is not awaken")
            resp.success = False
            resp.message = "Can not Start the Supervisor, Supervisor is not awaken"
            return resp

        if self.is_started:
            self.get_logger().warn("Warning: Supervisor is already started")
            resp.success = False
            resp.message = "Warning: Supervisor is already started"
            return resp
            

        self.is_started = True
        resp.success = True
        resp.message = "Supervisor awakened succesfully"
        return resp

    def stop_callback(self, req, resp):
        """
        This function turns off the mode started, it ends the whole ecosystem 
        """
        self.get_logger().info("Stop Service Received")

        if not self.is_awake:
            self.get_logger().warn("Can not Stop the Supervisor, Supervisor is not awaken")
            resp.success = False
            resp.message = "Can not Stop the Supervisor, Supervisor is not awaken"
            return resp

        if not self.is_started:
            self.get_logger().warn("Supervisor is already stopped")
            resp.success = False
            resp.message = "Supervisor is already stopped"
            return resp
            

        self.is_started = False
        resp.success = True
        resp.message = "Supervisor awakened succesfully"
        return resp

    def watchdog_timer_callback(self) -> None:
        """
        check for every node if existant
        """
        # Mode check
        if not self.is_awake:
            self.get_logger().info("Not Awakened")
            return 

        # Existance checking
        for prc_name, prc in  self.process_list.items():
            res : int = prc.watchdog()

            # second approach recovery for existency problem
            match res:
                case 0:
                    pass
                case 1:
                    self.get_logger().warning(f"Node [{prc_name}] were never awaken, waking request will be sent")
                    prc.start()
                case 2:
                    self.get_logger().warning(f"Node [{prc_name}] Encountered an internal Problem and closed")
                    prc.start()
                case _:
                    self.get_logger().warning(f"Node [{prc_name}]'s Watchdog sent unknow returncode : {res}")
            
    
        self.get_logger().info("First Check Done")

        if not self.is_started:
            self.get_logger().info("Not Started")
            return 
        
        # Specific check

        return

def main(args=None):
    rclpy.init(args=args)
    node = SupervisorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("[KeyboardInterrupt]: Supervisor node was interrupted")
    except Exception as e:
        node.get_logger().error(f"Node has encountered an error: {e}")
    finally:
        node.terminate_callback(Trigger.Request(),Trigger.Response())
        node.destroy_node()
        rclpy.shutdown()