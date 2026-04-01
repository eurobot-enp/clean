from platform import node

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse

from robot_7wa.action import MoveStepper, MoveServo
from robot_7wa.srv import Ping

from .uart_interface import UARTInterface
from .byte_converter import ByteConverter as bc

from time import sleep

CMD_CODE_MAP = {
    "CMD_STEPPER_MOVE" : 0x01,
    "CMD_STEPPER_STOP" : 0x03,
    "CMD_PING"         : 0x10,

    "CMD_SERVO_MOVE_SMOOTH": 0x11,
    "CMD_SERVO_SET_SPEED": 0x12,
    "CMD_SERVO_STOP": 0x13,

	"CMD_CHECK_STEPPER": 0x14,
	"CMD_CHECK_SERVO": 0x15
}

class MechanicalNode(Node):

    def __init__(self):
        super().__init__("mechanical_node")

        self.uart = UARTInterface("/dev/ttyAMA2", 115200, cmap=CMD_CODE_MAP)

        self.create_service(Ping, "mechanism/ping", self.srv_ping)

        self.stepper_action = ActionServer(
            self,
            MoveStepper,
            "move_stepper",
            execute_callback=self.execute_stepper,
            goal_callback=self.goal_cb,
            cancel_callback=self.cancel_cb,
        )

        self.servo_action = ActionServer(
            self,
            MoveServo,
            "move_servo",
            execute_callback=self.execute_servo,
            goal_callback=self.goal_cb,
            cancel_callback=self.cancel_cb,
        )

        self.get_logger().info("Mechanical Action Node started")


    def goal_cb(self, goal_request):
        self.get_logger().info("Action goal accepted")
        return GoalResponse.ACCEPT

    def cancel_cb(self, goal_handle):
        self.get_logger().warn("Cancel requested")

        if isinstance(goal_handle.request, MoveStepper.Goal):
            self._stop_stepper(goal_handle.request.stepper_id)

        if isinstance(goal_handle.request, MoveServo.Goal):
            self._stop_servo(goal_handle.request.servo_id)

        return CancelResponse.ACCEPT


    async def execute_stepper(self, goal_handle):
        req = goal_handle.request
        feedback = MoveStepper.Feedback()

        payload = bytes([
            req.stepper_id,
            (req.steps >> 8) & 0xFF,
            req.steps & 0xFF,
            *bc.float32_to_bytes(req.speed),
            *bc.float32_to_bytes(req.accel),
            req.direction
        ])

        self.uart.transmit(CMD_CODE_MAP["CMD_STEPPER_MOVE"], payload)

        cmd_code, data = self.uart.receive(32)

        err = self._handle_uart_error(
            cmd_code,
            "CMD_STEPPER_MOVE",
            goal_handle
        )

        sleep(0.01)

        while rclpy.ok():

            # ---- CANCEL ----
            if goal_handle.is_cancel_requested:
                self._stop_stepper(req.stepper_id)
                goal_handle.canceled()
                return MoveStepper.Result(success=False,message="Stepper cancelled")


            # ---- CHECK STATUS ----
            self.uart.transmit(
                CMD_CODE_MAP["CMD_CHECK_STEPPER"],
                bytes([req.stepper_id])
            )

            cmd_code, data = self.uart.receive(32)

            err = self._handle_uart_error(
                cmd_code,
                "CMD_CHECK_STEPPER",
                goal_handle
            )

            if err:
                self._stop_stepper(req.stepper_id)
                return MoveStepper.Result(success=False,message=err)
            busy = bool(data[0])
            feedback.status = not busy
            goal_handle.publish_feedback(feedback)

            err = self._handle_uart_error(
                cmd_code,
                "CMD_CHECK_STEPPER",
                goal_handle
            )

            if not busy:
                break


            sleep(0.05)

        goal_handle.succeed()
        return MoveStepper.Result(success=True,message="Stepper motion completed")

    async def execute_servo(self, goal_handle):
        req = goal_handle.request
        feedback = MoveServo.Feedback()

        payload = bytes([
            req.servo_id,
            *bc.float32_to_bytes(req.angle),
            *bc.float32_to_bytes(req.speed),
        ])

        self.uart.transmit(
            CMD_CODE_MAP["CMD_SERVO_MOVE_SMOOTH"],
            payload
        )

        cmd_code, data = self.uart.receive(32)

        err = self._handle_uart_error(
            cmd_code,
            "CMD_SERVO_MOVE_SMOOTH",
            goal_handle
        )

        sleep(0.01)

        while rclpy.ok():

            if goal_handle.is_cancel_requested:
                self._stop_servo(req.servo_id)
                goal_handle.canceled()
                return MoveServo.Result(success=False,message="Servo cancelled")


            self.uart.transmit(
                CMD_CODE_MAP["CMD_CHECK_SERVO"],
                bytes([req.servo_id])
            )

            cmd_code, data = self.uart.receive(32)

            err = self._handle_uart_error(
                cmd_code,
                "CMD_CHECK_SERVO",
                goal_handle
            )
            if err:
                self._stop_servo(req.servo_id)
                return MoveServo.Result(success=False,message=err)

            angle = bc.bytes_to_float32(data[0:4])
            feedback.current_angle = angle
            goal_handle.publish_feedback(feedback)

            if abs(angle - req.angle) < 0.5:
                break



            sleep(0.05)

        goal_handle.succeed()
        return MoveServo.Result(success=True,message="Servo motion completed")




    def _handle_uart_error(self, cmd_code, context, goal_handle=None):
        match cmd_code:
            case -1:
                msg = f"UART Timeout Error ({context})"
            case -2:
                msg = f"UART Packet Error: Incorrect Header ({context})"
            case -3:
                msg = f"UART Packet Error: Unknown Command ({context})"
            case -4:
                msg = f"UART Packet Error: Incorrect Checksum ({context})"
            case -5:
                msg = f"UART Packet Error: Incorrect Footer ({context})"
            case _:
                return None  # no error

        self.get_logger().error(msg)

        if goal_handle is not None:
            goal_handle.abort()
            return msg

        return msg

    def _check_stepper(self, stepper_id):
        self.uart.transmit(
            CMD_CODE_MAP["CMD_CHECK_STEPPER"],
            bytes([stepper_id])
        )
        cmd, data = self.uart.receive(16)
        return bool(data[0]) if data else False

    def _check_servo(self, servo_id):
        self.uart.transmit(
            CMD_CODE_MAP["CMD_CHECK_SERVO"],
            bytes([servo_id])
        )
        cmd, data = self.uart.receive(16)
        return bc.bytes_to_float32(data[0:4]) if data else 0.0

    def _stop_stepper(self, stepper_id):
        self.uart.transmit(
            CMD_CODE_MAP["CMD_STEPPER_STOP"],
            bytes([stepper_id])
        )

    def _stop_servo(self, servo_id):
        self.uart.transmit(
            CMD_CODE_MAP["CMD_SERVO_STOP"],
            bytes([servo_id])
        )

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



def main(args=None):
    rclpy.init(args=args)
    node = MechanicalNode()
    try :
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()
