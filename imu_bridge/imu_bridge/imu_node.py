import rclpy
from rclpy.node import Node
from math import atan2, asin, pi

from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger
from std_msgs.msg import Header

from custom_interface.srv import Ping, ImuCalibrationState

from .bno055 import BNO055_Handler, TIME_SAMPLING

class ImuNode(Node):
    def __init__(self):
        super().__init__('imu_node')

        self.publisher_data = self.create_publisher(Imu, 'imu/data', 10)
        
        self.timer = self.create_timer(TIME_SAMPLING, self.get_imudata_callback)

        self.imu = BNO055_Handler()

        self.create_service(Ping, 'imu/ping', self.ping_callback)
        self.create_service(Trigger, 'imu/setup', self.setup_callback)
        self.create_service(ImuCalibrationState, 'imu/CalibrationState', self.CalibrationState_callback)

        if not self.imu.Get_ID():
            self.get_logger().error('IMU is not responsive. Please check the connection and try again.')
        else:
            self.get_logger().info('IMU Node has been started.')

    def get_imudata_callback(self):
        """
            # Description:
            Read Imu Registers and publish the data in /imu/data        
            
            # Imu msg architecture:                                       

            std_msgs/Header header                                      \\

            geometry_msgs/Quaternion orientation                        \\
            float64[9] orientation_covariance                           \\
            
            geometry_msgs/Vector3 angular_velocity                      \\
            float64[9] angular_velocity_covariance                      \\
            
            geometry_msgs/Vector3 linear_acceleration                   \\
            float64[9] linear_acceleration_covariance                   \\
            
            
            # Note:
            If the covariance of the measurement is known, it should be filled in (if all you know is the         \\
            variance of each measurement, e.g. from the datasheet, just put those along the diagonal)             \\
            A covariance matrix of all zeros will be interpreted as "covariance unknown", and to use the          \\
            data a covariance will have to be assumed or gotten from some other source                            \\
            
            If you have no estimate for one of the data elements (e.g. your IMU doesn't produce an orientation    \\
            estimate), please set element 0 of the associated covariance matrix to -1                             \\
            If you are interpreting this message, please check for a value of -1 in the first element of each     \\
            covariance matrix, and disregard the associated estimate                                              \\
        """
        # Publish IMU data
        imu_msg = Imu()

        # Header
        imu_msg.header = Header()
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = 'imu_link'
        

        
        try:
            # fetch data
            self.imu.Get_Quaternion()
            self.imu.Get_Angular_Velocity()
            self.imu.Get_Linear_Acceleration()

        except IOError:
            self.get_logger().warn('Error: Imu_node encountered Communication Error in TimerCallback')
            return
        except Exception as e:
            self.get_logger().warn(f'Error: Imu_node encountered Unknown Error: {e}')
            return

        # Quaternion
        w = imu_msg.orientation.w = self.imu.Quat_w
        x = imu_msg.orientation.x = self.imu.Quat_x
        y = imu_msg.orientation.y = self.imu.Quat_y
        z = imu_msg.orientation.z = self.imu.Quat_z

        roll  = atan2(2*(w*x + y*z), 1 - 2*(x**2 + y**2))
        pitch = asin(2*(w*y - z*x))
        yaw   = atan2(2*(w*z + x*y), 1 - 2*(y**2 + z**2))

        if (yaw == 0.0) and (pitch == 0.0) and (roll == 0.0):
            self.get_logger().warn("ALL ZERROS ERROR, Use service call /imu/setup")

        # self.get_logger().info(f"yaw: {yaw*180/pi}, roll: {roll*180/pi}, pitch: {pitch*180/pi}")

        # Orientation Covariance
        imu_msg.orientation_covariance = [
            self.imu.ANGLE_VARIANCE,                     0.0,                     0.0,
                                0.0, self.imu.ANGLE_VARIANCE,                     0.0,
                                0.0,                     0.0, self.imu.ANGLE_VARIANCE ]
        

        # Angular Velocity
        imu_msg.angular_velocity.x = self.imu.Gyro_x
        imu_msg.angular_velocity.y = self.imu.Gyro_y
        imu_msg.angular_velocity.z = self.imu.Gyro_z
        
        # Angular Velocity Covariance
        imu_msg.angular_velocity_covariance = [
            self.imu.GYRO_VARIANCE,                    0.0,                    0.0,
                               0.0, self.imu.GYRO_VARIANCE,                    0.0,
                               0.0,                    0.0, self.imu.GYRO_VARIANCE ]

        # Acceleration
        imu_msg.linear_acceleration.x = self.imu.Acc_x
        imu_msg.linear_acceleration.y = self.imu.Acc_y
        imu_msg.linear_acceleration.z = self.imu.Acc_z

        

        # Acceleration Covariance
        imu_msg.linear_acceleration_covariance = [
            self.imu.ACC_VARIANCE,                   0.0,                   0.0,
                              0.0, self.imu.ACC_VARIANCE,                   0.0,
                              0.0,                   0.0, self.imu.ACC_VARIANCE ]


        # Publish onto the topic
        self.publisher_data.publish(imu_msg)

        return
    
    def ping_callback(self, req, resp):
        
        start_time = self.get_clock().now().to_msg()

        try:
            success = self.imu.Get_ID()
        except IOError:
            resp.success = False
            resp.message = "IMU is not responsive."
        else:
            if success:
                resp.success = True
                resp.message = "IMU is responsive."
            else:
                resp.success = False
                resp.message = "IMU returned incorrect ID."

        # Compute latency
        latency = self.get_clock().now().to_msg()

        if latency.nanosec >= start_time.nanosec:
            latency.sec     -= start_time.sec
            latency.nanosec -= start_time.nanosec
        else:
            latency.sec     = latency.sec - start_time.sec - 1
            latency.nanosec = latency.nanosec + 1_000_000_000 - start_time.nanosec

        resp.stamp = latency

        return resp

    def setup_callback(self, req, resp):
        try:
            self.imu.Setup()
        except IOError:
            resp.success = False
            resp.message = "IMU setup failed due to communication error."
            return resp
        
        resp.success = True
        resp.message = "IMU setup completed successfully."
        return resp

    def CalibrationState_callback(self, req, resp):
        try:
            self.imu.Get_Calibration_Status()
        except IOError:
            resp.success = False
            resp.message = "IMU GetCalibrationStatus failed due to communication error."
            return resp

        resp.success = True
        resp.message = "IMU GetCalibrationStatus completed successfully"
        resp.acc_calib_stat = self.imu.Acc_Calib_Stat
        resp.gyro_calib_stat = self.imu.Gyro_Calib_Stat
        resp.mag_calib_stat = self.imu.Mag_Calib_Stat
        resp.sys_calib_stat = self.imu.Sys_Calib_Stat

        return resp

def main(args=None):
    rclpy.init(args=args)

    imu_node = ImuNode()

    try:
        rclpy.spin(imu_node)
    except KeyboardInterrupt:
        imu_node.get_logger().info("Keyboard interrupt")
    finally:
        imu_node.destroy_node()
        rclpy.shutdown()
