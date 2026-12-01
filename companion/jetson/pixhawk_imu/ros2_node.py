"""ROS 2 node that replaces the Xsens MTi driver with the Pixhawk 2.4.8 IMU.

It publishes the same topics / message types as `xsens_mti_ros2_driver` 6-axis output,
so a VIO that subscribed to the Xsens keeps working unchanged:

  /imu/data              sensor_msgs/Imu        angular_velocity + linear_acceleration (FLU)
                                                orientation_covariance[0] = -1 (not provided)
  /imu/acceleration      geometry_msgs/Vector3Stamped
  /imu/angular_velocity  geometry_msgs/Vector3Stamped
  /imu/temperature       sensor_msgs/Temperature
  frame_id: imu_link     (same default as the Xsens driver)

Run:
  ros2 run ... or:  python3 -m pixhawk_imu.ros2_node --ros-args -p port:=auto -p rate_hz:=200

Parameters:
  port (auto)   rate_hz (200)   frame_id (imu_link)   topic_prefix (/imu)
  frame (flu)   mount_rpy_deg ([0,0,0])
  accel_noise_density / gyro_noise_density -> diagonal covariances on /imu/data
"""

import sys

from .driver import PixhawkImu

# MPU-6000 datasheet: accel 400 ug/sqrt(Hz), gyro 0.005 deg/s/sqrt(Hz)
DEFAULT_ACC_ND = 400e-6 * 9.80665          # m/s^2/sqrt(Hz)
DEFAULT_GYR_ND = 0.005 * 3.14159265 / 180  # rad/s/sqrt(Hz)


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import Imu, Temperature
    from geometry_msgs.msg import Vector3Stamped
    from builtin_interfaces.msg import Time

    class PixhawkImuNode(Node):
        def __init__(self):
            super().__init__("pixhawk_imu")
            p = self.declare_parameter
            port = p("port", "auto").value
            rate = int(p("rate_hz", 200).value)
            self.frame_id = p("frame_id", "imu_link").value
            prefix = p("topic_prefix", "/imu").value.rstrip("/")
            frame = p("frame", "flu").value
            mount = list(p("mount_rpy_deg", [0.0, 0.0, 0.0]).value)
            acc_nd = float(p("accel_noise_density", DEFAULT_ACC_ND).value)
            gyr_nd = float(p("gyro_noise_density", DEFAULT_GYR_ND).value)
            # discrete-time variance at the output rate (noise density^2 * rate)
            self.acc_var = acc_nd * acc_nd * rate
            self.gyr_var = gyr_nd * gyr_nd * rate

            qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST)
            self.pub_imu = self.create_publisher(Imu, prefix + "/data", qos)
            self.pub_acc = self.create_publisher(Vector3Stamped, prefix + "/acceleration", qos)
            self.pub_gyr = self.create_publisher(Vector3Stamped, prefix + "/angular_velocity", qos)
            self.pub_tmp = self.create_publisher(Temperature, prefix + "/temperature", 10)

            # Stamp on the ROS clock so camera images and IMU share one time base
            def ros_now():
                return self.get_clock().now().nanoseconds * 1e-9

            self.imu = PixhawkImu(port=port, rate_hz=rate, frame=frame,
                                  mount_rpy_deg=tuple(mount), clock=ros_now)
            self.imu.add_callback(self.on_sample)
            self.imu.start()
            self.n = 0
            self.create_timer(5.0, self.report)
            self.get_logger().info("Pixhawk IMU -> %s/data @ %d Hz (%s, frame_id=%s)"
                                   % (prefix, rate, frame.upper(), self.frame_id))

        def on_sample(self, s):
            sec = int(s.t)
            stamp = Time(sec=sec, nanosec=int((s.t - sec) * 1e9))
            m = Imu()
            m.header.stamp = stamp
            m.header.frame_id = self.frame_id
            m.orientation_covariance[0] = -1.0
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = s.gyr
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = s.acc
            for i in (0, 4, 8):
                m.angular_velocity_covariance[i] = self.gyr_var
                m.linear_acceleration_covariance[i] = self.acc_var
            self.pub_imu.publish(m)
            for pub, v in ((self.pub_acc, s.acc), (self.pub_gyr, s.gyr)):
                vm = Vector3Stamped()
                vm.header = m.header
                vm.vector.x, vm.vector.y, vm.vector.z = v
                pub.publish(vm)
            self.n += 1
            if self.n % 100 == 0:
                tm = Temperature()
                tm.header = m.header
                tm.temperature = float(s.temp_c)
                self.pub_tmp.publish(tm)

        def report(self):
            st = self.imu.stats()
            self.get_logger().info("connected=%s samples=%d lost=%d crc=%d fw=%s"
                                   % (st["connected"], st["samples"], st["lost"],
                                      st["crc_errors"], st["fw_status"]))

        def destroy_node(self):
            self.imu.stop()
            super().destroy_node()

    rclpy.init(args=args)
    node = PixhawkImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv)
