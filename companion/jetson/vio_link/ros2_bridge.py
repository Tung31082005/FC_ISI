"""ROS 2 bridge: VIO outputs on the Jetson -> PC over Ethernet (UDP, vio_link protocol).

Subscribes (all topic names are parameters, defaults match VINS-Fusion; OpenVINS shown in []):
  odom_topic        nav_msgs/Odometry           /vins_estimator/odometry   [/ov_msckf/odomimu]
  points_topic      sensor_msgs/PointCloud or PointCloud2
                                                /vins_estimator/point_cloud [/ov_msckf/points_msckf]
                    -> sent as MAP REPLACE (current sliding-window landmarks)
  margin_topic      sensor_msgs/PointCloud(2)   /vins_estimator/margin_cloud [/ov_msckf/points_slam]
                    -> sent as MAP APPEND (permanent map, accumulated on the PC)
  image_topic       sensor_msgs/Image           /vins_estimator/image_track [/ov_msckf/trackhist]
                    -> JPEG (needs OpenCV), empty string disables
Parameters: pc_host (192.168.10.1), pc_port (14660), map_max_hz (2), image_max_hz (5),
            jpeg_quality (60), image_max_width (640)

Run: python3 -m vio_link.ros2_bridge --ros-args -p pc_host:=192.168.10.1
"""

import struct
import sys

from .sender import MAP_APPEND, MAP_REPLACE, VioLinkSender


def _stamp_ns(header):
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def _points_from_msg(msg):
    """sensor_msgs/PointCloud or PointCloud2 (x, y, z float32 fields) -> list of tuples."""
    if hasattr(msg, "points"):                       # PointCloud (VINS-Fusion)
        return [(p.x, p.y, p.z) for p in msg.points]
    offs = {f.name: f.offset for f in msg.fields}     # PointCloud2
    if not all(k in offs for k in ("x", "y", "z")):
        return []
    fmt = ">fff" if msg.is_bigendian else "<fff"
    ox, oy, oz = offs["x"], offs["y"], offs["z"]
    data = bytes(msg.data)
    step = msg.point_step
    n = msg.width * msg.height
    pts = []
    if oy == ox + 4 and oz == ox + 8:
        s = struct.Struct(fmt)
        for i in range(n):
            pts.append(s.unpack_from(data, i * step + ox))
    else:
        f = struct.Struct(fmt[0] + "f")
        for i in range(n):
            b = i * step
            pts.append((f.unpack_from(data, b + ox)[0], f.unpack_from(data, b + oy)[0],
                        f.unpack_from(data, b + oz)[0]))
    return [p for p in pts if all(v == v for v in p)]  # drop NaN


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, PointCloud, PointCloud2

    class VioLinkBridge(Node):
        def __init__(self):
            super().__init__("vio_link_bridge")
            p = self.declare_parameter
            host = p("pc_host", "192.168.10.1").value
            port = int(p("pc_port", 14660).value)
            self.tx = VioLinkSender(host, port, map_max_hz=float(p("map_max_hz", 2.0).value),
                                    image_max_hz=float(p("image_max_hz", 5.0).value))
            self.jpeg_q = int(p("jpeg_quality", 60).value)
            self.img_w = int(p("image_max_width", 640).value)
            odom = p("odom_topic", "/vins_estimator/odometry").value
            pts = p("points_topic", "/vins_estimator/point_cloud").value
            margin = p("margin_topic", "/vins_estimator/margin_cloud").value
            img = p("image_topic", "/vins_estimator/image_track").value
            cloud_type = p("cloud_type", "PointCloud").value   # or PointCloud2
            ctype = PointCloud2 if cloud_type == "PointCloud2" else PointCloud

            self.create_subscription(Odometry, odom, self.on_odom, 50)
            if pts:
                self.create_subscription(ctype, pts, lambda m: self.on_cloud(m, MAP_REPLACE), 5)
            if margin:
                self.create_subscription(ctype, margin, lambda m: self.on_cloud(m, MAP_APPEND), 5)
            self.cv2 = None
            if img:
                try:
                    import cv2
                    import numpy
                    self.cv2, self.np = cv2, numpy
                    self.create_subscription(Image, img, self.on_image, qos_profile_sensor_data)
                except ImportError:
                    self.get_logger().warn("OpenCV/numpy missing: feature image disabled")
            self.n_odom = 0
            self.create_timer(5.0, self.report)
            self.get_logger().info("VIO -> udp://%s:%d (odom=%s, points=%s, margin=%s, image=%s)"
                                   % (host, port, odom, pts, margin, img))

        def on_odom(self, m):
            ps = m.pose.pose
            v = m.twist.twist.linear
            self.tx.send_pose(_stamp_ns(m.header), (ps.position.x, ps.position.y, ps.position.z),
                              (ps.orientation.w, ps.orientation.x, ps.orientation.y,
                               ps.orientation.z), (v.x, v.y, v.z))
            self.n_odom += 1

        def on_cloud(self, m, mode):
            self.tx.send_map(_stamp_ns(m.header), _points_from_msg(m), mode,
                             force=(mode == MAP_APPEND))

        def on_image(self, m):
            np, cv2 = self.np, self.cv2
            enc = m.encoding.lower()
            ch = {"mono8": 1, "rgb8": 3, "bgr8": 3, "bgra8": 4, "rgba8": 4}.get(enc)
            if ch is None:
                return
            arr = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)
            arr = arr[:, :m.width * ch].reshape(m.height, m.width, ch) if ch > 1 else arr[:, :m.width]
            if enc == "rgb8":
                arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
            if m.width > self.img_w:
                h = int(m.height * self.img_w / m.width)
                arr = cv2.resize(arr, (self.img_w, h))
            ok, buf = cv2.imencode(".jpg", arr, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_q])
            if ok:
                self.tx.send_image_jpeg(_stamp_ns(m.header), buf.tobytes(), arr.shape[1], arr.shape[0])

        def report(self):
            self.get_logger().info("odom=%d sent=%d dropped=%d"
                                   % (self.n_odom, self.tx.sent, self.tx.dropped))

    rclpy.init(args=args)
    node = VioLinkBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv)
