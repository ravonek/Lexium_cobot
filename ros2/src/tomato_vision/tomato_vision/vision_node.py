"""ROS 2 node: tomato detection with Intel RealSense D435i + YOLO-seg.

Publishes (all under the node namespace, default /tomato_vision):
  ~/tomatoes          agro_msgs/TomatoArray           all detections + index of the harvest target
  ~/target            geometry_msgs/PointStamped      nearest ripe tomato (only when there is one)
  ~/markers           visualization_msgs/MarkerArray  spheres + labels for RViz
  ~/image_annotated   sensor_msgs/Image (bgr8)        if publish_image is true
  ~/camera_info       sensor_msgs/CameraInfo          color intrinsics (depth is aligned to color)
All 3D data is in the camera optical frame `frame_id` (X right, Y down, Z forward, meters).

Parameters:
  weights (str), conf, imgsz, device ('' = auto, 'cpu', '0'),
  width, height, fps, serial ('' = first camera), frame_id, publish_image
"""
import signal
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Point, PointStamped
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker, MarkerArray

from agro_msgs.msg import Tomato as TomatoMsg, TomatoArray
from tomato_vision.detector import COLORS, RealSense, TomatoDetector, draw



def _check_domain():
    """Domain 0 is the rover's (chassis, /odom, /cmd_vel): never join it by accident."""
    import os
    import sys
    if os.environ.get("ROS_DOMAIN_ID", "") in ("", "0") and os.environ.get("AGRO_ALLOW_DOMAIN0") != "1":
        sys.exit("ROS_DOMAIN_ID is not set (= domain 0, the rover's). Run: source ~/diploma/env.sh")

class VisionNode(Node):
    def __init__(self):
        super().__init__("tomato_vision")
        p = self.declare_parameter
        weights = p("weights", "").value
        if not weights:
            raise RuntimeError("parameter 'weights' is required (path to best.pt)")
        self.frame_id = p("frame_id", "camera_color_optical_frame").value
        self.publish_image = p("publish_image", True).value

        self.get_logger().info(f"loading model {weights}")
        self.detector = TomatoDetector(weights, p("conf", 0.4).value, p("imgsz", 640).value,
                                       p("device", "").value)
        self.cam = RealSense(p("width", 1280).value, p("height", 720).value,
                             p("fps", 30).value, p("serial", "").value)
        self.get_logger().info("camera started")

        self.pub_arr = self.create_publisher(TomatoArray, "~/tomatoes", 10)
        self.pub_target = self.create_publisher(PointStamped, "~/target", 10)
        self.pub_markers = self.create_publisher(MarkerArray, "~/markers", 10)
        self.pub_img = self.create_publisher(Image, "~/image_annotated", 2)
        self.pub_info = self.create_publisher(CameraInfo, "~/camera_info", 2)
        self.cam_info = self._camera_info()

        self.running = True
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def _camera_info(self):
        i = self.cam.intr
        msg = CameraInfo()
        msg.header.frame_id = self.frame_id
        msg.width, msg.height = i.width, i.height
        msg.distortion_model = "plumb_bob"
        msg.d = [float(c) for c in i.coeffs[:5]]
        msg.k = [i.fx, 0.0, i.ppx, 0.0, i.fy, i.ppy, 0.0, 0.0, 1.0]
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        msg.p = [i.fx, 0.0, i.ppx, 0.0, 0.0, i.fy, i.ppy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return msg

    # --- main loop: camera blocks, so it runs in its own thread ---
    def loop(self):
        n_fail = 0
        while self.running and rclpy.ok():
            try:
                img, depth_m = self.cam.read()
            except RuntimeError as e:  # frame timeout
                n_fail += 1
                self.get_logger().warn(f"camera: {e}", throttle_duration_sec=2.0)
                if n_fail > 10:
                    self.get_logger().error("camera stopped delivering frames")
                    break
                continue
            n_fail = 0
            if img is None:
                continue
            stamp = self.get_clock().now().to_msg()
            tomatoes, target, infer_ms = self.detector.detect(img, depth_m, self.cam.intr)
            try:
                self.publish(stamp, img, tomatoes, target, infer_ms)
            except Exception:
                if not self.running or not rclpy.ok():
                    break  # ROS was shut down while we were processing the frame
                raise

    def publish(self, stamp, img, tomatoes, target, infer_ms):
        arr = TomatoArray()
        arr.header.stamp, arr.header.frame_id = stamp, self.frame_id
        arr.target_index, arr.inference_ms = target, float(infer_ms)
        for t in tomatoes:
            m = TomatoMsg()
            m.cls, m.kind, m.ripeness, m.ripe = t.cls, t.kind, t.ripeness, t.ripe
            m.confidence = float(t.conf)
            m.u, m.v = (int(c) for c in t.center_px)
            m.has_depth = t.dist > 0
            m.position = Point(x=float(t.xyz[0]), y=float(t.xyz[1]), z=float(t.xyz[2]))
            m.distance, m.diameter = float(t.dist), float(t.diameter)
            arr.tomatoes.append(m)
        self.pub_arr.publish(arr)

        if target >= 0:
            pt = PointStamped()
            pt.header = arr.header
            pt.point = arr.tomatoes[target].position
            self.pub_target.publish(pt)

        self.pub_markers.publish(self.markers(arr))

        self.cam_info.header.stamp = stamp
        self.pub_info.publish(self.cam_info)

        if self.publish_image and self.pub_img.get_subscription_count() > 0:
            for i, t in enumerate(tomatoes):
                draw(img, t, target=(i == target))
            msg = Image()
            msg.header = arr.header
            msg.height, msg.width = img.shape[:2]
            msg.encoding, msg.step = "bgr8", img.shape[1] * 3
            msg.data = img.tobytes()
            self.pub_img.publish(msg)

    def markers(self, arr):
        out = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        out.markers.append(clear)
        for i, t in enumerate(arr.tomatoes):
            if not t.has_depth:
                continue
            b, g, r = COLORS.get(t.cls, (255, 255, 255))
            d = max(t.diameter, 0.02)
            s = Marker()
            s.header = arr.header
            s.ns, s.id, s.type = "tomatoes", i, Marker.SPHERE
            s.pose.position = Point(x=t.position.x, y=t.position.y, z=t.position.z + d / 2)  # center
            s.pose.orientation.w = 1.0
            s.scale.x = s.scale.y = s.scale.z = d
            s.color.r, s.color.g, s.color.b, s.color.a = r / 255, g / 255, b / 255, 0.8
            txt = Marker()
            txt.header = arr.header
            txt.ns, txt.id, txt.type = "labels", i, Marker.TEXT_VIEW_FACING
            txt.pose.position = Point(x=t.position.x, y=t.position.y - d, z=t.position.z)
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.03
            txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
            txt.text = ("TARGET " if i == arr.target_index else "") + f"{t.ripeness} {t.distance:.2f} m"
            out.markers += [s, txt]
        return out

    def destroy_node(self):
        self.running = False
        self.thread.join(timeout=3.0)  # loop finishes the current frame (<= 1 s camera timeout)
        try:
            self.cam.stop()
        except RuntimeError:
            pass
        super().destroy_node()


def main():
    _check_domain()
    rclpy.init()
    node = VisionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C reaches us twice (terminal + ros2 launch): don't let the 2nd one
        # interrupt cleanup, otherwise librealsense threads abort the process
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
