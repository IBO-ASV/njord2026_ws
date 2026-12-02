import math
import time
from collections import defaultdict
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import TransformStamped, TwistStamped
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformBroadcaster, TransformListener, TransformException


class Task2VesselRecognition(Node):
    """Simulation-only LiDAR geometry and motion classifier; no Gazebo truth input."""
    def __init__(self):
        super().__init__("task2_vessel_recognition")
        defaults = {
            "input_topic": "/livox/lidar", "map_frame": "map",
            "opponent_frame": "opponent_vessel", "twist_topic": "/other_ship/twist",
            "status_topic": "/task2/opponent_detected",
            "marker_topic": "/task2/opponent_recognition_markers",
            "cluster_tolerance_m": 0.9, "min_points": 6,
            "min_horizontal_span_m": 1.2, "max_horizontal_span_m": 8.0,
            "min_speed_mps": 0.35, "max_speed_mps": 3.0,
            "confirm_hits": 3, "association_distance_m": 4.0,
            "track_timeout_s": 2.0, "estimated_length_m": 4.0,
            "estimated_width_m": 2.0, "velocity_alpha": 0.45,
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        p = lambda key: self.get_parameter(key).value
        self.frame, self.child = str(p("map_frame")), str(p("opponent_frame"))
        self.tol, self.min_pts = float(p("cluster_tolerance_m")), int(p("min_points"))
        self.min_span, self.max_span = float(p("min_horizontal_span_m")), float(p("max_horizontal_span_m"))
        self.min_speed, self.max_speed = float(p("min_speed_mps")), float(p("max_speed_mps"))
        self.confirm_hits, self.assoc = int(p("confirm_hits")), float(p("association_distance_m"))
        self.timeout = float(p("track_timeout_s"))
        self.length, self.width, self.alpha = float(p("estimated_length_m")), float(p("estimated_width_m")), float(p("velocity_alpha"))
        self.tfbuf = Buffer()
        self.tfl = TransformListener(self.tfbuf, self)
        self.tfb = TransformBroadcaster(self)
        self.twpub = self.create_publisher(TwistStamped, str(p("twist_topic")), 10)
        self.statpub = self.create_publisher(Bool, str(p("status_topic")), 10)
        self.markpub = self.create_publisher(MarkerArray, str(p("marker_topic")), 10)
        self.sub = self.create_subscription(PointCloud2, str(p("input_topic")), self.on_cloud, 10)
        self.tracks, self.next_id, self.frames, self.recognitions = [], 1, 0, 0
        self.first_cloud_logged = False
        self.get_logger().info(f"LiDAR-only vessel recognition: span {self.min_span}-{self.max_span} m; speed {self.min_speed}-{self.max_speed} m/s; {self.confirm_hits} hits")

    @staticmethod
    def _to_map(points, tf):
        q, t = tf.transform.rotation, tf.transform.translation
        x, y, z, w = q.x, q.y, q.z, q.w
        rot = np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
        return points @ rot.T + np.array([t.x, t.y, t.z])

    def _clusters(self, pts):
        if not len(pts): return []
        keys = np.floor(pts[:, :2] / self.tol).astype(int)
        bins = defaultdict(list)
        for i, k in enumerate(keys): bins[(k[0], k[1])].append(i)
        unseen = set(range(len(pts))); out = []; lim2 = self.tol * self.tol
        while unseen:
            seed = unseen.pop(); todo = [seed]; ids = [seed]
            while todo:
                i = todo.pop(); gx, gy = keys[i]
                for x in range(gx-1, gx+2):
                    for y in range(gy-1, gy+2):
                        for j in bins.get((x, y), ()):
                            if j in unseen and np.sum((pts[j, :2]-pts[i, :2])**2) <= lim2:
                                unseen.remove(j); todo.append(j); ids.append(j)
            cloud = pts[ids]; span = float(np.max(np.ptp(cloud[:, :2], axis=0)))
            if len(ids) >= self.min_pts and self.min_span <= span <= self.max_span:
                out.append((np.mean(cloud, axis=0), span, len(ids)))
        return out

    def _track(self, observations, stamp):
        used = set()
        for center, span, count in observations:
            matches = [(float(np.linalg.norm(center[:2]-t["p"][:2])), i)
                       for i, t in enumerate(self.tracks)
                       if i not in used and 0 < stamp-t["t"] <= self.timeout]
            match = min(matches) if matches else None
            if match is None or match[0] > self.assoc:
                self.tracks.append(dict(id=self.next_id, p=center, span=span, n=count, t=stamp, hits=1, v=np.zeros(2), speed=0.0))
                self.next_id += 1; used.add(len(self.tracks)-1); continue
            i = match[1]; track = self.tracks[i]; dt = stamp-track["t"]
            measured = (center[:2]-track["p"][:2])/dt
            speed = float(np.linalg.norm(measured))
            if speed > self.max_speed*1.8:
                self.tracks.append(dict(id=self.next_id, p=center, span=span, n=count, t=stamp, hits=1, v=np.zeros(2), speed=0.0))
                self.next_id += 1; used.add(len(self.tracks)-1); continue
            track["v"] = self.alpha*measured+(1-self.alpha)*track["v"]
            track.update(p=center, span=span, n=count, t=stamp, hits=track["hits"]+1, speed=float(np.linalg.norm(track["v"])))
            used.add(i)
        self.tracks = [t for t in self.tracks if stamp-t["t"] <= self.timeout]

    def _markers(self, stamp, track):
        arr = MarkerArray()
        for ns, mid in (("task2_opponent_recognized", 1), ("task2_opponent_label", 2)):
            m = Marker(); m.header.frame_id = self.frame; m.header.stamp = stamp
            m.ns = ns; m.id = mid; m.action = Marker.DELETE; arr.markers.append(m)
        if track is not None:
            vx, vy = track["v"]; yaw = math.atan2(vy, vx)
            m = Marker(); m.header.frame_id = self.frame; m.header.stamp = stamp
            m.ns = "task2_opponent_recognized"; m.id = 1; m.type = Marker.CUBE; m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, track["p"])
            m.pose.orientation.z = math.sin(yaw/2); m.pose.orientation.w = math.cos(yaw/2)
            m.scale.x = self.length; m.scale.y = max(self.width, track["span"]); m.scale.z = 0.8
            m.color.r, m.color.g, m.color.b, m.color.a = 0.78, 0.12, 0.9, 0.65; arr.markers.append(m)
            label = Marker(); label.header = m.header; label.ns = "task2_opponent_label"; label.id = 2
            label.type = Marker.TEXT_VIEW_FACING; label.action = Marker.ADD; label.pose = m.pose
            label.pose.position.z += 1.1; label.pose.orientation.w = 1.0
            label.scale.z = 0.6; label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = "OTHER VESSEL (LiDAR)"; arr.markers.append(label)
        self.markpub.publish(arr)

    def on_cloud(self, msg):
        if not self.first_cloud_logged:
            self.get_logger().info(f"Received first LiDAR cloud: {msg.width}x{msg.height}, frame={msg.header.frame_id}")
            self.first_cloud_logged = True
        if not msg.header.frame_id: return
        try:
            tf = self.tfbuf.lookup_transform(self.frame, msg.header.frame_id, Time.from_msg(msg.header.stamp), timeout=Duration(seconds=0.08))
        except TransformException:
            try: tf = self.tfbuf.lookup_transform(self.frame, msg.header.frame_id, Time())
            except TransformException as exc:
                self.get_logger().warning(f"No map<-LiDAR TF: {exc}", throttle_duration_sec=3.0); return
        raw = point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        if getattr(raw, "dtype", None) is not None and raw.dtype.names:
            raw = np.column_stack([np.asarray(raw[name], dtype=np.float64) for name in ("x", "y", "z")])
        else:
            raw = np.asarray(list(raw), dtype=np.float64)
        if raw.size == 0:
            self.statpub.publish(Bool(data=False)); self._markers(self.get_clock().now().to_msg(), None); return
        pts = self._to_map(raw.reshape((-1, 3)), tf)
        pts = pts[np.isfinite(pts).all(axis=1)]
        pts = pts[(pts[:, 2] > -0.4) & (pts[:, 2] < 4.0)]
        observations = self._clusters(pts)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if stamp <= 0: stamp = time.monotonic()
        self._track(observations, stamp)
        valid = [t for t in self.tracks if t["hits"] >= self.confirm_hits and self.min_speed <= t["speed"] <= self.max_speed and t["t"] == stamp]
        target = min(valid, key=lambda t: np.linalg.norm(t["p"][:2])) if valid else None
        now = self.get_clock().now().to_msg()
        self.statpub.publish(Bool(data=target is not None)); self._markers(now, target); self.frames += 1
        if target is not None:
            vx, vy = target["v"]; speed = max(target["speed"], 1e-6)
            cx = float(target["p"][0] - vx/speed*self.length/2); cy = float(target["p"][1] - vy/speed*self.length/2)
            yaw = math.atan2(vy, vx)
            tw = TwistStamped(); tw.header.stamp = now; tw.header.frame_id = self.frame
            tw.twist.linear.x = float(vx); tw.twist.linear.y = float(vy); self.twpub.publish(tw)
            tr = TransformStamped(); tr.header.stamp = now; tr.header.frame_id = self.frame; tr.child_frame_id = self.child
            tr.transform.translation.x = cx; tr.transform.translation.y = cy
            tr.transform.rotation.z = math.sin(yaw/2); tr.transform.rotation.w = math.cos(yaw/2); self.tfb.sendTransform(tr)
            self.recognitions += 1
            if self.recognitions == 1 or self.recognitions % 10 == 0:
                self.get_logger().info(f"OTHER VESSEL from LiDAR: {target['n']} pts, span={target['span']:.2f} m, speed={target['speed']:.2f} m/s, center=({cx:.1f},{cy:.1f})")
        elif self.frames == 1 or self.frames % 20 == 0:
            self.get_logger().info(f"LiDAR frames={self.frames}: {len(pts)} points, {len(observations)} size-qualified clusters; waiting for moving target")

def main(args=None):
    rclpy.init(args=args); node = Task2VesselRecognition()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == "__main__": main()




