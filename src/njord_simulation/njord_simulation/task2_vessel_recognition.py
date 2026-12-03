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
            "track_timeout_s": 2.0,
            "shape_history_frames": 10, "shape_history_window_s": 15.0,
            "size_prior_length_m": 2.0, "size_prior_width_m": 1.2,
            "max_estimated_length_m": 2.5, "max_estimated_width_m": 1.5,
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
        self.shape_history_frames = max(2, int(p("shape_history_frames")))
        self.shape_history_window = max(0.1, float(p("shape_history_window_s")))
        self.size_prior_length = float(p("size_prior_length_m"))
        self.size_prior_width = float(p("size_prior_width_m"))
        self.max_estimated_length = float(p("max_estimated_length_m"))
        self.max_estimated_width = float(p("max_estimated_width_m"))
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
                out.append((np.mean(cloud, axis=0), span, len(ids), cloud[:, :2].copy()))
        return out

    @staticmethod
    def _fit_velocity(history):
        """Least-squares ground velocity from several map-frame observations."""
        if len(history) < 2:
            return np.zeros(2, dtype=float)
        times = np.asarray([item[0] for item in history], dtype=float)
        positions = np.asarray([item[1] for item in history], dtype=float)
        centered_times = times - np.mean(times)
        denom = float(centered_times @ centered_times)
        if denom <= 1e-9:
            return np.zeros(2, dtype=float)
        centered_positions = positions - np.mean(positions, axis=0)
        return (centered_times[:, None] * centered_positions).sum(axis=0) / denom

    def _estimate_hull_size(self, track):
        """Estimate hull dimensions from registered returns over a track history.

        Each observed cluster is centered on its measured centroid and rotated
        into the estimated course frame. Returns from multiple scans are pooled;
        configured priors only fill surfaces that remain unobserved.
        """
        history = track["history"][-self.shape_history_frames:]
        if not history:
            return self.size_prior_length, self.size_prior_width
        speed = float(np.linalg.norm(track["v"]))
        if speed > 0.15:
            yaw = math.atan2(float(track["v"][1]), float(track["v"][0]))
        else:
            yaw = 0.0
        c, s = math.cos(yaw), math.sin(yaw)
        rot = np.array([[c, s], [-s, c]], dtype=float)
        registered = [((cloud - center) @ rot.T) for _, center, cloud in history]
        pooled = np.concatenate(registered, axis=0) if registered else np.empty((0, 2))
        if len(pooled) < 2:
            return self.size_prior_length, self.size_prior_width
        low, high = np.quantile(pooled, [0.03, 0.97], axis=0)
        observed = np.maximum(high - low, 0.0)
        length = min(self.max_estimated_length,
                     max(self.size_prior_length, float(observed[0])))
        width = min(self.max_estimated_width,
                    max(self.size_prior_width, float(observed[1])))
        return length, width

    def _track(self, observations, stamp):
        used = set()
        for center, span, count, cloud_xy in observations:
            matches = [(float(np.linalg.norm(center[:2]-t["p"][:2])), i)
                       for i, t in enumerate(self.tracks)
                       if i not in used and 0 < stamp-t["t"] <= self.timeout]
            match = min(matches) if matches else None
            if match is None or match[0] > self.assoc:
                self.tracks.append(dict(
                    id=self.next_id, p=center, span=span, n=count, t=stamp,
                    hits=1, v=np.zeros(2), speed=0.0, length=self.size_prior_length,
                    width=self.size_prior_width,
                    history=[(stamp, center[:2].copy(), cloud_xy.copy())]))
                self.next_id += 1; used.add(len(self.tracks)-1); continue
            i = match[1]; track = self.tracks[i]
            history = track["history"]
            history.append((stamp, center[:2].copy(), cloud_xy.copy()))
            history[:] = [item for item in history
                          if 0.0 <= stamp-item[0] <= self.shape_history_window]
            if len(history) > self.shape_history_frames:
                del history[:-self.shape_history_frames]
            measured = self._fit_velocity(history)
            speed = float(np.linalg.norm(measured))
            if speed > self.max_speed*1.8:
                self.tracks.append(dict(
                    id=self.next_id, p=center, span=span, n=count, t=stamp,
                    hits=1, v=np.zeros(2), speed=0.0,
                    length=self.size_prior_length, width=self.size_prior_width,
                    history=[(stamp, center[:2].copy(), cloud_xy.copy())]))
                self.next_id += 1; used.add(len(self.tracks)-1); continue
            track["v"] = measured
            track.update(p=center, span=span, n=count, t=stamp,
                         hits=track["hits"]+1, speed=speed)
            track["length"], track["width"] = self._estimate_hull_size(track)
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
            m.pose.position.x, m.pose.position.y = map(float, track["p"][:2])
            m.pose.position.z = float(track["p"][2])
            m.pose.orientation.z = math.sin(yaw/2); m.pose.orientation.w = math.cos(yaw/2)
            m.scale.x = float(track["length"]); m.scale.y = float(track["width"]); m.scale.z = 0.8
            m.color.r, m.color.g, m.color.b, m.color.a = 0.78, 0.12, 0.9, 0.65; arr.markers.append(m)
            label = Marker(); label.header = m.header; label.ns = "task2_opponent_label"; label.id = 2
            label.type = Marker.TEXT_VIEW_FACING; label.action = Marker.ADD; label.pose = m.pose
            label.pose.position.z += 1.1; label.pose.orientation.w = 1.0
            label.scale.z = 0.6; label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = (f"OTHER VESSEL (LiDAR)\n{track['length']:.1f} x "
                          f"{track['width']:.1f} m\n{track['speed']:.2f} m/s")
            arr.markers.append(label)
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
            vx, vy = target["v"]
            yaw = math.atan2(vy, vx)
            tw = TwistStamped(); tw.header.stamp = now; tw.header.frame_id = self.frame
            tw.twist.linear.x = float(vx); tw.twist.linear.y = float(vy); self.twpub.publish(tw)
            tr = TransformStamped(); tr.header.stamp = now; tr.header.frame_id = self.frame; tr.child_frame_id = self.child
            tr.transform.translation.x = float(target["p"][0])
            tr.transform.translation.y = float(target["p"][1])
            tr.transform.rotation.z = math.sin(yaw/2); tr.transform.rotation.w = math.cos(yaw/2); self.tfb.sendTransform(tr)
            self.recognitions += 1
            if self.recognitions == 1 or self.recognitions % 10 == 0:
                self.get_logger().info(
                    f"OTHER VESSEL from LiDAR: {target['n']} pts, "
                    f"estimated hull={target['length']:.2f}x{target['width']:.2f} m, "
                    f"multi-frame speed={target['speed']:.2f} m/s, "
                    f"center=({target['p'][0]:.1f},{target['p'][1]:.1f})")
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




