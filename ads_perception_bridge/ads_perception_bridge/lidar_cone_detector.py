"""
LiDAR Cone Detector Node

Detects cones from point cloud data using clustering.
This is a realistic perception approach - no "cheating" with perfect ground truth.

Improvements:
- Temporal tracking: tracks cones across frames for stability
- Confidence scoring: cones seen multiple times get higher confidence
- Smoothing: reduces jitter in cone positions
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from geometry_msgs.msg import Pose
import struct
from collections import deque
import time


class TrackedCone:
    """A cone being tracked across multiple frames."""
    def __init__(self, x, y, z):
        self.x = x
        self.y = y
        self.z = z
        self.hits = 1
        self.misses = 0
        self.last_seen = time.time()
        # Smoothing with exponential moving average
        self.smooth_x = x
        self.smooth_y = y
    
    def update(self, x, y, z, alpha=0.3):
        """Update position with exponential smoothing."""
        self.smooth_x = alpha * x + (1 - alpha) * self.smooth_x
        self.smooth_y = alpha * y + (1 - alpha) * self.smooth_y
        self.x = x
        self.y = y
        self.z = z
        self.hits += 1
        self.misses = 0
        self.last_seen = time.time()
    
    def distance_to(self, x, y):
        """2D distance to another point."""
        return np.sqrt((self.smooth_x - x)**2 + (self.smooth_y - y)**2)


class LidarConeDetector(Node):
    """
    Detect cones from LiDAR point cloud using simple clustering.
    No color information available from LiDAR - outputs generic "cone" class.
    """

    def __init__(self):
        super().__init__("lidar_cone_detector")

        # Parameters
        # LiDAR is at z=0.6m, ground is at z=0 in world frame -> z=-0.6 in LiDAR frame
        self.declare_parameter("min_height", 0.05)     # Min cone height from ground
        self.declare_parameter("max_height", 0.6)      # Max cone height (cones are ~0.3m tall)
        self.declare_parameter("min_distance", 1.5)    # Min detection range (LiDAR min is 1.5m)
        self.declare_parameter("max_distance", 25.0)   # Max detection range
        self.declare_parameter("ground_height", -0.6)  # Ground plane Z level in LiDAR frame
        self.declare_parameter("cluster_tolerance", 0.4)  # Points within this distance are same object
        self.declare_parameter("min_cluster_size", 2)  # Min points to be a cone
        self.declare_parameter("max_cluster_size", 200)  # Max points (filter large objects)
        self.declare_parameter("tracking_distance", 0.5)  # Max distance to associate with tracked cone
        self.declare_parameter("min_hits", 2)  # Min detections before publishing
        self.declare_parameter("max_misses", 3)  # Remove cone after this many misses
        self.declare_parameter("smoothing_alpha", 0.4)  # EMA smoothing factor (higher = more responsive)
        
        self.msg_count = 0
        self.tracked_cones = []  # List of TrackedCone objects
        self.last_publish_time = time.time()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )

        self.sub = self.create_subscription(
            PointCloud2,
            "/velodyne_points",
            self.pointcloud_cb,
            qos
        )

        self.pub = self.create_publisher(
            Detection3DArray,
            "/ads_dv/detections",
            10
        )

        self.get_logger().info("LidarConeDetector initialized")
        self.get_logger().info("  Subscribing to: /velodyne_points")
        self.get_logger().info("  Publishing to:  /ads_dv/detections")
        self._log_parameters()

    def _log_parameters(self):
        params = ["min_height", "max_height", "min_distance", "max_distance",
                  "ground_height", "cluster_tolerance", "min_cluster_size", "max_cluster_size",
                  "tracking_distance", "min_hits", "max_misses", "smoothing_alpha"]
        for p in params:
            self.get_logger().info(f"  {p}: {self.get_parameter(p).value}")

    def pointcloud_cb(self, msg: PointCloud2):
        """Process incoming point cloud and detect cones."""
        self.msg_count += 1
        
        # Parse point cloud
        points = self._parse_pointcloud(msg)
        
        # Debug: log stats every 10 messages
        if self.msg_count % 10 == 1:
            if len(points) > 0:
                self.get_logger().info(f"PointCloud: {len(points)} pts, Z range: [{points[:,2].min():.2f}, {points[:,2].max():.2f}]")
            else:
                self.get_logger().warn("PointCloud: 0 points received!")
                return
        
        if len(points) == 0:
            return

        # Get parameters
        min_height = self.get_parameter("min_height").value
        max_height = self.get_parameter("max_height").value
        min_dist = self.get_parameter("min_distance").value
        max_dist = self.get_parameter("max_distance").value
        ground_z = self.get_parameter("ground_height").value

        # Filter points that could be cones
        # - Above ground but not too high
        # - Within detection range
        cone_candidates = []
        for p in points:
            x, y, z = p[0], p[1], p[2]
            dist = np.sqrt(x*x + y*y)
            height_above_ground = z - ground_z
            
            if (min_dist < dist < max_dist and 
                min_height < height_above_ground < max_height and
                x > 0.5):  # Only ahead of vehicle
                cone_candidates.append([x, y, z])

        if self.msg_count % 10 == 1:
            self.get_logger().info(f"Cone candidates: {len(cone_candidates)} (min_h={min_height}, max_h={max_height}, ground_z={ground_z})")

        if len(cone_candidates) < 2:
            return

        cone_candidates = np.array(cone_candidates)

        # Simple clustering (Euclidean)
        clusters = self._cluster_points(cone_candidates)

        # Get tracking parameters
        tracking_dist = self.get_parameter("tracking_distance").value
        min_hits = self.get_parameter("min_hits").value
        max_misses = self.get_parameter("max_misses").value
        alpha = self.get_parameter("smoothing_alpha").value

        # Extract cluster centroids
        current_detections = []
        for cluster in clusters:
            if len(cluster) < self.get_parameter("min_cluster_size").value:
                continue
            if len(cluster) > self.get_parameter("max_cluster_size").value:
                continue
            centroid = np.mean(cluster, axis=0)
            current_detections.append((centroid[0], centroid[1], centroid[2], len(cluster)))

        # Update tracked cones
        matched = [False] * len(current_detections)
        
        for tc in self.tracked_cones:
            best_match = None
            best_dist = tracking_dist
            
            for i, (x, y, z, pts) in enumerate(current_detections):
                if matched[i]:
                    continue
                dist = tc.distance_to(x, y)
                if dist < best_dist:
                    best_dist = dist
                    best_match = i
            
            if best_match is not None:
                x, y, z, pts = current_detections[best_match]
                tc.update(x, y, z, alpha)
                matched[best_match] = True
            else:
                tc.misses += 1
        
        # Add new tracked cones
        for i, (x, y, z, pts) in enumerate(current_detections):
            if not matched[i]:
                self.tracked_cones.append(TrackedCone(x, y, z))
        
        # Remove stale cones
        self.tracked_cones = [tc for tc in self.tracked_cones if tc.misses < max_misses]
        
        # Also remove cones that are now behind the vehicle
        self.tracked_cones = [tc for tc in self.tracked_cones if tc.smooth_x > 0.5]

        # Convert stable tracked cones to detections
        detections = Detection3DArray()
        detections.header = msg.header

        stable_count = 0
        for tc in self.tracked_cones:
            if tc.hits < min_hits:
                continue  # Not stable enough yet
            
            stable_count += 1
            det = Detection3D()
            det.header = msg.header

            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = "cone"
            # Confidence based on how many times we've seen it
            hyp.hypothesis.score = min(0.99, 0.5 + 0.1 * tc.hits)

            pose = Pose()
            pose.position.x = float(tc.smooth_x)  # Use smoothed position
            pose.position.y = float(tc.smooth_y)
            pose.position.z = float(tc.z)
            pose.orientation.w = 1.0
            hyp.pose.pose = pose

            det.results.append(hyp)
            detections.detections.append(det)

        if detections.detections:
            self.pub.publish(detections)
            if self.msg_count % 10 == 1:
                self.get_logger().info(f"Publishing {len(detections.detections)} stable cones (tracking {len(self.tracked_cones)} total)")

    def _parse_pointcloud(self, msg: PointCloud2) -> np.ndarray:
        """Parse PointCloud2 message to numpy array of XYZ points."""
        # Find field offsets
        x_offset = y_offset = z_offset = None
        for field in msg.fields:
            if field.name == 'x':
                x_offset = field.offset
            elif field.name == 'y':
                y_offset = field.offset
            elif field.name == 'z':
                z_offset = field.offset

        if x_offset is None or y_offset is None or z_offset is None:
            return np.array([])

        points = []
        point_step = msg.point_step
        data = msg.data

        for i in range(0, len(data), point_step):
            try:
                x = struct.unpack_from('f', data, i + x_offset)[0]
                y = struct.unpack_from('f', data, i + y_offset)[0]
                z = struct.unpack_from('f', data, i + z_offset)[0]
                
                # Filter invalid points
                if not (np.isnan(x) or np.isnan(y) or np.isnan(z)):
                    if not (np.isinf(x) or np.isinf(y) or np.isinf(z)):
                        points.append([x, y, z])
            except struct.error:
                continue

        return np.array(points) if points else np.array([])

    def _cluster_points(self, points: np.ndarray) -> list:
        """
        Simple Euclidean clustering without sklearn dependency.
        """
        tolerance = self.get_parameter("cluster_tolerance").value
        
        if len(points) == 0:
            return []

        # Simple greedy clustering
        used = [False] * len(points)
        clusters = []

        for i in range(len(points)):
            if used[i]:
                continue

            # Start new cluster
            cluster = [points[i]]
            used[i] = True
            queue = [i]

            while queue:
                current = queue.pop(0)
                current_point = points[current]

                # Find neighbors
                for j in range(len(points)):
                    if used[j]:
                        continue
                    
                    # 2D distance (x, y only - ignore height differences)
                    dist = np.sqrt((points[j][0] - current_point[0])**2 + 
                                   (points[j][1] - current_point[1])**2)
                    
                    if dist < tolerance:
                        used[j] = True
                        cluster.append(points[j])
                        queue.append(j)

            clusters.append(np.array(cluster))

        return clusters


def main(args=None):
    rclpy.init(args=args)
    node = LidarConeDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
