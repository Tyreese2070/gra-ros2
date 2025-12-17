"""
Cone Following Node

Drives between cones using blue cones as left boundary and yellow cones as right boundary.
Computes a target steering angle to follow the centerline between detected cones.
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from vision_msgs.msg import Detection3DArray
from ackermann_msgs.msg import AckermannDrive


class ConeAvoidNode(Node):
    """
    Cone following node that drives between blue (left) and yellow (right) cones.
    Uses a simple pure-pursuit-like approach to steer towards the centerline.
    """

    def __init__(self):
        super().__init__("cone_avoid_node")

        # Declare all configurable parameters
        self.declare_parameter("base_speed", 2.0)
        self.declare_parameter("max_steer_angle", 0.6)
        self.declare_parameter("lookahead_distance", 5.0)
        self.declare_parameter("lateral_gain", 0.5)
        self.declare_parameter("heading_gain", 0.8)
        self.declare_parameter("track_width", 3.0)

        # QoS profile matching the perception bridge output
        qos_sub = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.sub = self.create_subscription(
            Detection3DArray,
            "/ads_dv/detections",
            self.detection_cb,
            qos_sub
        )

        self.pub = self.create_publisher(
            AckermannDrive,
            "/ackermann_cmd",
            10
        )

        # Timer to keep publishing commands
        self.create_timer(0.05, self.timer_cb)  # 20 Hz

        # Cone storage
        self.blue_cones = []   # Left boundary (positive y in track frame)
        self.yellow_cones = [] # Right boundary (negative y in track frame)
        self.last_detection_time = None

        self.get_logger().info("ConeFollowNode initialized")
        self._log_parameters()

    def _log_parameters(self) -> None:
        """Log all parameter values."""
        params = [
            "base_speed", "max_steer_angle", "lookahead_distance",
            "lateral_gain", "heading_gain", "track_width"
        ]
        for p in params:
            val = self.get_parameter(p).value
            self.get_logger().info(f"  {p}: {val}")

    def detection_cb(self, msg: Detection3DArray) -> None:
        """Process incoming detections and separate by cone color."""
        self.blue_cones = []
        self.yellow_cones = []

        for det in msg.detections:
            if not det.results:
                continue

            p = det.results[0].pose.pose.position
            # Logical camera coordinates: X forward, Y left (same as vehicle frame)
            x, y = p.x, p.y
            class_id = det.results[0].hypothesis.class_id.lower() if det.results[0].hypothesis.class_id else ""

            # Only consider cones ahead
            if x <= 0.5:
                continue

            # Classify by color from class_id (name from logical camera)
            # Blue cones = LEFT boundary (positive y in vehicle frame)
            # Yellow cones = RIGHT boundary (negative y in vehicle frame)
            if "blue" in class_id:
                self.blue_cones.append((x, y))
            elif "yellow" in class_id:
                self.yellow_cones.append((x, y))
            else:
                # Unknown cone - classify by lateral position
                # Blue typically on left (positive y), yellow on right (negative y)
                if y > 0:
                    self.blue_cones.append((x, y))
                else:
                    self.yellow_cones.append((x, y))

        self.last_detection_time = self.get_clock().now()

        # Debug: Log first cone positions to understand coordinate system
        if self.blue_cones:
            b = self.blue_cones[0]
            self.get_logger().info(f"DEBUG: First blue cone at x={b[0]:.1f}, y={b[1]:.1f}")
        if self.yellow_cones:
            y = self.yellow_cones[0]
            self.get_logger().info(f"DEBUG: First yellow cone at x={y[0]:.1f}, y={y[1]:.1f}")

        # Log cone counts
        if self.blue_cones or self.yellow_cones:
            self.get_logger().info(
                f"Detected: {len(self.blue_cones)} blue (left), {len(self.yellow_cones)} yellow (right)"
            )

    def compute_target_point(self) -> tuple:
        """
        Compute a target point to steer towards based on visible cones.
        Uses path-following approach: finds nearest cone pair and computes midpoint.
        Returns (target_x, target_y) or None if insufficient data.
        """
        lookahead = float(self.get_parameter("lookahead_distance").value)
        track_width = float(self.get_parameter("track_width").value)

        if not self.blue_cones and not self.yellow_cones:
            return None

        # Strategy: Find cone pairs (one blue, one yellow) that form gate crossings
        # Pick the pair at approximately lookahead distance and aim for their midpoint
        
        # Sort cones by X distance (forward)
        blue_sorted = sorted(self.blue_cones, key=lambda c: c[0])
        yellow_sorted = sorted(self.yellow_cones, key=lambda c: c[0])

        # If we have both colors, find matching pairs at similar X distances
        if blue_sorted and yellow_sorted:
            # Find best pair near lookahead distance
            best_pair = None
            best_score = float('inf')
            
            for bx, by in blue_sorted:
                for yx, yy in yellow_sorted:
                    # Cones should be at similar X (within 3m of each other)
                    x_diff = abs(bx - yx)
                    if x_diff > 3.0:
                        continue
                    
                    # Blue should be LEFT of yellow (by > yy in vehicle frame where +Y is left)
                    # This is the key constraint that ensures proper pairing
                    if by <= yy:
                        continue  # Wrong order - blue is not left of yellow
                    
                    # Check lateral separation is reasonable (1m to 6m typical track width)
                    lateral_sep = by - yy
                    if lateral_sep < 1.0 or lateral_sep > 6.0:
                        continue
                    
                    # Score: prefer pairs near lookahead distance
                    avg_x = (bx + yx) / 2.0
                    score = abs(avg_x - lookahead)
                    
                    if score < best_score:
                        best_score = score
                        best_pair = ((bx, by), (yx, yy))
            
            if best_pair is not None:
                (bx, by), (yx, yy) = best_pair
                target_x = (bx + yx) / 2.0
                target_y = (by + yy) / 2.0
                return (target_x, target_y)
        
        # Fallback: Use single boundary with offset
        # Find closest cone to lookahead that's ahead
        target_x = lookahead
        
        if blue_sorted:
            # Blue = left boundary, offset right (negative Y direction)
            for x, y in blue_sorted:
                if x >= lookahead * 0.5:
                    target_x = x
                    target_y = y - track_width / 2.0
                    return (target_x, target_y)
        
        if yellow_sorted:
            # Yellow = right boundary, offset left (positive Y direction)
            for x, y in yellow_sorted:
                if x >= lookahead * 0.5:
                    target_x = x
                    target_y = y + track_width / 2.0
                    return (target_x, target_y)
        
        return None

    def timer_cb(self) -> None:
        """Periodic callback to compute and publish steering commands."""
        # Get parameters
        base_speed = float(self.get_parameter("base_speed").value)
        max_steer = float(self.get_parameter("max_steer_angle").value)
        lateral_gain = float(self.get_parameter("lateral_gain").value)
        heading_gain = float(self.get_parameter("heading_gain").value)

        # Build command
        cmd = AckermannDrive()
        cmd.speed = base_speed
        cmd.steering_angle = 0.0

        # Check if detections are stale (> 0.5 second old)
        detections_stale = True
        if self.last_detection_time is not None:
            age = (self.get_clock().now() - self.last_detection_time).nanoseconds / 1e9
            detections_stale = age > 0.5

        if not detections_stale:
            target = self.compute_target_point()

            if target is not None:
                target_x, target_y = target

                # Pure pursuit-like steering calculation
                # Steering angle proportional to lateral offset and heading to target
                lateral_error = target_y  # Positive = target is to our left
                heading_to_target = math.atan2(target_y, target_x)

                # Combine lateral and heading control
                # Positive steering = turn left, positive target_y = target is left
                # So we want POSITIVE steer when target is left (no negation needed)
                steer = lateral_gain * lateral_error + heading_gain * heading_to_target

                # Clamp steering angle
                steer = max(-max_steer, min(max_steer, steer))

                cmd.steering_angle = steer

                self.get_logger().info(
                    f"Target: ({target_x:.1f}, {target_y:.1f}), steer: {math.degrees(steer):.1f}°"
                )

        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ConeAvoidNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()

