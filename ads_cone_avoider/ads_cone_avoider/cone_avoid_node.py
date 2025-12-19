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
from collections import deque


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
        self.declare_parameter("color_agnostic", False)  # Ignore colors, use geometry only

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
        self.all_cones = []    # All cones for color-agnostic mode
        self.last_detection_time = None
        
        # Steering smoothing
        self.last_steer = 0.0
        self.steer_history = deque(maxlen=5)  # For averaging
        self.last_target = None  # For target smoothing

        self.get_logger().info("ConeFollowNode initialized")
        self._log_parameters()

    def _log_parameters(self) -> None:
        """Log all parameter values."""
        params = [
            "base_speed", "max_steer_angle", "lookahead_distance",
            "lateral_gain", "heading_gain", "track_width", "color_agnostic"
        ]
        for p in params:
            val = self.get_parameter(p).value
            self.get_logger().info(f"  {p}: {val}")

    def detection_cb(self, msg: Detection3DArray) -> None:
        """Process incoming detections and separate by cone color."""
        self.blue_cones = []
        self.yellow_cones = []
        self.all_cones = []
        
        color_agnostic = bool(self.get_parameter("color_agnostic").value)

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

            # Store all cones for color-agnostic mode
            self.all_cones.append((x, y))
            
            if not color_agnostic:
                # Classify by color from class_id (name from logical camera)
                # Blue cones = LEFT boundary (positive y in vehicle frame)
                # Yellow cones = RIGHT boundary (negative y in vehicle frame)
                if "blue" in class_id:
                    self.blue_cones.append((x, y))
                elif "yellow" in class_id:
                    self.yellow_cones.append((x, y))
                else:
                    # Unknown cone - classify by lateral position
                    if y > 0:
                        self.blue_cones.append((x, y))
                    else:
                        self.yellow_cones.append((x, y))

        self.last_detection_time = self.get_clock().now()

        # Log cone counts
        if color_agnostic:
            if self.all_cones:
                self.get_logger().info(f"Detected: {len(self.all_cones)} cones (color-agnostic mode)")
        else:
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
        color_agnostic = bool(self.get_parameter("color_agnostic").value)

        if color_agnostic:
            return self._compute_target_agnostic(lookahead, track_width)
        else:
            return self._compute_target_colored(lookahead, track_width)
    
    def _compute_target_agnostic(self, lookahead: float, track_width: float) -> tuple:
        """
        Color-agnostic path finding: finds pairs of cones forming gates
        regardless of color, using only geometry.
        """
        if len(self.all_cones) < 2:
            return None
        
        # Sort all cones by forward distance
        cones_sorted = sorted(self.all_cones, key=lambda c: c[0])
        
        # Find gate pairs: two cones at similar X distance, one on each side
        best_pair = None
        best_score = float('inf')
        
        for i, (x1, y1) in enumerate(cones_sorted):
            for j, (x2, y2) in enumerate(cones_sorted):
                if i >= j:
                    continue
                
                # Cones should be at similar X (within 3m)
                x_diff = abs(x1 - x2)
                if x_diff > 3.0:
                    continue
                
                # Cones should be on OPPOSITE sides of the car (one +Y, one -Y)
                # This ensures we're finding a gate, not two cones on same side
                if y1 * y2 > 0:  # Same sign = same side
                    continue
                
                # Check lateral separation is reasonable (1.5m to 6m)
                lateral_sep = abs(y1 - y2)
                if lateral_sep < 1.5 or lateral_sep > 6.0:
                    continue
                
                # Score: prefer pairs near lookahead distance
                avg_x = (x1 + x2) / 2.0
                score = abs(avg_x - lookahead)
                
                if score < best_score:
                    best_score = score
                    best_pair = ((x1, y1), (x2, y2))
        
        if best_pair is not None:
            (x1, y1), (x2, y2) = best_pair
            target_x = (x1 + x2) / 2.0
            target_y = (y1 + y2) / 2.0
            return (target_x, target_y)
        
        # Fallback: aim between the two nearest cones ahead
        ahead_cones = [(x, y) for x, y in cones_sorted if x >= lookahead * 0.3]
        if len(ahead_cones) >= 2:
            # Find the two nearest cones and split between them
            c1, c2 = ahead_cones[0], ahead_cones[1]
            target_x = (c1[0] + c2[0]) / 2.0
            target_y = (c1[1] + c2[1]) / 2.0
            return (target_x, target_y)
        elif len(ahead_cones) == 1:
            # Single cone - offset away from it
            x, y = ahead_cones[0]
            offset = track_width / 2.0 if y > 0 else -track_width / 2.0
            return (x, y - offset)
        
        return None
    
    def _compute_target_colored(self, lookahead: float, track_width: float) -> tuple:
        """
        Color-based path finding: uses blue=left, yellow=right convention.
        """
        if not self.blue_cones and not self.yellow_cones:
            return None

        # Sort cones by X distance (forward)
        blue_sorted = sorted(self.blue_cones, key=lambda c: c[0])
        yellow_sorted = sorted(self.yellow_cones, key=lambda c: c[0])

        # If we have both colors, find matching pairs at similar X distances
        if blue_sorted and yellow_sorted:
            best_pair = None
            best_score = float('inf')
            
            for bx, by in blue_sorted:
                for yx, yy in yellow_sorted:
                    # Cones should be at similar X (within 3m of each other)
                    x_diff = abs(bx - yx)
                    if x_diff > 3.0:
                        continue
                    
                    # Blue should be LEFT of yellow (by > yy in vehicle frame)
                    if by <= yy:
                        continue
                    
                    # Check lateral separation is reasonable (1m to 6m)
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
        target_x = lookahead
        
        if blue_sorted:
            for x, y in blue_sorted:
                if x >= lookahead * 0.5:
                    target_x = x
                    target_y = y - track_width / 2.0
                    return (target_x, target_y)
        
        if yellow_sorted:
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
                
                # Smooth the target point
                if self.last_target is not None:
                    lx, ly = self.last_target
                    # Only smooth if target didn't jump too far (sanity check)
                    if abs(target_x - lx) < 5.0 and abs(target_y - ly) < 2.0:
                        alpha = 0.4  # Smoothing factor
                        target_x = alpha * target_x + (1 - alpha) * lx
                        target_y = alpha * target_y + (1 - alpha) * ly
                self.last_target = (target_x, target_y)

                # Pure pursuit-like steering calculation
                # Steering angle proportional to lateral offset and heading to target
                lateral_error = target_y  # Positive = target is to our left
                heading_to_target = math.atan2(target_y, target_x)

                # Combine lateral and heading control
                # Positive steering = turn left, positive target_y = target is left
                # So we want POSITIVE steer when target is left (no negation needed)
                raw_steer = lateral_gain * lateral_error + heading_gain * heading_to_target

                # Clamp steering angle
                raw_steer = max(-max_steer, min(max_steer, raw_steer))
                
                # Smooth steering with moving average
                self.steer_history.append(raw_steer)
                steer = sum(self.steer_history) / len(self.steer_history)
                
                # Also apply rate limiting
                max_steer_rate = 0.15  # Max change per cycle (~3 rad/s at 20Hz)
                steer_delta = steer - self.last_steer
                if abs(steer_delta) > max_steer_rate:
                    steer = self.last_steer + max_steer_rate * (1 if steer_delta > 0 else -1)
                self.last_steer = steer

                cmd.steering_angle = steer

                self.get_logger().info(
                    f"Target: ({target_x:.1f}, {target_y:.1f}), steer: {math.degrees(steer):.1f}°"
                )
        else:
            # Keep last steering angle when detections are stale (gradual decay)
            self.last_steer *= 0.95
            cmd.steering_angle = self.last_steer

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

