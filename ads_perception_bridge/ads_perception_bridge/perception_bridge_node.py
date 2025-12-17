"""
Perception Bridge Node

Converts visualization_msgs/MarkerArray from detection systems (e.g., Ultralytics)
into vision_msgs/Detection3DArray for downstream planners and controllers.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from visualization_msgs.msg import MarkerArray
from vision_msgs.msg import Detection3DArray, Detection3D, ObjectHypothesisWithPose
from std_msgs.msg import Header


class DetectionBridge(Node):
    """Bridge node that converts MarkerArray to Detection3DArray."""

    def __init__(self):
        super().__init__("detection_bridge")

        # QoS profile to match typical marker publishers (best effort for visualization)
        qos_sub = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # QoS profile for detection output (reliable for downstream consumers)
        qos_pub = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.sub = self.create_subscription(
            MarkerArray,
            "/detection_marker",
            self.marker_cb,
            qos_sub
        )

        self.pub = self.create_publisher(
            Detection3DArray,
            "/ads_dv/detections",
            qos_pub
        )

        self.get_logger().info("DetectionBridge initialized")
        self.get_logger().info("  Subscribing to: /detection_marker")
        self.get_logger().info("  Publishing to:  /ads_dv/detections")

    def marker_cb(self, msg: MarkerArray) -> None:
        """Convert MarkerArray to Detection3DArray and publish."""
        num_markers = len(msg.markers)
        self.get_logger().info(f"Got {num_markers} markers")

        out = Detection3DArray()

        # Set header from first marker, or create default header
        if msg.markers:
            out.header = msg.markers[0].header
        else:
            out.header = Header()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = "base_link"

        for m in msg.markers:
            det = Detection3D()
            det.header = m.header

            hyp = ObjectHypothesisWithPose()
            # Use marker text as class_id (e.g., "cone", "blue_cone", "yellow_cone")
            hyp.hypothesis.class_id = m.text if m.text else m.ns
            hyp.hypothesis.score = 1.0  # Assume high confidence

            # Copy pose from marker
            hyp.pose.pose.position.x = m.pose.position.x
            hyp.pose.pose.position.y = m.pose.position.y
            hyp.pose.pose.position.z = m.pose.position.z
            hyp.pose.pose.orientation.x = m.pose.orientation.x
            hyp.pose.pose.orientation.y = m.pose.orientation.y
            hyp.pose.pose.orientation.z = m.pose.orientation.z
            hyp.pose.pose.orientation.w = m.pose.orientation.w

            det.results.append(hyp)
            out.detections.append(det)

        self.pub.publish(out)
        self.get_logger().info(f"Publishing {len(out.detections)} detections")


def main(args=None):
    rclpy.init(args=args)
    node = DetectionBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
