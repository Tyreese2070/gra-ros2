"""
Logical Camera to Marker Node

Converts ros_gz_interfaces/LogicalCameraImage from Gazebo's logical camera
into visualization_msgs/MarkerArray for the perception bridge.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from ros_gz_interfaces.msg import LogicalCameraImage
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA


class LogicalCameraToMarker(Node):
    """Convert LogicalCameraImage to MarkerArray for visualization and detection."""

    def __init__(self):
        super().__init__("logical_camera_to_marker")

        # QoS profile matching ros_gz_bridge output (RELIABLE from Gazebo)
        qos_sub = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # QoS profile for marker output (best effort for visualization compatibility)
        qos_pub = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.sub = self.create_subscription(
            LogicalCameraImage,
            "/logical_camera",
            self.camera_cb,
            qos_sub
        )

        self.pub = self.create_publisher(
            MarkerArray,
            "/detection_marker",
            qos_pub
        )

        # Colors for different cone types
        self.colors = {
            "blue": ColorRGBA(r=0.0, g=0.0, b=1.0, a=1.0),
            "yellow": ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.0),
            "orange": ColorRGBA(r=1.0, g=0.5, b=0.0, a=1.0),
            "default": ColorRGBA(r=0.5, g=0.5, b=0.5, a=1.0),
        }

        self.get_logger().info("LogicalCameraToMarker initialized")
        self.get_logger().info("  Subscribing to: /logical_camera")
        self.get_logger().info("  Publishing to:  /detection_marker")

    def get_color(self, name: str) -> ColorRGBA:
        """Get color based on object name."""
        name_lower = name.lower()
        for key, color in self.colors.items():
            if key in name_lower:
                return color
        return self.colors["default"]

    def camera_cb(self, msg: LogicalCameraImage) -> None:
        """Convert LogicalCameraImage to MarkerArray."""
        num_models = len(msg.model)
        self.get_logger().info(f"Logical camera detected {num_models} objects")

        marker_array = MarkerArray()

        for i, model in enumerate(msg.model):
            marker = Marker()
            marker.header = msg.header
            marker.header.frame_id = msg.header.frame_id if msg.header.frame_id else "logical_camera_link"
            marker.ns = "logical_camera_detections"
            marker.id = i
            marker.type = Marker.CYLINDER  # Cones are roughly cylindrical
            marker.action = Marker.ADD

            # Position from the model pose (relative to logical camera)
            marker.pose.position.x = model.pose.position.x
            marker.pose.position.y = model.pose.position.y
            marker.pose.position.z = model.pose.position.z
            marker.pose.orientation = model.pose.orientation

            # Standard cone size
            marker.scale.x = 0.3  # diameter
            marker.scale.y = 0.3  # diameter
            marker.scale.z = 0.5  # height

            # Color based on name
            marker.color = self.get_color(model.name)

            # Store object name in text field for detection bridge
            marker.text = model.name

            # Lifetime - markers expire after 0.5s if not refreshed
            marker.lifetime.sec = 0
            marker.lifetime.nanosec = 500000000  # 0.5 seconds

            marker_array.markers.append(marker)

        self.pub.publish(marker_array)
        self.get_logger().info(f"Published {len(marker_array.markers)} markers")


def main(args=None):
    rclpy.init(args=args)
    node = LogicalCameraToMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
