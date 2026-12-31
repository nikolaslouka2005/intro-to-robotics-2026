import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker
import math


class Radar(Node):
    def __init__(self):
        super().__init__('laser_tripwire_node')

        # Create Subscriber
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # Create Publisher for RViz marker
        self.marker_pub = self.create_publisher(
            Marker,
            '/radar_marker',
            10
        )

        self.get_logger().info('Radar node started.')

    def scan_callback(self, msg: LaserScan):
        closest_range = None
        closest_angle = None

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue

            angle = msg.angle_min + i * msg.angle_increment

            if closest_range is None or r < closest_range:
                closest_range = r
                closest_angle = angle

        # No valid return in the scan: delete marker
        if closest_range is None:
            self.clear_marker(msg.header)
            return

        self.publish_marker(closest_range, closest_angle, msg.header)


        self.get_logger().info(
            f'PING! Obstacle {closest_range:.2f} m at {math.degrees(closest_angle):.1f}°'
        )
    
    def clear_marker(self, header):
        """
        Clear the obstacle Marker
        """
        marker = Marker()
        marker.header.frame_id = header.frame_id
        marker.header.stamp = header.stamp
        marker.ns = 'radar'
        marker.id = 1
        marker.action = Marker.DELETE
        self.marker_pub.publish(marker)



    def publish_marker(self, dist, angle, header):
        """
        Publish a red sphere where the obstacle is detected.
        """
        marker = Marker()
        marker.header.frame_id = header.frame_id
        marker.header.stamp = header.stamp
        marker.ns = 'radar'
        marker.id = 1
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        # Position in the laser frame
        marker.pose.position.x = dist * math.cos(angle)
        marker.pose.position.y = dist * math.sin(angle)
        marker.pose.position.z = 0.0

        marker.scale.x = 0.05
        marker.scale.y = 0.05
        marker.scale.z = 0.05

        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        marker.lifetime.sec = 0

        # Publish the marker
        self.marker_pub.publish(marker)


def main(args = None):
    node = None
    try:
        rclpy.init(args = args)
        node = Radar()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()