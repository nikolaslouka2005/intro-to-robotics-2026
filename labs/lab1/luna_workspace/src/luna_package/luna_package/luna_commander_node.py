import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class LunaCommanderNode(Node):
    # Publishes velocity commands to move Luna around.

    def __init__(self) -> None:
        super().__init__('luna_commander')

        # One-off parameters
        self.declare_parameter('topic_name', 'cmd_vel')
        topic_name = self.get_parameter('topic_name').value

        # Continuously read parameters (can change them at runtime)
        self.declare_parameter('period', 0.5)
        self.declare_parameter('linear_speed', 0.2)
        self.declare_parameter('angular_speed', 0.5)

        self.pub = self.create_publisher(Twist, topic_name, 10)
        # Timer uses the current value of period only at creation time
        period = self.get_parameter('period').value
        self.timer = self.create_timer(period, self.timer_callback)
    
    def timer_callback(self) -> None:
        # Ask again for parameter values that may have changed
        v = self.get_parameter('linear_speed').value
        w = self.get_parameter('angular_speed').value

        # Pick one of the four moves at random
        msg = Twist()
        move = random.choice(['forward', 'backward', 'left', 'right'])
        if move == 'forward':
            msg.linear.x = v
        elif move == 'backward':
            msg.linear.x = -v
        elif move == 'left':
            msg.angular.z = w
        else:
            msg.angular.z = -w

        self.pub.publish(msg)
        self.get_logger().info(f'Command -> {move} (v: {msg.linear.x:.2f}, w: {msg.angular.z:.2f})')
    
def main(args=None):
    try:
        rclpy.init(args=args)
        node = LunaCommanderNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(e)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()