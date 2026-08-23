import rclpy
from rclpy.node import Node
from std_msgs.msg import String 

class SubscriberNode(Node):
    def __init__(self):
        super().__init__('minimal_subscriber')
        # Create a subscriber that listens to messages of type String on the topic 'topic'
        self.sub = self.create_subscription(
            String, 
            'topic', 
            self.listener_callback, 
            10
        )

    # when a message is received, this callback function is called and
    # logs the message data to the console
    def listener_callback(self, msg):
        self.get_logger().info(f'I heard: "%s"' % msg.data)

def main(args=None):
    rclpy.init(args=args)
    node = SubscriberNode()
    rclpy.spin(node)

if __name__ == '__main__':
    main()