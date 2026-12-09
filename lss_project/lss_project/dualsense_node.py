import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist

from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy



class DualsenseNode(Node):
    def __init__(self):
        super().__init__('dualsense_node')
        self.get_logger().info('[DualsenseNode]: Started')
        
        qos_profile = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )

        self.subscriber = self.create_subscription(Joy, '/joy', self.joy_callback, qos_profirosle)
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel_lss', 1)

    def joy_callback(self, msg): # We assume the use of a sony dualsense
        acceleration = msg.axes[5]  # R2
        reverse = msg.axes[2]  # L2
        steering = msg.axes[0]  # R3

        # zero throttle -> -1 | max -> +1
        r2 = (acceleration + 1.0) / 2.0 # output 0 to 1
        l2 = (reverse + 1.0) / 2.0

        # max speed - 1 is the real limit but, for now better fly low
        MAX_LINEAR_VELOCITY = 0.7
        MAX_ANGULAR_VELOCITY = 0.8

        if r2 > 0.05 and l2 > 0.05:
            linear_velocity = 0.0
        elif r2 > 0.05:
            linear_velocity = -r2 * MAX_LINEAR_VELOCITY

        elif l2 > 0.05:
            linear_velocity = l2 * MAX_LINEAR_VELOCITY
        else:
            linear_velocity = 0.0

        angular_velocity = steering * MAX_ANGULAR_VELOCITY
        self.twist_publish(linear_velocity, angular_velocity)


    def twist_publish(self, linear_velocity, angular_velocity):
        act = Twist()
        #linear part
        act.linear.x = linear_velocity
        act.linear.y = 0.0
        act.linear.z = 0.0
        #angular part
        act.angular.x = 0.0
        act.angular.y = 0.0
        act.angular.z = angular_velocity
        self.publisher_.publish(act)

def main(args=None):
    rclpy.init(args=args)
    pad_node = DualsenseNode()
    rclpy.spin(pad_node)
    pad_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
