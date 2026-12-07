"""Publish one exact textbook pose. Use only with the visualization launch, gui:=false."""
import argparse
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from verify_fk import joint_values, examples


class PosePublisher(Node):
    def __init__(self, model, pose):
        super().__init__('textbook_pose_publisher')
        self.values = joint_values(model, pose)
        self.publisher = self.create_publisher(JointState, '/joint_states', 10)
        self.timer = self.create_timer(0.1, self.publish_pose)

    def publish_pose(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.values)
        msg.position = list(self.values.values())
        self.publisher.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('model', choices=list(examples()))
    parser.add_argument('pose', choices=['fk', 'ik_a', 'ik_b', 'ik_c', 'ik_d'])
    args = parser.parse_args()
    if args.pose not in examples()[args.model]:
        parser.error(f"{args.model} supports: {list(examples()[args.model])}")
    rclpy.init(args=[])
    node = PosePublisher(args.model, args.pose)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
