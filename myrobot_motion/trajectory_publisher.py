import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math


class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('trajectory_publisher')

        self.joint_names = [
            'arm_0_joint', 'arm_1_joint', 'arm_2_joint',
            'gripper_1_joint', 'gripper_2_joint'
        ]

        # 5 個關節空間中的軌跡點 (順序對應 joint_names)
        self.waypoints = [
            [0.0, 0.0, 0.0, 0.0, 0.0],
            [1.0, 0.5, -0.5, 0.03, 0.03],
            [-1.0, -0.5, 1.0, 0.0, 0.0],
            [0.5, 1.0, 0.5, 0.05, 0.05],
            [0.0, 0.0, 0.0, 0.0, 0.0],
        ]

        self.segment_duration = 3.0  # 每個區段花費秒數
        self.t = 0.0
        self.current_segment = 0

        self.publisher_ = self.create_publisher(JointState, '/joint_states', 10)
        self.timer_period = 0.05  # 50 ms
        self.timer = self.create_timer(self.timer_period, self.timer_callback)

        self.get_logger().info('Trajectory publisher started.')

    def timer_callback(self):
        self.t += self.timer_period

        if self.t >= self.segment_duration:
            self.t = 0.0
            self.current_segment = (self.current_segment + 1) % len(self.waypoints)

        next_segment = (self.current_segment + 1) % len(self.waypoints)
        start = self.waypoints[self.current_segment]
        end = self.waypoints[next_segment]

        # 用 cosine 插值讓位置平滑 (位置連續，速度可不連續)
        ratio = self.t / self.segment_duration
        smooth_ratio = (1 - math.cos(ratio * math.pi)) / 2

        positions = [
            start[i] + (end[i] - start[i]) * smooth_ratio
            for i in range(len(self.joint_names))
        ]

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = positions

        self.publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()