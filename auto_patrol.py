import math
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose


WAYPOINTS = [
    (4.2,  0.0,  0.0),
    (4.0,  4.0,  1.57),
    (-4.0, 4.0,  3.14),
    (-4.0, -4.0, -1.57),
    (0.0,  0.0,  0.0),
]


class AutoPatrol(Node):
    def __init__(self):
        super().__init__(
            'pixel_auto_patrol',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def go_to(self, x, y, yaw):
        self.get_logger().info('Dang cho Nav2 san sang...')
        self._client.wait_for_server()

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.get_logger().info(f'>>> Tu hanh toi diem (x={x:.1f}, y={y:.1f})...')
        send_future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error('Nav2 tu choi muc tieu!')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        self.get_logger().info(f'Da den diem (x={x:.1f}, y={y:.1f})!')
        return True


def main():
    rclpy.init()
    node = AutoPatrol()
    try:
        for idx, (x, y, yaw) in enumerate(WAYPOINTS, 1):
            node.get_logger().info(f'=== Diem {idx}/{len(WAYPOINTS)} ===')
            node.go_to(x, y, yaw)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
