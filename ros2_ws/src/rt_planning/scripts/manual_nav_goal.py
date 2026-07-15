#!/usr/bin/env python3
"""manual_nav_goal: Nav2'ye elle tek seferlik bir NavigateToPose hedefi gonderir, ilerlemeyi
yazdirir (NAV2_AUTONOMY_PLAN Verification adim 3 - "Nav2 alone: confirm /plan and /cmd_vel for
a synthetic goal" - icin somut, tekrar kullanilabilir bir arac).

Kasitli olarak rt_decision'i ATLAR - dogrudan Nav2'nin action sunucusuyla konusur. Bu yuzden
rt_decision AYNI ANDA calisirken kullanilmamalidir (ikisi de Nav2'ye hedef gondermeye calisirsa
catisir); Nav2 + rt_localization + drivetrain_node + safety_node ayaktayken, rt_decision
KAPALIYKEN, sim'de tek bir noktaya elle gitmeyi test etmek icin kullanilir.

Kullanim:
  ros2 run rt_planning manual_nav_goal.py --ros-args -p x:=5.0 -p y:=2.0
  ros2 run rt_planning manual_nav_goal.py --ros-args -p x:=3.0 -p y:=0.0 -p planner_id:=REEDS_SHEPP
"""
from __future__ import annotations

import sys

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


class ManualNavGoalNode(Node):
    def __init__(self):
        super().__init__('manual_nav_goal')

        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 0.0)
        self.declare_parameter('yaw', 0.0)  # radyan, hedef yonelim
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('planner_id', 'DUBIN')  # DUBIN | REEDS_SHEPP
        self.declare_parameter('server_wait_timeout_sec', 10.0)

        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._done = False
        self._exit_code = 1

    def run(self) -> int:
        import math

        x = self.get_parameter('x').value
        y = self.get_parameter('y').value
        yaw = self.get_parameter('yaw').value
        frame_id = self.get_parameter('frame_id').value
        planner_id = self.get_parameter('planner_id').value
        timeout = self.get_parameter('server_wait_timeout_sec').value

        self.get_logger().info(f"Nav2 action sunucusu bekleniyor (timeout={timeout}s)...")
        if not self._client.wait_for_server(timeout_sec=timeout):
            self.get_logger().error('Nav2 action sunucusuna (navigate_to_pose) ulasilamadi. Nav2 ayakta mi?')
            return 1

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.get_logger().info(
            f"Hedef gonderiliyor: x={x:.2f} y={y:.2f} yaw={yaw:.2f} frame={frame_id} planner_id={planner_id} "
            "(not: planner_id secimi Feature 4/5.5'in BT/nav2_params kaydi tamamlaninca uygulanir)"
        )

        send_future = self._client.send_goal_async(goal, feedback_callback=self._on_feedback)
        send_future.add_done_callback(self._on_goal_response)

        while rclpy.ok() and not self._done:
            rclpy.spin_once(self, timeout_sec=0.5)

        return self._exit_code

    def _on_feedback(self, feedback_msg) -> None:
        remaining = feedback_msg.feedback.distance_remaining
        self.get_logger().info(f"kalan mesafe: {remaining:.2f} m", throttle_duration_sec=1.0)

    def _on_goal_response(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Hedef Nav2 tarafindan reddedildi.')
            self._exit_code = 1
            self._done = True
            return
        self.get_logger().info('Hedef kabul edildi, gorev suruyor...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_result)

    def _on_result(self, future) -> None:
        result = future.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Hedefe ulasildi.')
            self._exit_code = 0
        else:
            self.get_logger().error(f'Gorev basarisiz, status={result.status}')
            self._exit_code = 1
        self._done = True


def main(args=None):
    rclpy.init(args=args)
    node = ManualNavGoalNode()
    try:
        exit_code = node.run()
    except KeyboardInterrupt:
        exit_code = 130
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
