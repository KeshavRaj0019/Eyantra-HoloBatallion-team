#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

# Future imports (commented for now)
# from hb_interfaces.msg import Poses2D
# from hb_interfaces.srv import RequestMotionPermission


class HolonomicWatcher(Node):
    def __init__(self):
        super().__init__('holonomic_watcher')

        self.get_logger().info('Holonomic Watcher node started')

        # -----------------------------
        # Internal state (future)
        # -----------------------------
        self.bot_positions = {}   # bot_name -> (x, y)
        self.active_paths = {}   # bot_name -> list of waypoints

        # -----------------------------
        # Subscriptions (future)
        # -----------------------------
        # self.bot_pose_sub = self.create_subscription(
        #     Poses2D,
        #     '/bot_pose',
        #     self.bot_pose_cb,
        #     10
        # )

        # -----------------------------
        # Services (future)
        # -----------------------------
        # self.permission_srv = self.create_service(
        #     RequestMotionPermission,
        #     '/request_motion_permission',
        #     self.permission_cb
        # )

        # -----------------------------
        # Timers (monitoring loop)
        # -----------------------------
        # self.timer = self.create_timer(0.5, self.watchdog_tick)

    # -----------------------------
    # Callback placeholders
    # -----------------------------
    def bot_pose_cb(self, msg):
        pass

    def permission_cb(self, request, response):
        # response.granted = True
        return response

    def watchdog_tick(self):
        pass


def main(args=None):
    rclpy.init(args=args)
    node = HolonomicWatcher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
