#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from hb_interfaces.srv import AssignCrate
from hb_interfaces.msg import Poses2D


class HolonomicAllocator(Node):
    def __init__(self):
        super().__init__('holonomic_allocator')

        self.get_logger().info('Holonomic Allocator node started')

        # -----------------------------
        # Placeholders for future state
        # -----------------------------
        self.bot_states = {}      # bot_name -> state
        self.crate_states = {}    # crate_id -> assigned/free

        # -----------------------------
        # Subscriptions 
        # -----------------------------
        self.bot_pose_sub = self.create_subscription(Poses2D,'/bot_pose',self.bot_pose_cb,10)
        self.crate_pose_sub = self.create_subscription(Poses2D,'/crate_pose',self.crate_pose_cb,10)

        # -----------------------------
        # Services 
        # -----------------------------
        self.assign_crate_srv = self.create_service(AssignCrate,'/assign_crate',self.assign_crate_cb)

        # -----------------------------
        # Timers (optional, future)
        # -----------------------------
        # self.timer = self.create_timer(1.0, self.allocator_tick)

    # -----------------------------
    # Callback placeholders
    # -----------------------------
    def bot_pose_cb(self, msg):
        pass

    def crate_pose_cb(self, msg):
        pass

    def assign_crate_cb(self, request, response):
        bot_name = request.bot_name
        bot_id = request.bot_id
        # assign nearest free crate
        # assign fixed drop zone per crate
        # mark crate as assigned
        if bot_id == 0:
            response.crate_id = 14
            response.drop_x = 1506.0
            response.drop_y = 1750.0
        elif bot_id == 2:
            response.crate_id = 30
            response.drop_x = 1315.0
            response.drop_y = 1085.0
        else:
            response.crate_id = 12
            response.drop_x = 1115.0
            response.drop_y = 1115.0
        response.assigned = True
        return response

    def allocator_tick(self):
        pass


def main(args=None):
    rclpy.init(args=args)
    node = HolonomicAllocator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
