#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from geometry_msgs.msg import Twist
from eyantrasim_msgs.msg import Pose
import math

class BattalionController(Node):
    def __init__(self):
        super().__init__('battalion_controller')

        # Defining Communication Channels
        self.coordinate_client_ = self.create_client(Trigger, '/eyantrasim/get_coordinates')
        self.coordinate_request_ = Trigger.Request()

        self.glaciovel_publisher_ = self.create_publisher(Twist, '/eyantrasim/glacio/cmd_vel', 10)
        self.crystalvel_publisher_ = self.create_publisher(Twist, '/eyantrasim/crystal/cmd_vel', 10)
        self.frostbitevel_publisher_ = self.create_publisher(Twist, '/eyantrasim/frostbite/cmd_vel', 10)

        
        self.glaciopose_subscriber_ = self.create_subscription(Pose, '/eyantrasim/glacio/pose', self.pose_glacio_callback, 10)
        self.crystalpose_subscriber_ = self.create_subscription(Pose, '/eyantrasim/crystal/pose', self.pose_crystal_callback, 10)
        self.frostbitepose_subscriber_ = self.create_subscription(Pose, '/eyantrasim/frostbite/pose', self.pose_frostbite_callback, 10)

        
        self.targets_glacio = []
        self.targets_crystal = []
        self.targets_frostbite = []

        self.current_pose_glacio = None
        self.current_pose_crystal = None
        self.current_pose_frostbite = None

        self.glacio_error = [0, 0]
        self.crystal_error = [0, 0]
        self.frostbite_error = [0, 0]

        self.P_linear = 0.01
        self.D_linear = 0.002
        self.P_angular = 0.01
        self.D_angular = 0.004

        self.glacio_goal_idx = 0
        self.crystal_goal_idx = 0
        self.frostbite_goal_idx = 0
        self.dist_threshold = 0.05     
        self.angle_threshold = 0.2     

        self.timer = self.create_timer(0.1, self.control_loop)

    def get_targets(self):
        future = self.coordinate_client_.call_async(self.coordinate_request_)
        future.add_done_callback(self.target_received_callback)
        
    def target_received_callback(self, future):
        coordinate_response = future.result()
        total_goal_coordinates = coordinate_response.message
        all_coords = eval(total_goal_coordinates)
        self.targets_glacio = all_coords[0:51]
        self.targets_crystal = all_coords[50:101]
        self.targets_frostbite = all_coords[100:] + all_coords[0:1]


    def pose_glacio_callback(self, msg): self.current_pose_glacio = msg
    def pose_crystal_callback(self, msg): self.current_pose_crystal = msg
    def pose_frostbite_callback(self, msg): self.current_pose_frostbite = msg

    def compute_velocity(self, current_pose, target_pose, prev_error):
        vel = Twist()

        error_x = target_pose[0] - current_pose.x
        error_y = target_pose[1] - current_pose.y
        target_theta = math.atan2(error_y, error_x)
        error_theta = math.atan2(math.sin(target_theta - current_pose.theta), math.cos(target_theta - current_pose.theta))

        diff_error_theta = error_theta - prev_error[1]
        error_d = math.sqrt(error_x**2 + error_y**2)
        diff_error_d = error_d - prev_error[0]

        if abs(error_theta) < 0.3:
            vel.linear.x = self.P_linear * error_d + self.D_linear * diff_error_d
        else:
            vel.linear.x = 0.0
        vel.angular.z = self.P_angular * 250 * error_theta + self.D_angular * diff_error_theta

        return vel, [error_d, error_theta]

    def goal_reached(self, error_d, error_theta):
        return (abs(error_d) < self.dist_threshold) and (abs(error_theta) < self.angle_threshold)

    def control_loop(self):
        if self.current_pose_glacio and self.targets_glacio:
            target = self.targets_glacio[self.glacio_goal_idx]
            glacio_vel, self.glacio_error = self.compute_velocity(self.current_pose_glacio, target, self.glacio_error)
            self.glaciovel_publisher_.publish(glacio_vel)
            if self.goal_reached(self.glacio_error[0], self.glacio_error[1]):
                if self.glacio_goal_idx < len(self.targets_glacio) - 1:
                    self.glacio_goal_idx += 1
                    self.get_logger().info(str(self.glacio_goal_idx) + "Glacio")
                else:
                    self.get_logger().info("Glacio goals completed.")
        if self.current_pose_crystal and self.targets_crystal:
            target = self.targets_crystal[self.crystal_goal_idx]
            crystal_vel, self.crystal_error = self.compute_velocity(self.current_pose_crystal, target, self.crystal_error)
            self.crystalvel_publisher_.publish(crystal_vel)
            if self.goal_reached(self.crystal_error[0], self.crystal_error[1]):
                if self.crystal_goal_idx < len(self.targets_crystal) - 1:
                    self.crystal_goal_idx += 1
                    self.get_logger().info(str(self.crystal_goal_idx) + "Crystal")
                else:
                    self.get_logger().info("Crystal goals completed.")
        if self.current_pose_frostbite and self.targets_frostbite:
            target = self.targets_frostbite[self.frostbite_goal_idx]
            frostbite_vel, self.frostbite_error = self.compute_velocity(self.current_pose_frostbite, target, self.frostbite_error)
            self.frostbitevel_publisher_.publish(frostbite_vel)
            if self.goal_reached(self.frostbite_error[0], self.frostbite_error[1]):
                if self.frostbite_goal_idx < len(self.targets_frostbite) - 1:
                    self.frostbite_goal_idx += 1
                    self.get_logger().info(str(self.frostbite_goal_idx) + "Frostbite")
                else:
                    self.get_logger().info("Frostbite goals completed.")

def main(args=None):
    rclpy.init(args=args)
    node = BattalionController()
    node.get_targets()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
