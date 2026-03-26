#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from hb_interfaces.msg import BotCmd, BotCmdArray, Poses2D
import numpy as np
import math
from linkattacher_msgs.srv import AttachLink
from linkattacher_msgs.srv import DetachLink

class PID:
    def __init__(self, kp, ki, kd, max_out=1.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_out = max_out
        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, error, dt):
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0
        output = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)
    
        # Only integrate if output not saturated
        if abs(output) < self.max_out:
            self.integral += error * dt
    
        self.prev_error = error
        output = max(-self.max_out, min(self.max_out, output))
        return output

     
    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0

class HolonomicController(Node):
    def __init__(self):
        super().__init__('holonomic_controller')
        self.robot_id = 0
        self.current_bot_pose = None
        self.goal_index = 0
        self.last_time = self.get_clock().now()
        self.position_threshold = 20.0  # in mm
        self.bot_crate_dist_threshold = 15.0  # in mm
        self.angle_threshold = 5.0  # in degrees
        self.max_vel = 15.0  # Maximum wheel velocity (rad/s)
        self.crate_x = 0
        self.crate_y = 0
        self.crate_w = 0
        self.base_angle = 0.0
        self.elbow_angle = 0.0
        self.crate_id = -1
        self.clearance_distance = 154.0 # in mm
        self.direction_to_proceed = 0.0
        self.orientation_lock = True
        self.position_lock = True
        self.temp_time_bool = False
        self.rand_index = 0
        self.attempt = False
        self.goals = []
        self.bot_mode = -1 #-1: Waiting for crate, 0: Moving to crate, 1:Moving to drop location, 2: Returning to dock
        self.trying_to_attach = False
        self.trying_to_detach = False
        self.temp_final_pos = False

         # PID parameters
        self.pid_params = {
            'x': {'kp': 0.035, 'ki': 0.0006, 'kd': 0.004, 'max_out': self.max_vel},
            'y': {'kp': 0.035, 'ki': 0.0006, 'kd': 0.004, 'max_out': self.max_vel},
            'w': {'kp': 0.02, 'ki': 0.0005, 'kd': 0.001, 'max_out': self.max_vel}
        }

        self.pid_x = PID(**self.pid_params['x'])
        self.pid_y = PID(**self.pid_params['y'])
        self.pid_theta = PID(**self.pid_params['w'])

        self.bot_pose_sub_ = self.create_subscription(Poses2D, '/bot_pose', self.bot_pose_cb, 10)
        self.bot_pose_sub_  # prevent unused variable warning
        self.crate_pose_sub_ = self.create_subscription(Poses2D, '/crate_pose', self.crate_pose_cb, 10)
        self.publisher = self.create_publisher(BotCmdArray, '/bot_cmd', 10)
        self.attach_client = self.create_client(AttachLink, '/attach_link')
        self.detach_client = self.create_client(DetachLink, '/detach_link')
        
        self.timer = self.create_timer(0.03, self.control_cb)  # ~30ms = 33 Hz
        self.current_bot_pose = None  # Current pose of the robot
        self.attached = False
        self.service_in_progress = False  # NEW: Track if service call is in progress
        self.waiting_for_attach = False  # NEW: Track if waiting for attach to complete
        self.waiting_for_detach = False  # NEW: Track if waiting for detach to complete

    def bot_pose_cb(self, msg: Poses2D):
        for pose in msg.poses:
            if pose.id == self.robot_id:
                self.current_bot_pose = pose
                break

    def crate_pose_cb(self, msg: Poses2D):
            if msg.poses == []:
                return
            else:
                self.crate_x = msg.poses[0].x
                self.crate_y = msg.poses[0].y
                self.crate_w = msg.poses[0].w
                self.crate_id = msg.poses[0].id
                # self.get_logger().info(f'Crate detected: ID {self.crate_id} at ({self.crate_x}, {self.crate_y}) with orientation {self.crate_w} degrees.')
    
    # def attach_link_service(self, attach_info):
    #     """Synchronously call attach service with proper waiting"""
    #     # Wait for service to be available
    #     if not self.attach_client.wait_for_service(timeout_sec=5.0):
    #         self.get_logger().error('AttachLink service not available after waiting')
    #         return False
        
    #     request = AttachLink.Request()
    #     request.data = "{\"model1_name\": \"hb_crystal\", \"link1_name\": \"arm_link_2\", \"model2_name\": \"crate_blue_"+str(attach_info)+"\", \"link2_name\": \"box_link_"+str(attach_info)+"\"}"
        
    #     try:
    #         # Call service synchronously
    #         future = self.attach_client.call_async(request)
    #         rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            
    #         if future.result() is not None:
    #             response = future.result()
    #             self.get_logger().info(f'AttachLink response: {response.success}')
    #             return response.success
    #         else:
    #             self.get_logger().error('AttachLink service call failed - no response')
    #             return False
                
    #     except Exception as e:
    #         self.get_logger().error(f'AttachLink service call failed: {e}')
    #         return False
    
    def attach_link_service(self, attach_info):
        while not self.attach_client.wait_for_service(1.0):
            self.get_logger().warn("Waiting for attach service...")
        request = AttachLink.Request()
        request.data = "{\"model1_name\": \"hb_crystal\", \"link1_name\": \"arm_link_2\", \"model2_name\": \"crate_"+["red", "green", "blue"][attach_info%3]
        +"_" +str(attach_info)+"\", \"link2_name\": \"box_link_"+str(attach_info)+"\"}"
        future = self.attach_client.call_async(request)
        future.add_done_callback(self.attach_client_callback)

    def attach_client_callback(self, future):
        response = future.result()
        if response.success == True:
            self.attached = response.success
            self.get_logger().info("Bot has attached the crate successfully.")
        else:
            self.get_logger().info("Bot failed to attach the crate.")
        

    def detach_link_service(self, detach_info):
        while not self.detach_client.wait_for_service(1.0):
            self.get_logger().warn("Waiting for detaching service...")
        request = DetachLink.Request()
        request.data = "{\"model1_name\": \"hb_crystal\", \"link1_name\": \"arm_link_2\", \"model2_name\": \"crate_"+["red", "green", "blue"][detach_info%3]
        +"_" +str(detach_info)+"\", \"link2_name\": \"box_link_"+str(detach_info)+"\"}"
        future = self.detach_client.call_async(request)
        future.add_done_callback(self.detach_client_callback)
    
    def detach_client_callback(self, future):
        response = future.result()
        if response.success == True:
            self.attached = response.success
            self.get_logger().info("Bot has detached the crate successfully.")
        else:
            self.get_logger().info("Bot failed to detach the crate.")

    def control_cb(self):
        if self.current_bot_pose is None:
            self.get_logger().info("Waiting for bot pose...")
            return

        now = self.get_clock().now()
        self.dt = (now - self.last_time).nanoseconds / 1e9
        if self.dt <= 0:
            return
        self.last_time = now

        # Current robot pose
        self.x_curr = self.current_bot_pose.x
        self.y_curr = self.current_bot_pose.y
        self.x_curr = self.current_bot_pose.x + 25*(math.sin(math.radians(self.current_bot_pose.w) + math.cos(math.radians(self.current_bot_pose.w))))
        self.y_curr = self.current_bot_pose.y + 25*(math.cos(math.radians(self.current_bot_pose.w) - math.sin(math.radians(self.current_bot_pose.w))))
        self.theta_curr = math.radians(self.current_bot_pose.w)  # Convert to radians
        # self.get_logger().info(f'Current Bot Pose: ({self.x_curr}, {self.y_curr}) with orientation {self.current_bot_pose.w} degrees.')
        
        # Current target goal
        if (self.bot_mode == -1 and self.goals == []) or (self.bot_mode == 0 and 
        (-self.direction_to_proceed*180.0/math.pi + 90.0 - self.current_bot_pose.w) >= self.angle_threshold) and self.orientation_lock and self.position_lock:
            self.bot_mode = 0
            self.direction_to_proceed = math.atan2(self.crate_y - 205.0, -self.crate_x + 1218.0)  # Direction from dock to crate
            self.goals = [1218.0, 205.0, -self.direction_to_proceed*180.0/math.pi + 270.0]  # Adjust orientation to face crate
            self.base_angle = 0.0
            self.elbow_angle = 0.0
            self.goal_to_wheel_velocities_publish(self.dt)
            self.get_logger().info("Adjusting Orientation.")
            self.get_logger().info(f"Error: {-self.direction_to_proceed*180.0/math.pi + 90.0 - self.current_bot_pose.w} degrees.")
            
        if (self.bot_mode == 0 and math.hypot(self.goals[0] - self.x_curr, self.goals[1] - self.y_curr) > 15.0 
            and abs(self.current_bot_pose.w - (-self.direction_to_proceed*180.0/math.pi + 90.0)) <= self.angle_threshold) and self.position_lock:
            self.orientation_lock = False
            self.goals = [self.crate_x + self.clearance_distance*math.cos(self.direction_to_proceed), 
                          self.crate_y - self.clearance_distance*math.sin(self.direction_to_proceed), 
                          -self.direction_to_proceed*180.0/math.pi + 270.0]
            self.base_angle = 0.0
            self.elbow_angle = 0.0
            self.goal_to_wheel_velocities_publish(self.dt)
            self.get_logger().info("Reaching Crate.")
            self.get_logger().info(f"Error is: {math.hypot(self.goals[0] - self.x_curr, self.goals[1] - self.y_curr)} mm.")
            
        if (self.bot_mode == 0 and math.hypot(self.goals[0] - self.x_curr, self.goals[1] - self.y_curr) <= self.bot_crate_dist_threshold 
            and abs(self.current_bot_pose.w - (-self.direction_to_proceed*180.0/math.pi + 90.0)) <= self.angle_threshold/4) or self.trying_to_attach:
            # FIXED: Stop and attach crate                
            self.trying_to_attach = True
            self.position_lock = False
            if self.temp_time_bool == False:
                self.base_angle = 90.0
                self.elbow_angle = 90.0
                self.publish_wheel_velocities([0.0, 0.0, 0.0, 90.0, 90.0])
                self.get_logger().info("Locked at Crate. Attempting to attach...")
                self.temp_time = self.get_clock().now()
                self.temp_time_bool = True
                self.attempt = False
                self.get_logger().info("time set")
            elif ((self.get_clock().now() - self.temp_time).nanoseconds/1e9 > 20.0 and self.attempt == False):
                self.attach_link_service(self.crate_id)
                self.attempt = True
                self.get_logger().info("attach attempted")
            elif (self.attempt == True and (self.get_clock().now() - self.temp_time).nanoseconds/1e9 > 40.0):
                self.goals = [1410.0, 1075.0 , -self.direction_to_proceed*180.0/math.pi + 270.0]
                self.base_angle = 45.0
                self.elbow_angle = 45.0
                self.goal_to_wheel_velocities_publish(self.dt)
                self.bot_mode = 1
                self.position_lock = False
                self.temp_time_bool = False
                self.attempt = False
                self.trying_to_attach = False
                return
            
        if (self.bot_mode == 1 and math.hypot(self.goals[0] - self.x_curr, self.goals[1] - self.y_curr) > 70.0) and not self.position_lock:
            self.goals = [1410.0, 1075.0, -self.direction_to_proceed*180.0/math.pi + 270.0]
            self.base_angle = 45.0
            self.elbow_angle = 45.0
            self.goal_to_wheel_velocities_publish(self.dt)
            self.get_logger().info(f"Error: {math.hypot(self.goals[0] - self.x_curr, self.goals[1] - self.y_curr)}")
            
        if (self.bot_mode == 1 and math.hypot(self.goals[0] - self.x_curr, self.goals[1] - self.y_curr) <= 70.0) or self.trying_to_detach:
            # FIXED: Stop and detach crate
            self.position_lock = True
            self.trying_to_detach = True
            if self.temp_time_bool == False:
                self.base_angle = 90.0
                self.elbow_angle = 90.0
                self.publish_wheel_velocities([0.0, 0.0, 0.0, 90.0, 90.0])
                self.get_logger().info("Locked at Drop Location. Attempting to detach...")
                self.temp_time = self.get_clock().now()
                self.temp_time_bool = True
                self.attempt = False
                self.get_logger().info("time set")
            elif ((self.get_clock().now() - self.temp_time).nanoseconds/1e9) > 20.0 and self.attempt == False:
                success = self.detach_link_service(self.crate_id)
                self.attempt = True
                self.get_logger().info("detach attempted")
            elif (self.attempt == True and (self.get_clock().now() - self.temp_time).nanoseconds/1e9 > 40.0):
                self.goals = [1218.0, 205.0 , -self.direction_to_proceed*180.0/math.pi + 270.0]
                self.base_angle = 0.0
                self.elbow_angle = 0.0
                self.goal_to_wheel_velocities_publish(self.dt)
                self.bot_mode = 2
                self.temp_time_bool = False
                self.attempt = False
                self.trying_to_detach = False
                return
         
        if (self.bot_mode == 2 and math.hypot(self.goals[0] - self.x_curr, self.goals[1] - self.y_curr) > 20.0) and not self.temp_final_pos:
            self.goals = [1218.0, 205.0, -self.direction_to_proceed*180.0/math.pi + 270.0]
            self.base_angle = 10.0
            self.elbow_angle = 10.0
            self.goal_to_wheel_velocities_publish(self.dt)
            self.get_logger().info(f"Error is: {math.hypot(self.goals[0] - self.x_curr, self.goals[1] - self.y_curr)}")
        
        if (self.bot_mode == 2 and math.hypot(self.goals[0] - self.x_curr, self.goals[1] - self.y_curr) <= self.position_threshold) or self.temp_final_pos:
            self.temp_final_pos = True
            self.goals = [1218.0, 205.0, 180.0]
            self.base_angle = 10.0
            self.elbow_angle = 10.0
            self.goal_to_wheel_velocities_publish(self.dt)
            self.get_logger().info(f"Error is: {abs(self.current_bot_pose.w)}")
        
        if (self.bot_mode == 2 and math.hypot(self.goals[0] - self.x_curr, self.goals[1] - self.y_curr) <= self.position_threshold
            and abs(self.current_bot_pose.w) <= self.angle_threshold):
            self.get_logger().info("Returned to Dock. Stopping the robot.")
            self.publish_wheel_velocities([0.0, 0.0, 0.0, 0.0, 0.0])  # Stop the robot
            self.bot_mode = -1
            self.position_lock = True
            self.orientation_lock = True
            self.temp_final_pos = False
            self.goals = [1218.0, 205.0, 180.0]
            return
        
    def goal_to_wheel_velocities_publish(self, dt):
        x_goal, y_goal, theta_goal_deg = self.goals[0], self.goals[1], self.goals[2]
        theta_goal = math.radians(theta_goal_deg)  # Convert to radians

        # Errors
        error_x = x_goal - self.x_curr
        error_y = y_goal - self.y_curr
        error_theta = theta_goal - self.theta_curr
        # Normalize angle error to [-π, π]
        error_theta = (error_theta + math.pi) % (2 * math.pi) - math.pi

        # PID outputs
        vx = -1*self.pid_x.compute(error_x, dt)  # Velocity in x (mm/s)
        vy = -1*self.pid_y.compute(error_y, dt)  # Velocity in y (mm/s)
        omega = self.pid_theta.compute(error_theta, dt)  # Angular velocity (rad/s)
        gvx = vx*math.cos(self.current_bot_pose.w*math.pi/180 - 90) - vy*math.sin(self.current_bot_pose.w*math.pi/180 - 90)
        gvy = vx*math.sin(self.current_bot_pose.w*math.pi/180 - 90) + vy*math.cos(self.current_bot_pose.w*math.pi/180 - 90)

        # Convert to wheel velocities (custom equations)
        wheel_vel = [
            5*(gvx - (math.sqrt(3) * gvy) + (self.max_vel * omega)) / 3,  # Left wheel
            5*(gvx + (math.sqrt(3) * gvy) + (self.max_vel * omega)) / 3,  # Right wheel
            5*(-2 * gvx + (self.max_vel * omega)) / 3                      # Rear wheel
        ]

        # Publish wheel velocities
        self.publish_wheel_velocities(wheel_vel + [self.base_angle, self.elbow_angle])  # Append zeros for base and elbow
        self.get_logger().info(str(wheel_vel))

        # Goal check
        pos_reached = (math.hypot(error_x, error_y) < self.position_threshold)
        angle_reached = (abs(math.degrees(error_theta)) < self.angle_threshold)
        if pos_reached and angle_reached:
            self.goal_index += 1
            self.get_logger().info(f'Goal {self.goal_index} reached. Moving to next goal.')
            # Reset PIDs for next goal
            self.pid_x.reset()
            self.pid_y.reset()
            self.pid_theta.reset()      
            if self.goal_index < len(self.goals):
                self.get_logger().info(f'Moving to goal {self.goal_index + 1}')
            else:
                self.get_logger().info('All goals reached. Stopping the robot.')
                self.publish_wheel_velocities([0.0, 0.0, 0.0, 90.0, 90.0])  # Stop the robot
                return

    # ---------------- Publisher ----------------
    def publish_wheel_velocities(self, wheel_vel: list):
        msg = BotCmdArray()
        cmd = BotCmd()
        cmd.id = self.robot_id
        cmd.m1 = wheel_vel[0]
        cmd.m2 = wheel_vel[1]
        cmd.m3 = wheel_vel[2]
        cmd.base = wheel_vel[3]
        cmd.elbow = wheel_vel[4]
        msg.cmds.append(cmd)
        self.publisher.publish(msg)


# ---------------------- Main Function -------------------------------------
def main(args=None):
    rclpy.init(args=args)
    controller = HolonomicController()
    rclpy.spin(controller)
    controller.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()