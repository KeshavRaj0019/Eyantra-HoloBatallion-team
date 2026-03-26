#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from hb_interfaces.msg import BotCmd, BotCmdArray, Poses2D
import numpy as np
import math
import time
from linkattacher_msgs.srv import AttachLink
from linkattacher_msgs.srv import DetachLink
from functools import partial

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

class bot:
    def __init__(self, id):
        self.id = id
        self.base_angle = 45.0
        self.elbow_angle = 45.0
        self.position_lock = True
        self.orientation_lock = True
        self.temp_time_bool = False
        self.assigned = False
        self.attached = False
        self.orientation_error = 0.0
        self.home_location = {'x':0,'y':0,'w':0}
        self.current_pose = {'x': 0,'y':0,'w':0}
        if id == 0:
            name = "crystal" 
        elif id == 2:
            name = "frostbite"
        elif id == 4:
            name = "glacio"
        self.name = name
        if name == "glacio":
            self.home_location['x'] = 864.0
            self.home_location['y'] = 204.0
            self.home_location['w'] = 0.0
        elif name == "crystal":
            self.home_location['x'] = 1218.0
            self.home_location['y'] = 205.0
            self.home_location['w'] = 0.0
        elif name == "frostbite":
            self.home_location['x'] = 1568.0
            self.home_location['y'] = 202.0
            self.home_location['w'] = 0.0
        self.current_pose = {'x': self.home_location['x'], 'y': self.home_location['y'], 'w': self.home_location['w']}
        self.bot_mode = -1 #-1: Waiting for crate, 0: Moving to crate, 1:Moving to drop location, 2: Returning to dock
        self.trying_to_attach = False
        self.trying_to_detach = False
        self.pos_reached = False
        self.angle_reached = False
        self.assigned_crate = None
        self.direction_to_proceed = 0.0
        self.goals = []
        self.max_vel = 15.0  # Maximum wheel velocity (rad/s)

         # PID parameters
        self.pid_params = {
            'x': {'kp': 0.035, 'ki': 0.0006, 'kd': 0.004, 'max_out': self.max_vel},
            'y': {'kp': 0.035, 'ki': 0.0006, 'kd': 0.004, 'max_out': self.max_vel},
            'w': {'kp': 0.02, 'ki': 0.0005, 'kd': 0.001, 'max_out': self.max_vel}
        }

        self.pid_x = PID(**self.pid_params['x'])
        self.pid_y = PID(**self.pid_params['y'])
        self.pid_theta = PID(**self.pid_params['w'])

class crate:
    color_count = {'red': 0, 'green': 0, 'blue': 0}

    def __init__(self, id, x=0.0, y=0.0, w=0.0):
        self.id = id
        self.x = x
        self.y = y
        self.w = w
        self.assigned_bot = None
        self.attached = False
        colors = ['red', 'green', 'blue']
        self.color = colors[id%3]
        self.destination = {'x':0.0, 'y':0.0}
        D1 = {'x_min': 1020, 'x_max': 1410, 'y_min': 1075, 'y_max': 1355}
        D2 = {'x_min': 675, 'x_max': 965, 'y_min': 1920, 'y_max': 2115}
        D3 = {'x_min': 1470, 'x_max': 1762, 'y_min': 1920, 'y_max': 2115}
        if self.color == 'red':
            self.color_count['red'] += 1
            self.destination['x'] = (D1['x_max']-D1['x_min'])*self.color_count['red']/4 + D1['x_min']
            self.destination['y'] = (D1['y_max']+D1['y_min'])/2
        elif self.color == 'green':
            self.color_count['green'] += 1
            self.destination['x'] = (D2['x_max']-D2['x_min'])*self.color_count['green']/4 + D2['x_min']
            self.destination['y'] = (D2['y_max']+D2['y_min'])/2
        elif self.color == 'blue':
            self.color_count['blue'] += 1
            self.destination['x'] = (D3['x_max']-D3['x_min'])*self.color_count['blue']/4 + D3['x_min']
            self.destination['y'] = (D3['y_max']+D3['y_min'])/2

class MultiHolonomicController(Node):
    def __init__(self):
        super().__init__('mutliholonomic_controller')
        self.last_time = self.get_clock().now()
        self.position_threshold = 20.0  # in mm
        self.angle_threshold = 5.0  # in degrees
        self.crates = {}
        self.clearance_distance = 154.0 # in mm
        self.direction_to_proceed = 0.0
        self.temp_final_pos = False
        self.crystal = bot(0)
        self.frostbite = bot(2)
        self.glacio = bot(4)
        self.bots = [self.crystal, self.frostbite, self.glacio]

        self.bot_pose_sub_ = self.create_subscription(Poses2D, '/bot_pose', self.bot_pose_cb, 10)
        self.bot_pose_sub_  # prevent unused variable warning
        self.crate_pose_sub_ = self.create_subscription(Poses2D, '/crate_pose', self.crate_pose_cb, 10)
        self.publisher = self.create_publisher(BotCmdArray, '/bot_cmd', 10)
        self.attach_client = self.create_client(AttachLink, '/attach_link')
        self.detach_client = self.create_client(DetachLink, '/detach_link')
        
        for i in [0,2,4]:
            self.publish_wheel_velocities(i, [0.0, 0.0, 0.0, 45.0, 45.0])  # Stop the robot
        time.sleep(1.0)  # Allow some time for the robots to stop
        self.timer = self.create_timer(0.03, self.control_cb)  # ~30ms = 33 Hz
        self.current_bot_pose = [None, None, None]  # Current pose of the robot
        self.attached = False
        self.initial_angle_set = False

    def bot_pose_cb(self, msg: Poses2D):
        for pose in msg.poses:
            curr_bot = self.bots[pose.id//2]
            curr_bot.current_pose['x'] = pose.x
            curr_bot.current_pose['y'] = pose.y
            curr_bot.current_pose['w'] = pose.w
            # if pose.id == 0: 
            #     self.crystal.current_bot_pose = pose
            # if pose.id == 2: 
            #     self.current_bot_pose = pose
            # if pose.id == 4:
            #     self.current_bot_pose = pose
            if self.initial_angle_set == False:
                for i in self.bots:
                    self.publish_wheel_velocities(i.id, [0.0, 0.0, 0.0, 45.0, 45.0])  # Stop the robot
                    self.initial_angle_set = True

    def crate_pose_cb(self, msg: Poses2D):
        for pose in msg.poses:
            if pose == []:
                return
            elif pose.id in [0,1,2,3,4,5,7,9]:
                continue
            elif len(self.crates)<4:
                new_crate = crate(pose.id, pose.x, pose.y, pose.w)
                self.crates[pose.id] = new_crate
                self.get_logger().info(f"New crate detected: ID {pose.id}, Color {new_crate.color}, Location ({new_crate.x}, {new_crate.y})")
            else:
                try:
                    curr_crate = self.crates[pose.id]
                    curr_crate.x = pose.x
                    curr_crate.y = pose.y
                    curr_crate.w = pose.w
                except:
                    continue

    def attach_link_service(self, crate_id, bot_id):
        while not self.attach_client.wait_for_service(1.0):
            self.get_logger().warn("Waiting for attach service...")
        request = AttachLink.Request()
        request.data = "{\"model1_name\": \"hb_"+str(self.bots[bot_id//2].name)+"\", \"link1_name\": \"arm_link_2\", \"model2_name\": \"crate_"+["red", "green", "blue"][crate_id%3]+"_" +str(crate_id)+"\", \"link2_name\": \"box_link_"+str(crate_id)+"\"}"
        # future = self.attach_client.call_async(request)
        # future.add_done_callback(self.attach_client_callback)
        future = self.attach_client.call_async(request)
        future.add_done_callback(
            partial(self.attach_client_callback, bot_id=bot_id, crate_id=crate_id)
        )

    def attach_client_callback(self, future, bot_id, crate_id):
        response = future.result()
        if response.success == True:
            self.bots[bot_id//2].attached = response.success
            self.crates[crate_id].attached = response.success
            self.get_logger().info("Bot has attached the crate successfully.")
        else:
            self.get_logger().info("Bot failed to attach the crate.")
        
    def detach_link_service(self, crate_id, bot_id):
        while not self.detach_client.wait_for_service(1.0):
            self.get_logger().warn("Waiting for detaching service...")
        request = DetachLink.Request()
        request.data = "{\"model1_name\": \"hb_"+str(self.bots[bot_id//2].name)+"\", \"link1_name\": \"arm_link_2\", \"model2_name\": \"crate_"+["red", "green", "blue"][crate_id%3]+"_" +str(crate_id)+"\", \"link2_name\": \"box_link_"+str(crate_id)+"\"}"
        # future = self.detach_client.call_async(request)
        # future.add_done_callback(self.detach_client_callback)
        future = self.detach_client.call_async(request)
        future.add_done_callback(
            partial(self.detach_client_callback, bot_id=bot_id, crate_id=crate_id)
        )

    def detach_client_callback(self, future, bot_id, crate_id):
        response = future.result()
        if response.success == True:
            self.bots[bot_id//2].attached = False
            self.crates[crate_id].attached = False
            self.get_logger().info("Bot has detached the crate successfully.")
        else:
            self.get_logger().info("Bot failed to detach the crate.")

    def control_cb(self):
        if None in self.bots[0].current_pose.values():
            self.get_logger().info("Waiting for bot poses...")
            return

        now = self.get_clock().now()
        self.dt = (now - self.last_time).nanoseconds / 1e9
        if self.dt <= 0:
            return
        self.last_time = now

        # Current robot pose
        # for i in self.bots:
        #     i.current_pose['x'] = i.current_pose['x'] + 25*(math.sin(math.radians(i.current_pose['w']) + math.cos(math.radians(i.current_pose['w']))))
        #     i.current_pose['y'] = i.current_pose['y'] + 25*(math.cos(math.radians(i.current_pose['w']) - math.sin(math.radians(i.current_pose['w']))))

        self.assign_jobs()

        # Pose update already done above...

        # -------------------------
        # PHASE 1 — PER-BOT FSM
        # -------------------------
        for bot in self.bots:

            # # If no crate assigned, skip
            # for cid, c in self.crates.items():
            #     if c.assigned_bot == bot.id:
            #         break


            crate = bot.assigned_crate
            if crate is None:
                continue  # bot is idle

            # ============= FSM =============
            if bot.bot_mode == -1:
                # IDLE → initialize movement towards crate
                bot.position_lock = False
                bot.orientation_lock = False
                bot.trying_to_attach = False
                bot.trying_to_detach = False
                bot.temp_time_bool = False
                bot.attempt = False

                # Compute direction from bot → crate
                dx = crate.x - bot.current_pose['x']
                dy = crate.y - bot.current_pose['y']
                bot.direction_to_proceed = math.atan2(dy, dx) - 90.0

                # Phase: turn to face crate
                bot.goals = [
                    bot.current_pose['x'],
                    bot.current_pose['y'],
                    math.degrees(bot.direction_to_proceed)
                ]
                if not bot.position_lock or not bot.orientation_lock:
                    bot.pos_reached = self.goal_to_wheel_velocities(bot, self.dt)

                if bot.pos_reached:
                    bot.pos_reached = False
                    bot.pid_x.reset()
                    bot.pid_y.reset()
                    bot.pid_theta.reset()
                    bot.bot_mode = 0
                # self.get_logger().info("Code in mode -1 block")

            # -----------------------------------
            # MODE 0 — MOVE TO CRATE CLEARANCE
            # -----------------------------------
            elif bot.bot_mode == 0:
                # Set clearance goal
                bot.position_lock = False
                bot.orientation_lock = False
                # self.get_logger().info(f"{bot.name}: Code in mode 0 block")
                gx = crate.x - self.clearance_distance * math.cos(bot.direction_to_proceed)
                gy = crate.y - self.clearance_distance * math.sin(bot.direction_to_proceed)
                gyaw = math.degrees(crate.w) + 90.0

                bot.goals = [gx, gy, gyaw]
                # self.get_logger().info(f"{bot.name} Goals set to: x={gx}, y={gy}, yaw={gyaw}")
                if not bot.position_lock or not bot.orientation_lock:
                    bot.pos_reached = self.goal_to_wheel_velocities(bot, self.dt)
                if bot.pos_reached:
                    bot.pos_reached = False
                    bot.pid_x.reset()
                    bot.pid_y.reset()
                    bot.pid_theta.reset()
                    bot.bot_mode = 1
                    self.get_logger().info(f"{bot.name}: Reached clearance point, moving to attach phase.")

            # -----------------------------------
            # MODE 1 — ALIGN + PICK (ATTACH)
            # -----------------------------------
            elif bot.bot_mode == 1:
                # Here you will insert attach sequence later
                # For now: when time for attach is done:
                bot.position_lock = True
                bot.orientation_lock = True
                bot.trying_to_attach = True

                if bot.attached:
                    bot.bot_mode = 2  # move to drop zone
                continue

            # -----------------------------------
            # MODE 2 — MOVE TO DROP ZONE
            # -----------------------------------
            elif bot.bot_mode == 2:
                drop_x = crate.destination['x']
                drop_y = crate.destination['y']
                drop_yaw = math.degrees(bot.direction_to_proceed) - 90.0

                bot.goals = [drop_x, drop_y, drop_yaw]
                if not bot.position_lock or not bot.orientation_lock:
                    bot.pos_reached = self.goal_to_wheel_velocities(bot, self.dt)

                if bot.pos_reached:
                    bot.pos_reached = False
                    bot.pid_x.reset()
                    bot.pid_y.reset()
                    bot.pid_theta.reset()
                    bot.bot_mode = 3

            # -----------------------------------
            # MODE 3 — ALIGN + PLACE (DETACH)
            # -----------------------------------
            elif bot.bot_mode == 3:
                # You will insert detach sequence here
                if not crate.attached:
                    bot.bot_mode = 4  # return home
                continue

            # -----------------------------------
            # MODE 4 — RETURN TO DOCK
            # -----------------------------------
            elif bot.bot_mode == 4:
                home_x = bot.home_location['x']
                home_y = bot.home_location['y']
                home_yaw = bot.home_location['w']

                bot.goals = [home_x, home_y, home_yaw]
                # bot.pos_reached = self.goal_to_wheel_velocities(bot, self.dt)

                if bot.pos_reached:
                    bot.pos_reached = False
                    bot.pid_x.reset()
                    bot.pid_y.reset()
                    bot.pid_theta.reset()
                    bot.bot_mode = -1  # Available again

            # ---------------------------
            # UNIVERSAL BOT MOTION LOGIC
            # ---------------------------
            # Only move if goals exist
            # if not bot.position_lock or not bot.orientation_lock:
            #     bot.pos_reached = self.goal_to_wheel_velocities(bot, self.dt)
                # self.get_logger().info("Entering goal to wheel velocities")

        # if self.goals != []:
        #     orientation_error = abs(self.goals[2]-math.degrees(self.theta_curr_crystal)%180.0) if abs(self.goals[2]-math.degrees(self.theta_curr_crystal)%180.0)<=90.0 else abs(self.goals[2]-math.degrees(self.theta_curr_crystal)%180.0-180.0)
        #     self.get_logger().info(f"{abs(self.goals[2]-math.degrees(self.theta_curr_crystal)%180.0) if abs(self.goals[2]-math.degrees(self.theta_curr_crystal)%180.0)<=90.0 else abs(self.goals[2]-math.degrees(self.theta_curr_crystal)%180.0-180.0)}")
        # else:
        #     orientation_error = 180.0
        
        # if (self.bot_mode == -1 and self.goals == []) or (self.bot_mode == 0 and orientation_error >= self.angle_threshold) and self.orientation_lock and self.position_lock:
        #     self.bot_mode = 0
        #     self.direction_to_proceed = math.atan2(self.crate_y - 205.0, -self.crate_x + 1218.0)  # Direction from dock to crate
        #     self.goals = [1218.0, 205.0, -self.direction_to_proceed*180.0/math.pi + 270.0]  # Adjust orientation to face crate
        #     self.base_angle[1] = 0.0
        #     self.elbow_angle[1] = 0.0
        #     self.goal_to_wheel_velocities_publish(0, self.dt)
        #     # self.get_logger().info("Adjusting Orientation.")

        # if (self.bot_mode == 0 and math.hypot(self.goals[0] - self.x_curr_crystal, self.goals[1] - self.y_curr_crystal) > self.position_threshold and abs(self.current_bot_pose[1].w - (-self.direction_to_proceed*180.0/math.pi + 90.0)-360.0) <= self.angle_threshold) and self.position_lock:
        #     self.orientation_lock = False
        #     self.goals = [self.crate_x + self.clearance_distance*math.cos(self.direction_to_proceed), self.crate_y - self.clearance_distance*math.sin(self.direction_to_proceed), -self.direction_to_proceed*180.0/math.pi + 270.0]
        #     self.base_angle[1] = 0.0
        #     self.elbow_angle[1] = 0.0
        #     self.goal_to_wheel_velocities_publish(0, self.dt)
        #     # self.get_logger().info("Reaching Crate.")
        #     # self.get_logger().info(f"Error is: {math.hypot(self.goals[0] - self.x_curr_crystal, self.goals[1] - self.y_curr_crystal)} mm.")
            
        # if (self.bot_mode == 0 and math.hypot(self.goals[0] - self.x_curr_crystal, self.goals[1] - self.y_curr_crystal) <= self.position_threshold and abs(self.current_bot_pose[1].w - (-self.direction_to_proceed*180.0/math.pi + 90.0)) <= self.angle_threshold/4) or self.trying_to_attach:
        #     # FIXED: Stop and attach crate                
        #     self.trying_to_attach = True
        #     self.position_lock = False
        #     if self.temp_time_bool == False:
        #         self.base_angle[1] = 90.0
        #         self.elbow_angle[1] = 90.0
        #         self.publish_wheel_velocities(0, [0.0, 0.0, 0.0, 90.0, 90.0])
        #         self.get_logger().info("Locked at Crate. Attempting to attach...")
        #         self.temp_time = self.get_clock().now()
        #         self.temp_time_bool = True
        #         self.attempt = False
        #         self.get_logger().info("time set")

        #     elif ((self.get_clock().now() - self.temp_time).nanoseconds/1e9 > 20.0 and self.attempt == False):
        #         self.attach_link_service(self.crate_id, 0)
        #         self.attempt = True
        #         self.get_logger().info("attach attempted")
        #     elif (self.attempt == True and (self.get_clock().now() - self.temp_time).nanoseconds/1e9 > 40.0):
        #         self.goals = [1410.0, 1075.0 , -self.direction_to_proceed*180.0/math.pi + 270.0]
        #         self.base_angle[1] = 45.0
        #         self.elbow_angle[1] = 45.0
        #         self.goal_to_wheel_velocities_publish(0, self.dt)
        #         self.bot_mode = 1
        #         self.position_lock = False
        #         self.temp_time_bool = False
        #         self.attempt = False
        #         self.trying_to_attach = False
        #         return
            
        # if (self.bot_mode == 1 and math.hypot(self.goals[0] - self.x_curr_crystal, self.goals[1] - self.y_curr_crystal) > 70.0) and not self.position_lock:
        #     self.goals = [1410.0, 1075.0, -self.direction_to_proceed*180.0/math.pi + 270.0]
        #     self.base_angle[1] = 45.0
        #     self.elbow_angle[1] = 45.0
        #     self.goal_to_wheel_velocities_publish(0, self.dt)
        #     self.get_logger().info(f"Error: {math.hypot(self.goals[0] - self.x_curr_crystal, self.goals[1] - self.y_curr_crystal)}")
            
        # if (self.bot_mode == 1 and math.hypot(self.goals[0] - self.x_curr_crystal, self.goals[1] - self.y_curr_crystal) <= 70.0) or self.trying_to_detach:
        #     # FIXED: Stop and detach crate
        #     self.position_lock = True
        #     self.trying_to_detach = True
        #     if self.temp_time_bool == False:
        #         self.base_angle[1] = 90.0
        #         self.elbow_angle[1] = 90.0
        #         self.publish_wheel_velocities(0, [0.0, 0.0, 0.0, 90.0, 90.0])
        #         self.get_logger().info("Locked at Drop Location. Attempting to detach...")
        #         self.temp_time = self.get_clock().now()
        #         self.temp_time_bool = True
        #         self.attempt = False
        #         self.get_logger().info("time set")
        #     elif ((self.get_clock().now() - self.temp_time).nanoseconds/1e9) > 20.0 and self.attempt == False:
        #         success = self.detach_link_service(self.crate_id, 0)
        #         self.attempt = True
        #         self.get_logger().info("detach attempted")
        #     elif (self.attempt == True and (self.get_clock().now() - self.temp_time).nanoseconds/1e9 > 40.0):
        #         self.goals = [1218.0, 205.0 , -self.direction_to_proceed*180.0/math.pi + 270.0]
        #         self.base_angle[1] = 0.0
        #         self.elbow_angle[1] = 0.0
        #         self.goal_to_wheel_velocities_publish(0, self.dt)
        #         self.bot_mode = 2
        #         self.temp_time_bool = False
        #         self.attempt = False
        #         self.trying_to_detach = False
        #         return
         
        # if (self.bot_mode == 2 and math.hypot(self.goals[0] - self.x_curr_crystal, self.goals[1] - self.y_curr_crystal) > 20.0) and not self.temp_final_pos:
        #     self.goals = [1218.0, 205.0, -self.direction_to_proceed*180.0/math.pi + 270.0]
        #     self.base_angle[1] = 10.0
        #     self.elbow_angle[1] = 10.0
        #     self.goal_to_wheel_velocities_publish(0, self.dt)
        #     self.get_logger().info(f"Error is: {math.hypot(self.goals[0] - self.x_curr_crystal, self.goals[1] - self.y_curr_crystal)}")
        
        # if (self.bot_mode == 2 and math.hypot(self.goals[0] - self.x_curr_crystal, self.goals[1] - self.y_curr_crystal) <= 15.0) or self.temp_final_pos:
        #     self.temp_final_pos = True
        #     self.goals = [1218.0, 205.0, 180.0]
        #     self.base_angle[1] = 10.0
        #     self.elbow_angle[1] = 10.0
        #     self.goal_to_wheel_velocities_publish(0, self.dt)
        #     self.get_logger().info(f"Error is: {abs(self.current_bot_pose[1].w)}")
        
        # if (self.bot_mode == 2 and math.hypot(self.goals[0] - self.x_curr_crystal, self.goals[1] - self.y_curr_crystal) <= 15.0 and abs(self.current_bot_pose[1].w) <= self.angle_threshold):
        #     self.get_logger().info("Returned to Dock. Stopping the robot.")
        #     self.publish_wheel_velocities(0, [0.0, 0.0, 0.0, 0.0, 0.0])  # Stop the robot
        #     self.bot_mode = -1
        #     self.position_lock = True
        #     self.orientation_lock = True
        #     self.temp_final_pos = False
        #     self.goals = [1218.0, 205.0, 180.0]
        #     return

    def goal_to_wheel_velocities(self, bot, dt):
        # -----------------------------------
        # Extract goal
        # -----------------------------------
        x_goal, y_goal, yaw_goal_deg = bot.goals
        yaw_goal = math.radians(yaw_goal_deg)

        # -----------------------------------
        # Extract current pose
        # -----------------------------------
        x_curr = bot.current_pose['x']
        y_curr = bot.current_pose['y']
        yaw_curr = math.radians(bot.current_pose['w'])

        # -----------------------------------
        # Compute errors
        # -----------------------------------
        err_x = x_goal - x_curr
        err_y = y_goal - y_curr
        err_yaw = yaw_goal - yaw_curr
        err_yaw = math.atan2(math.sin(err_yaw), math.cos(err_yaw))

        # -----------------------------------
        # PID output
        # -----------------------------------
        vx = -bot.pid_x.compute(err_x, dt)
        vy = -bot.pid_y.compute(err_y, dt)
        omega = -bot.pid_theta.compute(err_yaw, dt)

        # -----------------------------------
        # Rotate (vx, vy) into body frame
        # -----------------------------------
        cos_yaw = math.cos(yaw_curr)
        sin_yaw = math.sin(yaw_curr)

        # body-frame velocities
        gvx = vx*cos_yaw + vy*sin_yaw
        gvy = -vx*sin_yaw + vy*cos_yaw

        # -----------------------------------
        # Convert to wheel velocities
        # 3 omni wheels: 120° apart
        # -----------------------------------
        m1 = (gvx - (math.sqrt(3)*gvy) + omega*bot.max_vel) / 3
        m2 = (gvx + (math.sqrt(3)*gvy) + omega*bot.max_vel) / 3
        m3 = (-2*gvx + omega*bot.max_vel) / 3

        # Scale (matches your setup)
        scale = 3
        m1 *= scale
        m2 *= scale
        m3 *= scale

        self.get_logger().info(f"bot {bot.id} err_x={err_x:.1f} err_y={err_y:.1f} err_yaw={math.degrees(err_yaw):.1f} vx={vx:.2f} vy={vy:.2f} omega={omega:.3f}")

        # -----------------------------------
        # Publish wheel commands
        # -----------------------------------
        self.publish_wheel_velocities(
            bot.id,
            [m1, m2, m3, bot.base_angle, bot.elbow_angle]
        )

        # -----------------------------------
        # Check if goal reached
        # -----------------------------------
        pos_ok = math.hypot(err_x, err_y) < self.position_threshold
        yaw_ok = abs(math.degrees(err_yaw)) < self.angle_threshold

        return pos_ok and yaw_ok      # FSM uses this


    def publish_wheel_velocities(self, robot_id, wheel_vel: list):
        msg = BotCmdArray()
        cmd = BotCmd()
        cmd.id = robot_id
        cmd.m1 = wheel_vel[0]
        cmd.m2 = wheel_vel[1]
        cmd.m3 = wheel_vel[2]
        cmd.base = wheel_vel[3]
        cmd.elbow = wheel_vel[4]
        msg.cmds.append(cmd)
        self.publisher.publish(msg)
    
    def assign_jobs(self):
        """
        For each bot that is free, assign the nearest unassigned crate.
        Guarantees:
        - each crate gets assigned to at most one bot
        - each bot gets at most one crate
        """
        # Build list of unassigned crates
        unassigned = [c for cid, c in self.crates.items() if c.assigned_bot is None]

        if not unassigned:
            return

        for bot in self.bots:
            # skip bots that already have an assigned crate
            if bot.assigned_crate is not None or bot.assigned:
                continue

            # compute nearest unassigned crate
            nearest = None
            nearest_dist = None
            for c in unassigned:
                # avoid None current_pose
                bx = bot.current_pose.get('x', None)
                by = bot.current_pose.get('y', None)
                if bx is None or by is None:
                    continue
                d = math.hypot(c.x - bx, c.y - by)
                if nearest is None or d < nearest_dist:
                    nearest = c
                    nearest_dist = d

            if nearest is None:
                # no visible/unassigned crate or bot pose unknown
                continue

            # assign
            nearest.assigned_bot = bot.id            # store robot id (0,2,4)
            bot.assigned_crate = nearest
            bot.assigned = True
            bot.bot_mode = -1   # will be moved to mode 0 next control cycle
            # remove from available list so it isn't chosen again
            unassigned.remove(nearest)

            self.get_logger().info(
                f"Assigned crate {nearest.id} -> bot id {bot.id} ({bot.name}), "
                f"distance={nearest_dist:.1f} mm"
            )


def main(args=None):
    rclpy.init(args=args)
    controller = MultiHolonomicController()
    rclpy.spin(controller)
    controller.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()