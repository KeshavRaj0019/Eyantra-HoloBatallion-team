#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from hb_interfaces.msg import Poses2D, HardwareBotCmd, HardwareBotCmdArray
from hb_interfaces.srv import HWBotCmd
import math
from enum import Enum, auto
from itertools import product

class State(Enum):
    INIT = auto()
    ORIENTING_AT_DOCK = auto()
    MOVING_TO_CRATE = auto()
    ORIENTING_AT_CRATE = auto()
    PICKING_CRATE = auto()
    ORIENTING_TO_DROP = auto()
    MOVING_TO_DROP = auto()
    DROPPING_CRATE = auto()
    ORIENTING_TO_DOCK = auto()
    MOVING_TO_DOCK = auto()
    ORIENTING_AT_DOCK_FINAL = auto()
    DOCKED = auto()

class HolonomicController(Node):
    def __init__(self):
        super().__init__('holonomic_controller')
        self.robot_id = 0
        self.bot_name = 'crystal'
        
        # --- Constants ---
        self.position_threshold = 20.0  # mm
        self.angle_threshold = 5.0      # degrees
        # self.max_vel = 15.0             # rad/s
        self.clearance_distance = 254.0 # mm
        self.DOCK_COORDS = [1218.0, 205.0]
        self.DROP_COORDS_X = [1020.0, 1410.0]
        self.DROP_COORDS_Y = [1075.0, 1355.0]
        self.DROP_COORDS_LIST = list(product(self.DROP_COORDS_X, self.DROP_COORDS_Y))
        self.DROP_COORDS = [1165.0, 1215.0]

        # --- State Variables ---
        self.current_phase = State.INIT
        self.bot_state = 0 # 0: Docked, 1: Orient, 2: Move, 3: Pick, 4: Drop
        # self.attempt_made = False
        self.state_start_time = 0.0
        self.proxim_state = 0
        self.proxim_state_change = -1       # 0->1 corresponds to 0, 1->0 corresponds to 1
        self.phase_started = False

        # --- Navigation vars ---
        self.current_bot_pose = None
        self.crate_pose = [0.0, 0.0, 0.0, 0] # x, y, theta, id
        # self.current_goal = [] # [x, y, theta]
        self.direction_to_proceed = 0.0
    

        # --- ROS Communications ---
        self.bot_pose_sub_ = self.create_subscription(Poses2D, '/bot_pose', self.bot_pose_cb, 10)
        self.crate_pose_sub_ = self.create_subscription(Poses2D, '/crate_pose', self.crate_pose_cb, 10)
        self.hardware_pub = self.create_publisher(HardwareBotCmdArray, '/hw_bot_cmd', 1)
        self.status_sub = self.create_subscription(String, f'/{self.bot_name}/status', self.proxim_cb, 10)
        self.cmd_client_ = self.create_client(HWBotCmd, f"{self.bot_name}/cmd")
        
        self.timer = self.create_timer(1, self.control_cb)
        self.last_time = self.get_clock().now()

        self.dist_sent = False

    # --- Callbacks ---
    def bot_pose_cb(self, msg: Poses2D):
        for pose in msg.poses:
            if pose.id == self.robot_id:
                self.current_bot_pose = pose
                break

    def crate_pose_cb(self, msg: Poses2D):
        if msg.poses:
            self.crate_pose[0] = msg.poses[0].x
            self.crate_pose[1] = msg.poses[0].y
            self.crate_pose[2] = msg.poses[0].w
            self.crate_pose[3] = int(msg.poses[0].id)

    def proxim_cb(self, msg):
        if msg.data == '0' and self.proxim_state == 1:
            self.proxim_state_change = 0
        elif msg.data == '1' and self.proxim_state == 0:
            self.proxim_state_change = 1
        self.proxim_state = int(msg.data)

    def send_bot_cmd(self, command, value):
        while not self.cmd_client_.wait_for_service(1.0):
            self.get_logger().warn("Waiting for service...")
        request = HWBotCmd.Request()
        request.id = self.robot_id
        request.state = self.bot_state
        request.command = command
        request.value = value
        future = self.cmd_client_.call_async(request)
        future.add_done_callback(self.send_bot_cmd_response)
        # self.get_logger().info(f'Called: {request.state}, {request.value}')

    def send_bot_cmd_response(self, future):
        response = future.result()
        if response.success:
            self.get_logger().info(f'Service response: {response.success}')
        else:
            pass
        
    # --- Process Phases ---

    def orientingAtDock(self):
        """Calculates vector to crate and orients robot towards it."""
        if not self.phase_started:
            dx = self.crate_pose[0] - self.DOCK_COORDS[0]
            dy = self.crate_pose[1] - self.DOCK_COORDS[1]
            self.direction_to_proceed = math.atan2(dy, dx)
            target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0
            self.bot_state = 1 # Orienting
            target_angle = int(round(target_angle))
            self.send_bot_cmd('', target_angle)

            self.phase_started = True 

        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9   
        target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0

        if abs(self.current_bot_pose.w - target_angle) <= self.angle_threshold or elapsed > 10.0:
            self.get_logger().info("Oriented at Dock. Moving to Crate.")
            self.enter_state(State.MOVING_TO_CRATE)

    def movingToCrate(self):
        """Moves to clearance distance from crate."""
        if not self.phase_started:
            goal_x = self.crate_pose[0] + self.clearance_distance * math.cos(self.direction_to_proceed)
            goal_y = self.crate_pose[1] - self.clearance_distance * math.sin(self.direction_to_proceed)
            
            self.bot_state = 2 # Moving
            dist = math.hypot(goal_x - self.x_curr, goal_y - self.y_curr)
            dist_int = int(round(dist))
            # self.publish_cmds(dist_error_int)
            self.send_bot_cmd('', dist_int)
            self.phase_started = True

        goal_x = self.crate_pose[0] + self.clearance_distance * math.cos(self.direction_to_proceed)
        goal_y = self.crate_pose[1] - self.clearance_distance * math.sin(self.direction_to_proceed)
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        dist = math.hypot(goal_x - self.x_curr, goal_y - self.y_curr)
        if dist <= self.position_threshold or self.proxim_state_change == 0 or elapsed > 30.0:
            self.get_logger().info("Near Crate. Orienting for pickup.")
            self.proxim_state_change = -1
            self.enter_state(State.ORIENTING_AT_CRATE)

    def orientingAtCrate(self):
        """Fine tune approach to crate."""
        if not self.phase_started:
            dx = self.crate_pose[0] - self.x_curr
            dy = self.crate_pose[1] - self.y_curr
            self.direction_to_proceed = math.atan2(dy, dx)
            target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0
            # self.current_goal = [self.crate_pose[0], self.crate_pose[1], target_angle]
            self.bot_state = 1
            target_angle = int(round(target_angle))
            # self.publish_cmds(target_angle)
            self.send_bot_cmd('', target_angle)
            # self.move_to_goal(self.dt)
            self.phase_started = True
        
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0
        
        # dist_to_crate = math.hypot(self.crate_pose[0] - self.x_curr, self.crate_pose[1] - self.y_curr)
        # if dist_to_crate <= self.position_threshold:
        #     self.get_logger().info("At Crate. Starting Pick Sequence.")
        #     self.state_start_time = self.get_clock().now()
        #     self.attempt_made = False
        #     self.current_phase = State.PICKING_CRATE

        if abs(self.current_bot_pose.w - target_angle) <= self.angle_threshold or self.proxim_state_change == 0 or elapsed > 10.0:
            self.get_logger().info("Oriented at Dock. Moving to Crate.")
            self.proxim_state_change = -1
            self.enter_state(State.PICKING_CRATE)

    def pickingCrate(self):
        """Stops wheels, sends PICK state (3), waits for ESP to act."""
        if not self.phase_started:
            self.bot_state = 3 # Picking
            # self.publish_cmds(0)
            self.send_bot_cmd('', 0)
            self.phase_started = True
        
        # Stop wheels while arm moves
        # self.publish_wheel_velocities([0.0, 0.0, 0.0])
        
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9

        # Wait for arm action to complete (adjust time based on ESP speed)
        # if elapsed > 2.0 and not self.attempt_made:
        #     # self.attach_link_service(self.crate_pose[3]) # Uncomment if simulation requires it
        #     self.get_logger().info("Attaching Crate...")
        #     self.attempt_made = True
        
        # if self.attempt_made and elapsed > 4.0:
        #     self.get_logger().info("Crate Attached. Moving to Drop.")
        #     self.current_phase = State.MOVING_TO_DROP

        if elapsed > 10.0 or self.proxim_state_change == 1:
            self.get_logger().info("Crate Attached. Moving to Drop.")
            self.proxim_state_change = -1
            self.enter_state(State.ORIENTING_TO_DROP)

    def orientingToDrop(self):
        if not self.phase_started:
            # if self.x_curr <= 1219.0:
            #     if self.y_curr <= 1219.0:
            #         self.DROP_COORDS = self.DROP_COORDS_LIST[0]
            #     else:
            #         self.DROP_COORDS = self.DROP_COORDS_LIST[1]
            # else:
            #     if self.y_curr <= 1219.0:
            #         self.DROP_COORDS = self.DROP_COORDS_LIST[2]
            #     else:
            #         self.DROP_COORDS = self.DROP_COORDS_LIST[3]
            dx = self.DROP_COORDS[0] - self.x_curr
            dy = self.DROP_COORDS[1] - self.y_curr
            self.direction_to_proceed = math.atan2(dy, dx)
            self.get_logger().info(f"{self.direction_to_proceed}")
            self.phase_started = True
            target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0
            # self.current_goal = [self.DOCK_COORDS[0], self.DOCK_COORDS[1], target_angle, "ORIENT"]
            self.bot_state = 1 # Orienting
            target_angle = int(round(target_angle))
            # self.move_to_goal(self.dt)
            # self.publish_cmds(target_angle)
            self.send_bot_cmd('', target_angle)

        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0

        if abs(self.current_bot_pose.w - target_angle) <= self.angle_threshold or elapsed > 15.0:
            self.get_logger().info("Oriented at Dock. Moving to Crate.")
            self.state_start_time = self.get_clock().now()
            self.enter_state(State.MOVING_TO_DROP)

    def movingToDropLocation(self):
        """Move towards drop zone."""
        if not self.phase_started:
            goal_x = self.DROP_COORDS[0] + self.clearance_distance * math.cos(self.direction_to_proceed)
            goal_y = self.DROP_COORDS[1] - self.clearance_distance * math.sin(self.direction_to_proceed)

            # target_angle = -self.direction_to_proceed * 180.0 / math.pi + 270.0
            # self.current_goal = [self.DROP_COORDS[0], self.DROP_COORDS[1], target_angle]
            self.bot_state = 2 # Moving
            # self.move_to_goal(self.dt)
            dist = math.hypot(goal_x - self.x_curr, goal_y - self.y_curr)
            dist_int = int(round(dist))
            # self.publish_cmds(dist_int)
            self.send_bot_cmd('', dist_int)
            self.phase_started = True

        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        goal_x = self.DROP_COORDS[0] + self.clearance_distance * math.cos(self.direction_to_proceed)
        goal_y = self.DROP_COORDS[1] - self.clearance_distance * math.sin(self.direction_to_proceed)
        dist = math.hypot(goal_x - self.x_curr, goal_y - self.y_curr)
        if dist <= 70.0 or elapsed > 20.0:
            self.get_logger().info("At Drop Location. Dropping.")
            self.enter_state(State.DROPPING_CRATE)

    def droppingCrate(self):
        """Stops wheels, sends DROP state (4), waits for ESP to act."""
        if not self.phase_started:
            self.bot_state = 4 # Dropping
            # self.publish_wheel_velocities([0.0, 0.0, 0.0])
            # self.publish_cmds(0)
            self.send_bot_cmd('', 0)
            self.phase_started = True

        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9

        # if elapsed > 2.0 and not self.attempt_made:
        #     # self.detach_link_service(self.crate_pose[3]) # Uncomment if simulation requires it
        #     self.get_logger().info("Detaching Crate...")
        #     self.attempt_made = True
            
        # if self.attempt_made and elapsed > 4.0:
        #     self.get_logger().info("Crate Detached. Returning to Dock.")
        #     self.current_phase = State.MOVING_TO_DOCK

        if elapsed > 10.0 or self.proxim_state_change == 0:
            self.get_logger().info("Crate Detached. Returning to Dock.")
            self.proxim_state_change = -1
            self.enter_state(State.ORIENTING_TO_DOCK)

    def orientingToDock(self):
        if not self.phase_started:
            dx = self.DOCK_COORDS[0] - self.x_curr
            dy = self.DOCK_COORDS[1] - self.y_curr
            self.direction_to_proceed = math.atan2(dy, dx)
            self.get_logger().info(f"{self.direction_to_proceed}")
            
            target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0
            # self.current_goal = [self.DOCK_COORDS[0], self.DOCK_COORDS[1], target_angle, "ORIENT"]
            self.bot_state = 1 # Orienting
            target_angle = int(round(target_angle)) - 5
            # self.move_to_goal(self.dt)
            # self.publish_cmds(target_angle)
            self.send_bot_cmd('', target_angle)
            self.phase_started = True

        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0

        if abs(self.current_bot_pose.w - target_angle) <= self.angle_threshold or elapsed > 10.0:
            self.get_logger().info("Oriented to Dock. Moving to Dock.")
            self.enter_state(State.MOVING_TO_DOCK)

    def movingToDock(self):
        if not self.phase_started:
            goal_x = self.DOCK_COORDS[0]
            goal_y = self.DOCK_COORDS[1] 
            self.bot_state = 2
            # self.move_to_goal(self.dt)
            dist = math.hypot(goal_x - self.x_curr, goal_y - self.y_curr)
            dist_int = int(round(dist)) + 100
            # self.publish_cmds(dist_int)
            self.send_bot_cmd('', dist_int)
            self.phase_started = True

        goal_x = self.DOCK_COORDS[0] 
        goal_y = self.DOCK_COORDS[1]
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        dist = math.hypot(goal_x - self.x_curr, goal_y - self.y_curr)

        if dist <= self.position_threshold or elapsed > 20.0:
            self.enter_state(State.ORIENTING_AT_DOCK_FINAL) # Or switch to DOCKED if mission over

    def orientingAtDockFinal(self):
        if not self.phase_started:
            self.direction_to_proceed = 0.0
            target_angle = 90.0
            self.bot_state = 1
            # self.current_goal = [self.DOCK_COORDS[0], self.DOCK_COORDS[1], 180.0]
            # self.move_to_goal(self.dt)
            target_angle = int(round(target_angle))
            self.send_bot_cmd('', target_angle)
            self.phase_started = True

        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0
        
        if abs(self.current_bot_pose.w - 0.0) < self.angle_threshold or elapsed > 10.0:
            #  self.publish_wheel_velocities([0.0, 0.0, 0.0])
            self.bot_state = 0
            self.enter_state(State.DOCKED)

    def Docked(self):
        if not self.phase_started:
            self.send_bot_cmd('', 0)
            self.phase_started = True    
        self.get_logger().info("Mission Complete. Docked.")

    def enter_state(self, new_state):
        self.current_phase = new_state
        self.phase_started = False
        self.state_start_time = self.get_clock().now()

    # --- Main Control Loop ---
    def control_cb(self):
        if self.current_bot_pose is None or self.crate_pose == [0.0, 0.0, 0.0, 0]:
            return

        now = self.get_clock().now()
        self.dt = (now - self.last_time).nanoseconds / 1e9
        if self.dt <= 0: return
        self.last_time = now

        # Update Current State
        rad_w = math.radians(self.current_bot_pose.w)
        self.x_curr = self.current_bot_pose.x + 25*(math.sin(rad_w) + math.cos(rad_w))
        self.y_curr = self.current_bot_pose.y + 25*(math.cos(rad_w) - math.sin(rad_w))
        self.theta_curr = rad_w

        # Dispatcher
        if self.current_phase == State.INIT:
            self.enter_state(State.ORIENTING_AT_DOCK)
            return
        elif self.current_phase == State.ORIENTING_AT_DOCK:
            self.orientingAtDock()
        elif self.current_phase == State.MOVING_TO_CRATE:
            self.movingToCrate()
        elif self.current_phase == State.ORIENTING_AT_CRATE:
            self.orientingAtCrate()
        elif self.current_phase == State.PICKING_CRATE:
            self.pickingCrate()
        elif self.current_phase == State.ORIENTING_TO_DROP:
            self.orientingToDrop()
        elif self.current_phase == State.MOVING_TO_DROP:
            self.movingToDropLocation()
        elif self.current_phase == State.DROPPING_CRATE:
            self.droppingCrate()
        elif self.current_phase == State.ORIENTING_TO_DOCK:
            self.orientingToDock()
        elif self.current_phase == State.MOVING_TO_DOCK:
            self.movingToDock()
        elif self.current_phase == State.ORIENTING_AT_DOCK_FINAL:
            self.orientingAtDockFinal()
        elif self.current_phase == State.DOCKED:
            self.Docked()

    # --- Movement Logic ---
    # def move_to_goal(self, dt):
    #     x_goal, y_goal, theta_goal, bot_motive = self.current_goal
        
    #     error_x = x_goal - self.x_curr
    #     error_y = y_goal - self.y_curr
    #     error_theta = theta_goal - self.theta_curr
    #     error_theta = (error_theta + math.pi) % (2 * math.pi) - math.pi 

    #     vx = -1 * self.pid_x.compute(error_x, dt)
    #     vy = -1 * self.pid_y.compute(error_y, dt)
    #     omega = self.pid_theta.compute(error_theta, dt)

    #     bot_w_rad = math.radians(self.current_bot_pose.w)
    #     gvx = vx*math.cos(bot_w_rad - math.pi/2) - vy*math.sin(bot_w_rad - math.pi/2)
    #     gvy = vx*math.sin(bot_w_rad - math.pi/2) + vy*math.cos(bot_w_rad - math.pi/2)

    #     # Wheel velocities (Only 3 wheels now)
    #     if (bot_motive == "ORIENT"):
    #         if omega > 0:
    #             wheel_vel = [9, 9, 9]
    #         elif omega < 0:
    #             wheel_vel = [-9, -9, -9]
    #         else:
    #             wheel_vel = [0, 0, 0]
        
    #     # wheel_vel = [
    #     #     5*(gvx - (math.sqrt(3) * gvy) + (self.max_vel * omega)) / 3,
    #     #     5*(gvx + (math.sqrt(3) * gvy) + (self.max_vel * omega)) / 3,
    #     #     5*(-2 * gvx + (self.max_vel * omega)) / 3
    #     # ]
        
    #     self.publish_cmds(wheel_vel)

    def publish_cmds(self, data):
        hw_msg = HardwareBotCmdArray()
        hw_cmd = HardwareBotCmd()
        hw_cmd.id = self.robot_id
        hw_cmd.state = self.bot_state
        hw_cmd.data = data

        # max_vel = self.max_vel  # define this once in __init__
        # max_range = 20

        # def normalize(v):
        #     v = max(min(v, max_vel), -max_vel)

        #     if v > 0:
        #         return float(90 + (v / max_vel) * max_range)
        #     elif v < 0:
        #         return float(90 + (v / max_vel) * max_range)
        #     else:
        #         return 90

        # hw_cmd.m1 = normalize(-wheel_vel[0])
        # hw_cmd.m2 = normalize(-wheel_vel[1])
        # hw_cmd.m3 = normalize(-wheel_vel[2])

        hw_msg.cmds.append(hw_cmd)
        self.hardware_pub.publish(hw_msg)

def main(args=None):
    rclpy.init(args=args)
    controller = HolonomicController()
    rclpy.spin(controller)
    controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()