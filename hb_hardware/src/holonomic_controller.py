#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from hb_interfaces.msg import Poses2D, HardwareBotCmd, HardwareBotCmdArray
import math
from enum import Enum, auto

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
        
        if abs(output) < self.max_out:
            self.integral += error * dt
            
        self.prev_error = error
        return max(-self.max_out, min(self.max_out, output))

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0

class State(Enum):
    INIT = auto()
    ORIENTING_AT_DOCK = auto()
    MOVING_TO_CRATE = auto()
    ORIENTING_AT_CRATE = auto()
    PICKING_CRATE = auto()
    MOVING_TO_DROP = auto()
    DROPPING_CRATE = auto()
    MOVING_TO_DOCK = auto()
    DOCKED = auto()

class HolonomicController(Node):
    def __init__(self):
        super().__init__('holonomic_controller')
        self.robot_id = 0
        self.bot_name = 'crystal'
        
        # --- Constants ---
        self.position_threshold = 20.0  # mm
        self.angle_threshold = 5.0      # degrees
        self.max_vel = 15.0             # rad/s
        self.clearance_distance = 154.0 # mm
        self.DOCK_COORDS = [1218.0, 205.0]
        self.DROP_COORDS = [1410.0, 1075.0]

        # --- State Variables ---
        self.current_phase = State.INIT
        self.bot_state = 0 # 0: Docked, 1: Orient, 2: Move, 3: Pick, 4: Drop
        self.state_start_time = None
        self.attempt_made = False

        # --- Navigation vars ---
        self.current_bot_pose = None
        self.crate_pose = [0.0, 0.0, 0.0, 0] # x, y, theta, id
        self.current_goal = [] # [x, y, theta]
        self.direction_to_proceed = 0.0
        
        # --- PID Setup ---
        self.pid_params = {
            'x': {'kp': 0.035, 'ki': 0.0006, 'kd': 0.004, 'max_out': self.max_vel},
            'y': {'kp': 0.035, 'ki': 0.0006, 'kd': 0.004, 'max_out': self.max_vel},
            'w': {'kp': 0.02, 'ki': 0.0005, 'kd': 0.001, 'max_out': self.max_vel}
        }
        self.pid_x = PID(**self.pid_params['x'])
        self.pid_y = PID(**self.pid_params['y'])
        self.pid_theta = PID(**self.pid_params['w'])

        # --- ROS Communications ---
        self.bot_pose_sub_ = self.create_subscription(Poses2D, '/bot_pose', self.bot_pose_cb, 10)
        self.crate_pose_sub_ = self.create_subscription(Poses2D, '/crate_pose', self.crate_pose_cb, 10)
        self.hardware_pub = self.create_publisher(HardwareBotCmdArray, '/hw_bot_cmd', 10)
        
        self.timer = self.create_timer(0.03, self.control_cb)
        self.last_time = self.get_clock().now()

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

    # #-------BOT STATES OVERALL-----#
    # #------------START-------------#

    # def dock_bot(self):
    #     self.current_goal = self.current_goal = [self.current_bot_pose.x, self.current_bot_pose.y, self.current_bot_pose.w]
    #     self.bot_state = 0
    #     self.move_to_goal()

    # def orient_bot(self, goal_angle):
    #     self.current_goal = [self.current_bot_pose.x, self.current_bot_pose.y, goal_angle]
    #     self.bot_state = 1
    #     self.move_to_goal()

    # def move_bot(self, goal_position):
    #     self.current_goal = [goal_position[0], goal_position[1], self.current_bot_pose.w]
    #     self.bot_state = 2

    # def pick_crate(self):
    #     self.current_goal = [self.current_bot_pose.x, self.current_bot_pose.y, self.current_bot_pose.w]
    #     self.bot_state = 3
    #     self.move_to_goal()
    
    # def drop_crate(self):
    #     self.current_goal = [self.current_bot_pose.x, self.current_bot_pose.y, self.current_bot_pose.w]
    #     self.bot_state = 4
    #     self.move_to_goal

    # #-------BOT STATES OVERALL-----#
    # #--------------END-------------#


    # --- Process Phases ---

    def orientingAtDock(self):
        """Calculates vector to crate and orients robot towards it."""
        dx = self.crate_pose[0] - self.DOCK_COORDS[0]
        dy = self.crate_pose[1] - self.DOCK_COORDS[1]
        self.direction_to_proceed = math.atan2(dy, -dx)
        
        target_angle = -self.direction_to_proceed * 180.0 / math.pi + 270.0
        self.current_goal = [self.DOCK_COORDS[0], self.DOCK_COORDS[1], target_angle]
        self.bot_state = 1 # Orienting
        
        self.move_to_goal(self.dt)

        if abs(self.current_bot_pose.w - target_angle) <= self.angle_threshold:
            self.get_logger().info("Oriented at Dock. Moving to Crate.")
            self.current_phase = State.MOVING_TO_CRATE

    def movingToCrate(self):
        """Moves to clearance distance from crate."""
        target_angle = -self.direction_to_proceed * 180.0 / math.pi + 270.0
        
        goal_x = self.crate_pose[0] + self.clearance_distance * math.cos(self.direction_to_proceed)
        goal_y = self.crate_pose[1] - self.clearance_distance * math.sin(self.direction_to_proceed)
        
        self.current_goal = [goal_x, goal_y, target_angle]
        self.bot_state = 2 # Moving
        
        self.move_to_goal(self.dt)

        dist_error = math.hypot(goal_x - self.x_curr, goal_y - self.y_curr)
        if dist_error <= 15.0:
             self.get_logger().info("Near Crate. Orienting for pickup.")
             self.current_phase = State.ORIENTING_AT_CRATE

    def orientingAtCrate(self):
        """Fine tune approach to crate."""
        target_angle = -self.direction_to_proceed * 180.0 / math.pi + 270.0
        self.current_goal = [self.crate_pose[0], self.crate_pose[1], target_angle]
        self.bot_state = 2
        
        self.move_to_goal(self.dt)
        
        dist_to_crate = math.hypot(self.crate_pose[0] - self.x_curr, self.crate_pose[1] - self.y_curr)
        
        if dist_to_crate <= self.position_threshold:
            self.get_logger().info("At Crate. Starting Pick Sequence.")
            self.state_start_time = self.get_clock().now()
            self.attempt_made = False
            self.current_phase = State.PICKING_CRATE

    def pickingCrate(self):
        """Stops wheels, sends PICK state (3), waits for ESP to act."""
        self.bot_state = 3 # Picking
        
        # Stop wheels while arm moves
        self.publish_wheel_velocities([0.0, 0.0, 0.0])
        
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9

        # Wait for arm action to complete (adjust time based on ESP speed)
        if elapsed > 2.0 and not self.attempt_made:
            # self.attach_link_service(self.crate_pose[3]) # Uncomment if simulation requires it
            self.get_logger().info("Attaching Crate...")
            self.attempt_made = True
        
        if self.attempt_made and elapsed > 4.0:
            self.get_logger().info("Crate Attached. Moving to Drop.")
            self.current_phase = State.MOVING_TO_DROP

    def movingToDropLocation(self):
        """Move towards drop zone."""
        target_angle = -self.direction_to_proceed * 180.0 / math.pi + 270.0
        self.current_goal = [self.DROP_COORDS[0], self.DROP_COORDS[1], target_angle]
        self.bot_state = 2 # Moving
        
        self.move_to_goal(self.dt)

        dist = math.hypot(self.current_goal[0] - self.x_curr, self.current_goal[1] - self.y_curr)
        if dist <= 70.0:
            self.get_logger().info("At Drop Location. Dropping.")
            self.state_start_time = self.get_clock().now()
            self.attempt_made = False
            self.current_phase = State.DROPPING_CRATE

    def droppingCrate(self):
        """Stops wheels, sends DROP state (4), waits for ESP to act."""
        self.bot_state = 4 # Dropping
        self.publish_wheel_velocities([0.0, 0.0, 0.0])

        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9

        if elapsed > 2.0 and not self.attempt_made:
            # self.detach_link_service(self.crate_pose[3]) # Uncomment if simulation requires it
            self.get_logger().info("Detaching Crate...")
            self.attempt_made = True
            
        if self.attempt_made and elapsed > 4.0:
            self.get_logger().info("Crate Detached. Returning to Dock.")
            self.current_phase = State.MOVING_TO_DOCK

    def movingToDock(self):
        target_angle = -self.direction_to_proceed * 180.0 / math.pi + 270.0
        self.current_goal = [self.DOCK_COORDS[0], self.DOCK_COORDS[1], target_angle]
        self.bot_state = 2
        
        self.move_to_goal(self.dt)
        
        dist = math.hypot(self.current_goal[0] - self.x_curr, self.current_goal[1] - self.y_curr)
        if dist <= self.position_threshold:
            self.current_phase = State.ORIENTING_AT_DOCK # Or switch to DOCKED if mission over

    def Docked(self):
        self.bot_state = 0
        self.current_goal = [self.DOCK_COORDS[0], self.DOCK_COORDS[1], 180.0]
        self.move_to_goal(self.dt)
        
        if abs(self.current_bot_pose.w - 180.0) < self.angle_threshold:
             self.publish_wheel_velocities([0.0, 0.0, 0.0])
             self.get_logger().info("Mission Complete. Docked.")

    # --- Main Control Loop ---
    def control_cb(self):
        if self.current_bot_pose is None:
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
            self.current_phase = State.ORIENTING_AT_DOCK
        elif self.current_phase == State.ORIENTING_AT_DOCK:
            self.orientingAtDock()
        elif self.current_phase == State.MOVING_TO_CRATE:
            self.movingToCrate()
        elif self.current_phase == State.ORIENTING_AT_CRATE:
            self.orientingAtCrate()
        elif self.current_phase == State.PICKING_CRATE:
            self.pickingCrate()
        elif self.current_phase == State.MOVING_TO_DROP:
            self.movingToDropLocation()
        elif self.current_phase == State.DROPPING_CRATE:
            self.droppingCrate()
        elif self.current_phase == State.MOVING_TO_DOCK:
            self.movingToDock()
        elif self.current_phase == State.DOCKED:
            self.Docked()

    # --- Movement Logic ---
    def move_to_goal(self, dt):
        x_goal, y_goal, theta_goal = self.current_goal
        
        error_x = x_goal - self.x_curr
        error_y = y_goal - self.y_curr
        error_theta = theta_goal - self.theta_curr
        error_theta = (error_theta + math.pi) % (2 * math.pi) - math.pi 

        vx = -1 * self.pid_x.compute(error_x, dt)
        vy = -1 * self.pid_y.compute(error_y, dt)
        omega = self.pid_theta.compute(error_theta, dt)

        bot_w_rad = math.radians(self.current_bot_pose.w)
        gvx = vx*math.cos(bot_w_rad - math.pi/2) - vy*math.sin(bot_w_rad - math.pi/2)
        gvy = vx*math.sin(bot_w_rad - math.pi/2) + vy*math.cos(bot_w_rad - math.pi/2)

        # Wheel velocities (Only 3 wheels now)
        wheel_vel = [
            5*(gvx - (math.sqrt(3) * gvy) + (self.max_vel * omega)) / 3,
            5*(gvx + (math.sqrt(3) * gvy) + (self.max_vel * omega)) / 3,
            5*(-2 * gvx + (self.max_vel * omega)) / 3
        ]
        
        self.publish_cmds(wheel_vel)

    def publish_wheel_velocities(self, wheel_vel):
        self.publish_cmds(wheel_vel)

    def publish_cmds(self, wheel_vel: list):
        hw_msg = HardwareBotCmdArray()
        hw_cmd = HardwareBotCmd()
        hw_cmd.id = self.robot_id
        hw_cmd.state = self.bot_state

        max_vel = self.max_vel  # define this once in __init__
        range_factor = 0.1

        def normalize(v):
            v = max(min(v, max_vel), -max_vel)   # clamp
            return float(90 - (v / max_vel) * 90 * range_factor)

        hw_cmd.m1 = normalize(wheel_vel[0])
        hw_cmd.m2 = normalize(wheel_vel[1])
        hw_cmd.m3 = normalize(wheel_vel[2])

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