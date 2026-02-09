#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from hb_interfaces.msg import Poses2D, HardwareBotCmd, HardwareBotCmdArray
from hb_interfaces.srv import HWBotCmd, AssignTask
import math
from enum import Enum, auto
from itertools import product

class GlobalState(Enum):
    INIT = auto()
    FOLLOW_PATH_TO_CRATE = auto()
    PICKING_CRATE = auto()
    FOLLOW_PATH_TO_DROP = auto()
    DROPPING_CRATE = auto()
    FOLLOW_PATH_TO_DOCK = auto()
    DOCKED = auto()

class PathState(Enum):
    ORIENTING = auto()
    MOVING = auto()
    DONE = auto()
    NUM = 0

class HolonomicFollower(Node):
    def __init__(self):
        super().__init__('holonomic_follower')
        # ----------------------------
        # Declared Parameters
        # ----------------------------
        self.declare_parameter('bot_name', 'gfkfk').value
        self.bot_name = self.get_parameter('bot_name').get_parameter_value().string_value
        self.get_logger().info(f"Started Driver node for {self.bot_name}")
        self.declare_parameter('bot_id', 0).value
        self.robot_id = self.get_parameter('bot_id').get_parameter_value().integer_value

        self.declare_parameter('clearance_distance', 254.0).value
        self.declare_parameter('position_threshold', 20.0).value
        self.declare_parameter('angle_threshold', 5.0).value
        self.clearance_distance = self.get_parameter('clearance_distance').get_parameter_value().double_value
        self.position_threshold = self.get_parameter('position_threshold').get_parameter_value().double_value
        self.angle_threshold = self.get_parameter('angle_threshold').get_parameter_value().double_value

        self.declare_parameter('dock_x', 1218.0).value
        self.declare_parameter('dock_y', 205.0).value
        self.declare_parameter('dock_theta', 90.0).value
        self.dock_x = self.get_parameter('dock_x').get_parameter_value().double_value
        self.dock_y = self.get_parameter('dock_y').get_parameter_value().double_value
        self.dock_theta = self.get_parameter('dock_theta').get_parameter_value().double_value
        self.DOCK_COORDS = [self.dock_x, self.dock_y]     

        # --- State Variables ---
        self.current_task = None 
        # self.current_task = {"crate_id": int, "drop_x": float, "drop_y": float}
        self.target_crate_pose = None
        self.task_requested = False
        self.current_phase = GlobalState.INIT
        self.bot_state = 0                  # 0: Docked, 1: Orient, 2: Move, 3: Pick, 4: Drop
        self.state_start_time = 0.0
        self.proxim_state = 0
        self.proxim_state_change = -1       # 0->1 corresponds to 0, 1->0 corresponds to 1
        self.phase_started = False
        self.last_time = self.get_clock().now()
        self.dist_sent = False

        # --- Navigation vars ---
        self.current_bot_pose = None
        self.direction_to_proceed = 0.0    

        # --- ROS Communications ---
        self.bot_pose_sub_ = self.create_subscription(Poses2D, '/bot_pose', self.bot_pose_cb, 10)
        self.crate_pose_sub_ = self.create_subscription(Poses2D, '/crate_pose', self.crate_pose_cb, 10)
        self.hardware_pub = self.create_publisher(HardwareBotCmdArray, '/hw_bot_cmd', 1)
        self.status_sub = self.create_subscription(String, '/status', self.proxim_cb, 10)
        self.assign_client = self.create_client(AssignTask, '/assign_crate')
        self.cmd_client_ = self.create_client(HWBotCmd, "cmd")
        
        self.timer = self.create_timer(1, self.control_cb)

    # --- Callbacks ---
    def bot_pose_cb(self, msg: Poses2D):
        for pose in msg.poses:
            if pose.id == self.robot_id:
                self.current_bot_pose = pose
                break

    def crate_pose_cb(self, msg: Poses2D):
        if self.current_task is None:
            return
        
        for pose in msg.poses:
            if pose.id == self.current_task['crate_id']:
                self.target_crate_pose = pose
                break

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

    def send_bot_cmd_response(self, future):
        response = future.result()
        if response.success:
            # self.get_logger().info(f'Service response: {response.success}')
            pass
        else:
            pass

    def request_task(self):
        if not self.assign_client.wait_for_service(timeout_sec=1.0):
            return

        req = AssignTask.Request()
        req.bot_name = self.bot_name
        req.bot_id = self.robot_id

        self.task_requested = True
        future = self.assign_client.call_async(req)
        future.add_done_callback(self.task_response_cb)

    def task_response_cb(self, future):
        response = future.result()
        if not response.assigned:
            self.task_requested = False
            return

        self.current_task = {
            'crate_id': response.crate_id,
            'drop_x': response.drop_x,
            'drop_y': response.drop_y
        }

        self.get_logger().info(f"{self.bot_name}: Assigned crate {response.crate_id}")
        
    # --- Process Phases ---

    def orientingAtDock(self):
        """Calculates vector to crate and orients robot towards it."""
        if not self.phase_started:
            dx = self.target_crate_pose.x - self.x_curr
            dy = self.target_crate_pose.y - self.y_curr
            self.direction_to_proceed = math.atan2(dy, dx)
            target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0
            self.bot_state = 1 # Orienting
            target_angle = int(round(target_angle))
            self.send_bot_cmd('', target_angle)

            self.phase_started = True 

        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9   
        target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0

        if abs(self.current_bot_pose.w - target_angle) <= self.angle_threshold or elapsed > 10.0:
            self.get_logger().info(f"{self.bot_name}: Oriented at Dock. Moving to Crate.")
            self.enter_state(GlobalState.MOVING_TO_CRATE)

    def movingToCrate(self):
        """Moves to clearance distance from crate."""
        if not self.phase_started:
            goal_x = self.target_crate_pose.x + self.clearance_distance * math.cos(self.direction_to_proceed)
            goal_y = self.target_crate_pose.y - self.clearance_distance * math.sin(self.direction_to_proceed)
            
            self.bot_state = 2 # Moving
            dist = math.hypot(goal_x - self.x_curr, goal_y - self.y_curr)
            dist_int = int(round(dist))
            # self.publish_cmds(dist_error_int)
            self.send_bot_cmd('', dist_int)
            self.phase_started = True

        goal_x = self.target_crate_pose.x + self.clearance_distance * math.cos(self.direction_to_proceed)
        goal_y = self.target_crate_pose.y - self.clearance_distance * math.sin(self.direction_to_proceed)
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        dist = math.hypot(goal_x - self.x_curr, goal_y - self.y_curr)
        if dist <= self.position_threshold or self.proxim_state_change == 0 or elapsed > 30.0:
            self.get_logger().info(f"{self.bot_name}: Near Crate. Orienting for pickup.")
            self.proxim_state_change = -1
            self.enter_state(GlobalState.ORIENTING_AT_CRATE)

    def orientingAtCrate(self):
        """Fine tune approach to crate."""
        if not self.phase_started:
            dx = self.target_crate_pose.x - self.x_curr
            dy = self.target_crate_pose.y - self.y_curr
            self.direction_to_proceed = math.atan2(dy, dx)
            target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0
            self.bot_state = 1
            target_angle = int(round(target_angle))
            self.send_bot_cmd('', target_angle)
            self.phase_started = True
        
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0

        if abs(self.current_bot_pose.w - target_angle) <= self.angle_threshold or self.proxim_state_change == 0 or elapsed > 10.0:
            self.get_logger().info(f"{self.bot_name}: Oriented at Crate. Moving to Crate.")
            self.proxim_state_change = -1
            self.enter_state(GlobalState.MOVING_AT_CRATE)

    def movingAtCrate(self):
        if not self.phase_started:
          goal_x = self.target_crate_pose.x + self.clearance_distance * math.cos(self.direction_to_proceed)
          goal_y = self.target_crate_pose.y - self.clearance_distance * math.sin(self.direction_to_proceed)
          
          self.bot_state = 2 # Moving
          dist = math.hypot(goal_x - self.x_curr, goal_y - self.y_curr)
          dist_int = int(round(dist) - 200) 
          # self.publish_cmds(dist_error_int)
          self.send_bot_cmd('', dist_int)
          self.phase_started = True
      
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        goal_x = self.target_crate_pose.x + self.clearance_distance * math.cos(self.direction_to_proceed)
        goal_y = self.target_crate_pose.y - self.clearance_distance * math.sin(self.direction_to_proceed)
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        dist = max(math.hypot(goal_x - self.x_curr, goal_y - self.y_curr) - 200, 0)

        if dist <= self.position_threshold or self.proxim_state_change == 0 or elapsed > 10.0:
            self.get_logger().info(f"{self.bot_name}: At Crate. Picking Up Crate")
            self.proxim_state_change = -1
            self.enter_state(GlobalState.PICKING_CRATE)

    def pickingCrate(self):
        """Stops wheels, sends PICK state (3), waits for ESP to act."""
        if not self.phase_started:
            self.bot_state = 3 # Picking
            # self.publish_cmds(0)
            self.send_bot_cmd('', 0)
            self.phase_started = True

        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9

        if elapsed > 10.0 or self.proxim_state_change == 1:
            self.get_logger().info(f"{self.bot_name}: Crate Attached. Moving to Drop.")
            self.proxim_state_change = -1
            self.enter_state(GlobalState.ORIENTING_TO_DROP)

    def orientingToDrop(self):
        if not self.phase_started:
            dx = self.current_task['drop_x'] - self.x_curr
            dy = self.current_task['drop_y'] - self.y_curr
            self.direction_to_proceed = math.atan2(dy, dx)
            self.get_logger().info(f"{self.direction_to_proceed}")
            self.phase_started = True
            target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0
            self.bot_state = 1 # Orienting
            target_angle = int(round(target_angle))
            self.send_bot_cmd('', target_angle)

        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0

        if abs(self.current_bot_pose.w - target_angle) <= self.angle_threshold or elapsed > 15.0:
            self.get_logger().info(f"{self.bot_name}: Oriented at Dock. Moving to Crate.")
            self.state_start_time = self.get_clock().now()
            self.enter_state(GlobalState.MOVING_TO_DROP)

    def movingToDropLocation(self):
        """Move towards drop zone."""
        if not self.phase_started:
            goal_x = self.current_task['drop_x'] + self.clearance_distance * math.cos(self.direction_to_proceed)
            goal_y = self.current_task['drop_y'] - self.clearance_distance * math.sin(self.direction_to_proceed)

            self.bot_state = 2 # Moving

            dist = math.hypot(goal_x - self.x_curr, goal_y - self.y_curr)
            dist_int = int(round(dist))

            self.send_bot_cmd('', dist_int)
            self.phase_started = True

        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        goal_x = self.current_task['drop_x'] + self.clearance_distance * math.cos(self.direction_to_proceed)
        goal_y = self.current_task['drop_y'] - self.clearance_distance * math.sin(self.direction_to_proceed)
        dist = math.hypot(goal_x - self.x_curr, goal_y - self.y_curr)
        if dist <= 70.0 or elapsed > 20.0:
            self.get_logger().info(f"{self.bot_name}: At Drop Location. Dropping.")
            self.enter_state(GlobalState.DROPPING_CRATE)

    def droppingCrate(self):
        """Stops wheels, sends DROP state (4), waits for ESP to act."""
        if not self.phase_started:
            self.bot_state = 4 # Dropping
            self.send_bot_cmd('', 0)
            self.phase_started = True

        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9

        if elapsed > 10.0 or self.proxim_state_change == 0:
            self.get_logger().info(f"{self.bot_name}: Crate Detached. Returning to Dock.")
            self.proxim_state_change = -1
            self.enter_state(GlobalState.ORIENTING_TO_DOCK)

    def orientingToDock(self):
        if not self.phase_started:
            dx = self.DOCK_COORDS[0] - self.x_curr
            dy = self.DOCK_COORDS[1] - self.y_curr
            self.direction_to_proceed = math.atan2(dy, dx)
            self.get_logger().info(f"{self.direction_to_proceed}")
            
            target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0
            self.bot_state = 1 # Orienting
            target_angle = int(round(target_angle)) - 5

            self.send_bot_cmd('', target_angle)
            self.phase_started = True

        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0

        if abs(self.current_bot_pose.w - target_angle) <= self.angle_threshold or elapsed > 10.0:
            self.get_logger().info(f"{self.bot_name}Oriented to Dock. Moving to Dock.")
            self.enter_state(GlobalState.MOVING_TO_DOCK)

    def movingToDock(self):
        if not self.phase_started:
            goal_x = self.DOCK_COORDS[0]
            goal_y = self.DOCK_COORDS[1] 
            self.bot_state = 2

            dist = math.hypot(goal_x - self.x_curr, goal_y - self.y_curr)
            dist_int = int(round(dist)) + 100

            self.send_bot_cmd('', dist_int)
            self.phase_started = True

        goal_x = self.DOCK_COORDS[0] 
        goal_y = self.DOCK_COORDS[1]
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        dist = math.hypot(goal_x - self.x_curr, goal_y - self.y_curr)

        if dist <= self.position_threshold or elapsed > 20.0:
            self.enter_state(GlobalState.ORIENTING_AT_DOCK_FINAL) # Or switch to DOCKED if mission over

    def orientingAtDockFinal(self):
        if not self.phase_started:
            self.direction_to_proceed = 0.0
            target_angle = 90.0
            self.bot_state = 1

            target_angle = int(round(target_angle))
            self.send_bot_cmd('', target_angle)
            self.phase_started = True

        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        target_angle = -self.direction_to_proceed * 180.0 / math.pi + 180.0
        
        if abs(self.current_bot_pose.w - 90.0) < self.angle_threshold or elapsed > 10.0:
          self.bot_state = 0
          self.enter_state(GlobalState.DOCKED)

    def Docked(self):
        if not self.phase_started:
            self.send_bot_cmd('', 0)

            self.current_task = None
            self.task_requested = False
            self.target_crate_pose = None

            self.phase_started = True    
        self.get_logger().info(f"{self.bot_name}: Mission Complete. Docked.")

    def enter_state(self, new_state):
        self.current_phase = new_state
        self.phase_started = False
        self.state_start_time = self.get_clock().now()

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
        if self.current_phase == GlobalState.INIT:
            if self.current_task is None:
                if not self.task_requested:
                    self.request_task()
                    self.task_requested = True
                return
            
            if self.target_crate_pose is None:
                return

            self.enter_state(GlobalState.ORIENTING_AT_DOCK)
            return
        elif self.current_phase == GlobalState.ORIENTING_AT_DOCK:
            self.orientingAtDock()
        elif self.current_phase == GlobalState.MOVING_TO_CRATE:
            self.movingToCrate()
        elif self.current_phase == GlobalState.ORIENTING_AT_CRATE:
            self.orientingAtCrate()
        elif self.current_phase == GlobalState.MOVING_AT_CRATE:
            self.movingAtCrate()
        elif self.current_phase == GlobalState.PICKING_CRATE:
            self.pickingCrate()
        elif self.current_phase == GlobalState.ORIENTING_TO_DROP:
            self.orientingToDrop()
        elif self.current_phase == GlobalState.MOVING_TO_DROP:
            self.movingToDropLocation()
        elif self.current_phase == GlobalState.DROPPING_CRATE:
            self.droppingCrate()
        elif self.current_phase == GlobalState.ORIENTING_TO_DOCK:
            self.orientingToDock()
        elif self.current_phase == GlobalState.MOVING_TO_DOCK:
            self.movingToDock()
        elif self.current_phase == GlobalState.ORIENTING_AT_DOCK_FINAL:
            self.orientingAtDockFinal()
        elif self.current_phase == GlobalState.DOCKED:
            self.Docked()

    def publish_cmds(self, data):
        hw_msg = HardwareBotCmdArray()
        hw_cmd = HardwareBotCmd()
        hw_cmd.id = self.robot_id
        hw_cmd.state = self.bot_state
        hw_cmd.data = data

        hw_msg.cmds.append(hw_cmd)
        self.hardware_pub.publish(hw_msg)

def main(args=None):
    rclpy.init(args=args)
    controller = HolonomicFollower()
    rclpy.spin(controller)
    controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()