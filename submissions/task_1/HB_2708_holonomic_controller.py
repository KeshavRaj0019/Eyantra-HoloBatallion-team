#!/usr/bin/env python3

'''
This Python file runs a ROS 2 node of name holonomic_pid_controller which holds the position of a holonomic robot
and drives it through a series of predefined goals using PID controllers on [x, y, θ].

This node publishes and subscribes to the following topics:

        PUBLICATIONS                               SUBSCRIPTIONS
        /forward_velocity_controller/commands      /bot_pose

Instead of defining separate variables for each PID axis, lists/dictionaries are used.
For example: pid_params['x'], pid_params['y'], pid_params['theta'], etc.

Code modularity and clarity are maintained to make tuning and extension easier.
'''

# ---------------------- Import Required Libraries ----------------------------
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from hb_interfaces.msg import Pose2D, Poses2D
import numpy as np
import math


# ---------------------- PID Controller Class --------------------------------
class PID:
    def __init__(self, kp, ki, kd, max_out=1.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_out = max_out
        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, error, dt):
    #-----------------------------PID Compute Steps--------------------------------------------------------------
        # 1. Accumulate the error over time for the Integral term
        self.integral += error * dt

        # 2. Compute the change in error for the Derivative term
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0

        # 3. Calculate the PID output:
        output = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)

        # 4. Store the current error for use in the next iteration
        self.prev_error = error

        # 5. Limit (clip) the output between [-max_out, +max_out] to avoid unsafe velocities
        output = max(-self.max_out, min(self.max_out, output))
    #------------------------------------------------------------------------------------------------------------

        return output

    
    
    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0


# ---------------------- Main Node Class -------------------------------------
class HolonomicPIDController(Node):
    def __init__(self):
        super().__init__('holonomic_pid_controller')  # initializing ros node

        # ---------------- Robot Parameters ----------------
        # 1. Robot ID(s)
        # 2. Current pose of the robot:
        #    - Updated from the /bot_pose topic in the callback function.
        #    - Stores [x, y, θ] information for the active robot.
        # 3. Goal tracking index
        # 4. Timing information:
        #    - Used to calculate the time difference (dt) between control loop iterations.
        # 5. Threshold for goal completion:
        #    - Defines the acceptable error tolerance for x, y, and θ.
        #    - Example: if error < 5 units → goal considered reached.

        # ---------------- Goal Definitions ----------------
        self.robot_id = 9
        self.current_pose = None
        self.goal_index = 0
        self.last_time = self.get_clock().now()
        self.position_threshold = 20.0  # in mm
        self.angle_threshold = 10.0  # in degrees
        self.max_vel = 15.0  # Maximum wheel velocity (rad/s)
        self.alpha = 1
        # List of waypoints [(x, y, yaw_deg)]
        self.goals = [
            (820, 920, 0),
            (820, 1520, 0),
            (1620, 1520, 0),
            (1620, 920, 0),
            (820, 920, 0),
        ]

        #----------------DO NOT CHNAGE----------------------

        # ---------------- PID Parameters ----------------
        self.pid_params = {
            'x': {'kp': 0.015/(self.alpha**2), 'ki': 0.0005/self.alpha, 'kd': 0.001/self.alpha, 'max_out': self.max_vel},
            'y': {'kp': 0.015/(self.alpha**2), 'ki': 0.0005/self.alpha, 'kd': 0.001/self.alpha, 'max_out': self.max_vel},
            'w': {'kp': 0.0, 'ki': 0.00, 'kd': 0.0, 'max_out': self.max_vel * 2}
        }

        # Initialize PIDs
        self.pid_x = PID(**self.pid_params['x'])
        self.pid_y = PID(**self.pid_params['y'])
        self.pid_theta = PID(**self.pid_params['w'])

        # ---------------- ROS 2 Publishers & Subscribers ----------------
        
        # Write a subscriber for /bot_pose
        self.subscription = self.create_subscription(
            Poses2D, '/bot_pose', self.pose_cb, 10
        )
        self.subscription  # prevent unused variable warning
        

        self.publisher = self.create_publisher(
            Float64MultiArray, '/forward_velocity_controller/commands', 10
        )
        
        # ---------------- Timer for Control Loop ----------------
        self.timer = self.create_timer(0.03, self.control_cb)  # ~30ms = 33 Hz
        self.current_pose = None  # Current pose of the robot

        self.get_logger().info(f'Holonomic PID Controller started. Goals: {self.goals}')


    # ---------------- Subscriber Callback ----------------
    def pose_cb(self, msg):
        """
        Callback function for /bot_pose topic.
        This function is executed each time a message is received.

        Steps:
        1. Iterate through all poses in the incoming message.
        2.  Update self.current_pose with this robot’s pose.
        """
        for pose in msg.poses:
            if pose.id == self.robot_id:
                self.current_pose = pose
                break


    # ---------------- Control Loop ----------------
    def control_cb(self):

        """
        Control loop callback executed periodically by the ROS 2 timer.

        Main Steps:
        1. Check if the current pose is available; if not, exit.
        2. Compute the time difference (dt) since the last control cycle.
        3. Get the current robot pose (x, y, θ).
        4. If all goals are completed → stop the robot.
        5. Select the current goal (x, y, θ) from the goals list.
        6. Compute errors in x, y, and θ between current pose and goal.
        7. Use PID controllers to calculate required body velocities [vx, vy, ω].
        8. Convert body velocities into individual wheel velocities.
        9. Limit (clip) wheel velocities within safe bounds.
        10. Publish the wheel velocities to the motor controller.
        11. Check if the goal is reached:
              - If yes → update goal index, reset PIDs, and move to the next goal.
        """
        if self.current_pose is None:
            return
        # ---------------- Control Loop Steps ----------------

        # Time delta
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        if dt <= 0:
            return
        self.last_time = now

        # Current robot pose
        x_curr = self.current_pose.x
        y_curr = self.current_pose.y
        theta_curr = math.radians(self.current_pose.w)  # Convert to radians


        # If all goals are reached → stop
        if self.goal_index >= len(self.goals):
            self.publish_wheel_velocities([0.0, 0.0, 0.0])
            self.get_logger().info('All goals reached. Stopping the robot.')
            return

        # Current target goal
        x_goal, y_goal, theta_goal_deg = self.goals[self.goal_index]
        theta_goal = math.radians(theta_goal_deg)  # Convert to radians


        # Errors
        error_x = x_goal - x_curr
        error_y = y_goal - y_curr
        error_theta = theta_goal - theta_curr
        # Normalize angle error to [-π, π]
        error_theta = (error_theta + math.pi) % (2 * math.pi) - math.pi


        # PID outputs
        vx = -1*self.pid_x.compute(error_x, dt)  # Velocity in x (mm/s)
        vy = -1*self.pid_y.compute(error_y, dt)  # Velocity in y (mm
        omega = self.pid_theta.compute(error_theta, dt)  # Angular velocity (rad/s)


        # Convert to wheel velocities (custom equations)
        wheel_vel = [
            (vx - (math.sqrt(3) * vy) + (self.max_vel * omega)) / 3,  # Left wheel
            (vx + (math.sqrt(3) * vy) + (self.max_vel * omega)) / 3,  # Right wheel
            (-2 * vx + (self.max_vel * omega)) /3                    # Rear wheel
        ]


        # Publish wheel velocities
        self.publish_wheel_velocities(wheel_vel)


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
                self.publish_wheel_velocities([0.0, 0.0, 0.0])
                return




    # ---------------- Publisher ----------------
    def publish_wheel_velocities(self, wheel_vel):
        # Wheel velocity array (Float64MultiArray)
        # Order: [Left wheel speed, Right wheel speed, Rear wheel speed]
        msg = Float64MultiArray()
        msg.data = np.array(wheel_vel).tolist()
        self.publisher.publish(msg)


# ---------------------- Main Function -------------------------------------
def main(args=None):
    rclpy.init(args=args)
    controller = HolonomicPIDController()
    rclpy.spin(controller)
    controller.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()