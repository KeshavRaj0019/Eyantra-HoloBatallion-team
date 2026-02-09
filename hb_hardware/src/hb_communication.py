#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from hb_interfaces.msg import HardwareBotCmd, HardwareBotCmdArray
from hb_interfaces.srv import HWBotCmd
import paho.mqtt.client as mqtt
import numpy as np
import math

# BROKER_IP = "10.113.234.78"  # your laptop IP
BROKER_IP = "10.224.25.78"  # your laptop IP

class HolonomicCommunication(Node):
    def __init__(self):
        super().__init__('holonomic_communication_node')

        self.declare_parameter('bot_name', 'crystal')
        self.bot_name = self.get_parameter('bot_name').get_parameter_value().string_value
        self.get_logger().info(f"Starting communication node for bot_name: {self.bot_name}")

        # # ROS Subscriber (ROS → ESP)
        # self.bot_commands_pub = self.create_subscription(HardwareBotCmdArray, "/hw_bot_cmd", self.bot_cmd_callback, 10)
        # # ROS Subscriber (ROS → ESP)
        # self.cmd_sub = self.create_subscription(String, f'/{bot_name}/cmd', self.cmd_callback, 10)
        # ROS Subscriber (ROS -> ESP)
        self.cmd_srv = self.create_service(HWBotCmd, "cmd", self.bot_cmd_srv_callback)
        # # ROS Publisher (ESP → ROS)
        self.status_pub = self.create_publisher(String, 'status', 10)

        self.last_cmd = ''

        # MQTT setup
        self.mqtt = mqtt.Client()
        self.mqtt.on_message = self.on_mqtt_msg
        self.mqtt.connect(BROKER_IP, 1883, 60)

        self.mqtt.subscribe(f'{self.bot_name}/status')
        self.mqtt.loop_start()

    # def cmd_callback(self, msg):
    #     self.mqtt.publish(
    #         f'{bot_name}/cmd',
    #         msg.data
    #     )

    def bot_cmd_callback(self, msg):
        for bot_cmd in msg.cmds:
            if bot_cmd.data == self.last_sent_cmd.data & bot_cmd.state == self.last_sent_cmd.state:
                pass
            else:
                id = bot_cmd.id
                self.mqtt.publish(
                    f'{self.bot_name}/cmd',
                    f"{int(round(bot_cmd.data))},{int(round(bot_cmd.state))}")
            # self.get_logger().info("Published successfully")

    def bot_cmd_srv_callback(self, request: HWBotCmd.Request, response: HWBotCmd.Response):
        id = request.id
        state = request.state
        command = request.command
        value = request.value
        if value < 0:
            value = 0
        str_to_send = f"{state},{value}"
        if self.last_cmd == str_to_send:
            response.success == False
        else:
            self.get_logger().info(f'Sent command to ESP: {str_to_send}')
            self.mqtt.publish(f"{self.bot_name}/cmd", str_to_send, qos=1)
            self.last_cmd = str_to_send
            response.success = True
        return response

    def on_mqtt_msg(self, client, userdata, msg):
        ros_msg = String()
        ros_msg.data = msg.payload.decode()
        self.status_pub.publish(ros_msg)


# ---------------------- Main Function -------------------------------------
def main(args=None):
    rclpy.init(args=args)
    controller = HolonomicCommunication()
    rclpy.spin(controller)
    controller.destroy_node()
    rclpy.shutdown()



if __name__ == '__main__':
    main()