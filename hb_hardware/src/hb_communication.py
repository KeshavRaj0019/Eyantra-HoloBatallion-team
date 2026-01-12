#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from hb_interfaces.msg import HardwareBotCmd, HardwareBotCmdArray
import paho.mqtt.client as mqtt
import numpy as np
import math

BROKER_IP = "10.181.98.78"  # your laptop IP
BOT_ID = "crystal"


class HolonomicCommunication(Node):
    def __init__(self):
        super().__init__('holonomic_communication_node')
        self.bot_commands_pub = self.create_subscription(HardwareBotCmdArray, "/hw_bot_cmd", self.bot_cmd_callback, 10)
        # # ROS Publisher (ESP → ROS)
        self.status_pub = self.create_publisher(String, f'/{BOT_ID}/status', 10)
        # # ROS Subscriber (ROS → ESP)
        # self.cmd_sub = self.create_subscription(String, f'/{BOT_ID}/cmd', self.cmd_callback, 10)

        # MQTT setup
        self.mqtt = mqtt.Client()
        self.mqtt.on_message = self.on_mqtt_msg
        self.mqtt.connect(BROKER_IP, 1883, 60)

        self.mqtt.subscribe(f'{BOT_ID}/status')
        self.mqtt.loop_start()

    # def cmd_callback(self, msg):
    #     self.mqtt.publish(
    #         f'{BOT_ID}/cmd',
    #         msg.data
    #     )

    def bot_cmd_callback(self, msg):
        for bot_cmd in msg.cmds:
            id = bot_cmd.id
            self.mqtt.publish(
                f'{BOT_ID}/cmd',
                f"{int(round(bot_cmd.m1))},{int(round(bot_cmd.m2))},{int(round(bot_cmd.m3))},{int(round(bot_cmd.state))}")
            # self.get_logger().info("Published successfully")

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