#!/usr/bin/env python3
"""Symulacja windy: /lift_cmd (Int16 PWM -255..255, jak w pluginie diffdrive_arduino)
-> predkosc jointa lift_joint przez kontroler lift_cont (JointGroupVelocityController).

Predkosc = pwm / 255 * max_speed. Jak w pluginie: brak /lift_cmd dluzej niz 0.5 s = stop.
Krancowki (jak wewnetrzne krancowki silownikow) pilnuje ten wezel na podstawie
/joint_states - limit jointa w URDF jest szerszy, bo DART zakleszcza joint
sterowany predkoscia, gdy ten stoi na limicie.
"""

import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int16, Float64MultiArray


class LiftSim(Node):
    def __init__(self):
        super().__init__('lift_sim')
        self.declare_parameter('max_speed', 0.008)  # m/s przy PWM 255
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('min_pos', 0.0)
        self.declare_parameter('max_pos', 0.030)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.min_pos = float(self.get_parameter('min_pos').value)
        self.max_pos = float(self.get_parameter('max_pos').value)
        self.pos = None

        self.pwm = 0
        self.last_rx = 0.0
        self.pub = self.create_publisher(Float64MultiArray, '/lift_cont/commands', 10)
        self.create_subscription(Int16, '/lift_cmd', self.cmd_cb, 10)
        self.create_subscription(JointState, '/joint_states', self.js_cb, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'Winda (sim): {self.max_speed * 1000:.1f} mm/s przy PWM 255.')

    def cmd_cb(self, msg):
        self.pwm = max(-255, min(255, int(msg.data)))
        self.last_rx = time.monotonic()

    def js_cb(self, msg):
        if 'lift_joint' in msg.name:
            self.pos = msg.position[msg.name.index('lift_joint')]

    def tick(self):
        pwm = self.pwm
        if time.monotonic() - self.last_rx > self.cmd_timeout:
            pwm = 0
        if self.pos is None:
            pwm = 0
        elif pwm > 0 and self.pos >= self.max_pos:
            pwm = 0
        elif pwm < 0 and self.pos <= self.min_pos:
            pwm = 0
        self.pub.publish(Float64MultiArray(data=[pwm / 255.0 * self.max_speed]))


def main():
    rclpy.init()
    node = LiftSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
