#!/usr/bin/env python3
"""
Misja: odstawienie platformy na stacje.

  1. winda w gore (platforma podniesiona nad polki stacji)
  2. dokowanie do stacji (Nav2 DockRobot, staging -> wjazd przodem)
  3. winda w dol - rama platformy siada na polkach stacji
  4. undock - wyjazd tylem do staging z opuszczona winda, platforma zostaje

Winda jak z pada: /lift_cmd (Int16, PWM), wysylane co 50 ms (plugin i lift_sim
zatrzymuja winde po 0.5 s bez komendy). Koniec ruchu: pozycja lift_joint
z /joint_states (sim) albo czas lift_time (prawdziwy robot - krancowki silownikow).

Uzycie (po launch_sim + nav_sim i ustawieniu pozycji AMCL):
    ros2 run my_bot platform_dropoff.py --ros-args -p use_sim_time:=true
    ros2 run my_bot platform_dropoff.py --ros-args -p skip_lift_up:=true   # winda juz w gorze
"""

import time

import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Int16

from dock_tour import DockTour


class PlatformDropoff(DockTour):
    def __init__(self):
        super().__init__()
        self.declare_parameter('station', 'stacja_1')
        self.declare_parameter('station_tag', 'dock_tag_1')
        self.declare_parameter('station_type', 'platform_station')
        self.declare_parameter('lift_pwm', 255)
        self.declare_parameter('lift_stroke', 0.030)  # m
        self.declare_parameter('lift_time', 6.0)      # s, maks. czas ruchu windy
        self.declare_parameter('settle', 1.0)         # s postoju po ruchu windy
        self.declare_parameter('skip_lift_up', False)

        self.lift_pub = self.create_publisher(Int16, '/lift_cmd', 10)
        self.lift_pos = None
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)

    def on_js(self, msg):
        if 'lift_joint' in msg.name:
            self.lift_pos = msg.position[msg.name.index('lift_joint')]

    def move_lift(self, up):
        pwm = int(self.get_parameter('lift_pwm').value) * (1 if up else -1)
        stroke = float(self.get_parameter('lift_stroke').value)
        t_max = float(self.get_parameter('lift_time').value)
        name = 'gore' if up else 'dol'
        self.get_logger().info(f'Winda w {name}')
        t0 = time.monotonic()
        while time.monotonic() - t0 < t_max:
            self.lift_pub.publish(Int16(data=pwm))
            rclpy.spin_once(self, timeout_sec=0.05)
            p = self.lift_pos
            if p is not None and ((up and p >= stroke - 0.001) or (not up and p <= 0.001)):
                break
        self.lift_pub.publish(Int16(data=0))
        end = time.monotonic() + float(self.get_parameter('settle').value)
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        pos = f'{self.lift_pos * 1000:.1f} mm' if self.lift_pos is not None else 'brak odczytu'
        self.get_logger().info(f'Winda w {name}: {time.monotonic() - t0:.1f} s, pozycja {pos}')
        return True

    def run(self):
        station = self.get_parameter('station').value
        tag = self.get_parameter('station_tag').value
        dock_type = self.get_parameter('station_type').value

        for c in (self.dock_ac, self.undock_ac):
            if not c.wait_for_server(timeout_sec=10.0):
                self.get_logger().error('Brak docking_server (dock_robot/undock_robot)')
                return False

        if not self.get_parameter('skip_lift_up').value:
            self.move_lift(up=True)
        if not self.set_tag(tag) or not self.dock(station):
            return False
        self.report_tag()
        self.move_lift(up=False)
        if not self.undock(dock_type):
            return False
        self.get_logger().info('Platforma odstawiona na stacje')
        return True


def main():
    rclpy.init()
    node = PlatformDropoff()
    try:
        ok = node.run()
    except KeyboardInterrupt:
        ok = False
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
