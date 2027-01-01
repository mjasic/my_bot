#!/usr/bin/env python3
"""
Misja: dokuj kolejno do kilku dockow (dock -> undock -> nastepny dock).

Przed kazdym dokowaniem przelacza tag_frame w detected_dock_pose_publisher,
bo SimpleChargingDock (Jazzy) slucha jednego topiku detected_dock_pose dla
wszystkich dockow.

Uzycie (po uruchomieniu sim/robota + Nav2 i ustawieniu pozycji AMCL):
    ros2 run my_bot dock_tour.py
    ros2 run my_bot dock_tour.py --ros-args -p start_docked:=true   # robot stoi w docku
    ros2 run my_bot dock_tour.py --ros-args -p docks:="['home_dock','stacja_1']" \
        -p tags:="['dock_tag','dock_tag_1']" -p types:="['simple_charging_dock','platform_station']" \
        -p loops:=2 -p pause:=3.0
"""

import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParameters
from nav2_msgs.action import DockRobot, UndockRobot
from geometry_msgs.msg import PoseStamped


class DockTour(Node):
    def __init__(self):
        super().__init__('dock_tour')
        self.declare_parameter('docks', ['home_dock', 'stacja_1'])
        self.declare_parameter('tags', ['dock_tag', 'dock_tag_1'])
        # typ (plugin) kazdego docka - potrzebny do undocku
        self.declare_parameter('types', ['simple_charging_dock', 'platform_station'])
        self.declare_parameter('loops', 1)
        self.declare_parameter('pause', 2.0)  # postoj w docku [s]
        self.declare_parameter('bridge_node', 'detected_dock_pose_publisher')
        # true = robot stoi w docku na starcie: najpierw undock (cofniecie do staging),
        # inaczej przy jezdzie tylko przodem nie ma miejsca na zawrocenie przy scianie
        self.declare_parameter('start_docked', False)

        self.dock_ac = ActionClient(self, DockRobot, 'dock_robot')
        self.undock_ac = ActionClient(self, UndockRobot, 'undock_robot')
        bridge = self.get_parameter('bridge_node').value
        self.param_cli = self.create_client(SetParameters, f'/{bridge}/set_parameters')
        self.last_det = None
        self.create_subscription(PoseStamped, 'detected_dock_pose', self.on_det, 10)

    def on_det(self, msg):
        self.last_det = msg

    def report_tag(self):
        """Pozycja taga w ramce optycznej kamery po zadokowaniu (z = przod, x = prawo)."""
        self.last_det = None
        end = time.monotonic() + 1.0
        while self.last_det is None and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.last_det is None:
            self.get_logger().warn('Brak swiezej detekcji taga po dokowaniu')
            return
        p = self.last_det.pose.position
        self.get_logger().info(f'Tag wzgledem kamery: przod {p.z * 100:.1f} cm, bok {p.x * 100:+.1f} cm')

    # --- pomocnicze -------------------------------------------------------
    def wait_future(self, fut, timeout=None):
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def run_action(self, client, goal, name):
        handle = self.wait_future(client.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            self.get_logger().error(f'{name}: cel odrzucony')
            return None
        res = self.wait_future(handle.get_result_async())
        return res.result if res else None

    def set_tag(self, tag):
        if not self.param_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Brak serwisu set_parameters mostu taga')
            return False
        req = SetParameters.Request()
        req.parameters = [Parameter('tag_frame', Parameter.Type.STRING, tag).to_parameter_msg()]
        res = self.wait_future(self.param_cli.call_async(req), 5.0)
        ok = res is not None and res.results[0].successful
        self.get_logger().info(f'tag_frame -> {tag}: {"OK" if ok else "BLAD"}')
        return ok

    def dock(self, dock_id, navigate=True):
        g = DockRobot.Goal()
        g.use_dock_id = True
        g.dock_id = dock_id
        g.navigate_to_staging_pose = navigate
        t0 = time.monotonic()
        r = self.run_action(self.dock_ac, g, f'dock {dock_id}')
        dt = time.monotonic() - t0
        if r and r.success:
            self.get_logger().info(f'Zadokowano do {dock_id} w {dt:.1f} s (retries {r.num_retries})')
            return True
        self.get_logger().error(
            f'Dokowanie do {dock_id} nieudane: kod {r.error_code if r else "?"} '
            f'{r.error_msg if r else ""}')
        return False

    def undock(self, dock_type='simple_charging_dock'):
        g = UndockRobot.Goal()
        g.dock_type = dock_type
        g.max_undocking_time = 30.0
        r = self.run_action(self.undock_ac, g, 'undock')
        if r and r.success:
            self.get_logger().info('Oddokowano')
            return True
        self.get_logger().error(f'Undock nieudany: kod {r.error_code if r else "?"}')
        return False

    # --- misja ------------------------------------------------------------
    def run(self):
        docks = list(self.get_parameter('docks').value)
        tags = list(self.get_parameter('tags').value)
        types = list(self.get_parameter('types').value)
        loops = self.get_parameter('loops').value
        pause = self.get_parameter('pause').value
        if not (len(docks) == len(tags) == len(types)):
            self.get_logger().error('docks, tags i types musza miec te sama dlugosc')
            return False

        for c in (self.dock_ac, self.undock_ac):
            if not c.wait_for_server(timeout_sec=10.0):
                self.get_logger().error('Brak docking_server (dock_robot/undock_robot)')
                return False

        docked = self.get_parameter('start_docked').value
        last_type = types[-1]  # start_docked: robot stoi w ostatnim docku z listy
        for lap in range(loops):
            for dock_id, tag, dock_type in zip(docks, tags, types):
                if docked:
                    if not self.undock(last_type):
                        return False
                    docked = False
                self.get_logger().info(f'[okrazenie {lap + 1}/{loops}] -> {dock_id} ({tag})')
                if not self.set_tag(tag) or not self.dock(dock_id):
                    return False
                docked = True
                last_type = dock_type
                self.report_tag()
                time.sleep(pause)
        self.get_logger().info('Misja zakonczona')
        return True


def main():
    rclpy.init()
    node = DockTour()
    try:
        ok = node.run()
    except KeyboardInterrupt:
        ok = False
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
