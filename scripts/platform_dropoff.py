#!/usr/bin/env python3
"""
Misja: odstawienie platformy na stacje, odbior ze stacji albo oba na zmiane.

  1. winda w gore (platforma podniesiona nad polki stacji)
  2. dokowanie do stacji (Nav2 DockRobot, staging -> wjazd przodem)
  3. winda w dol - rama platformy siada na polkach stacji
     Korekty toru tylko miedzy punktem kontrolnym (0.9 m) a lock_distance (0.5 m) przed stacja, dalej
     jazda na wprost bez skretow (straight_in); krzywo na granicy -> cofniecie i jeszcze raz.
  4. undock - wyjazd tylem do staging z opuszczona winda, platforma zostaje

Odbior (mission:=pickup): winda w dol -> dokowanie pod palete -> winda w gore -> wyjazd tylem z paleta.
Parametr mission: kroki po przecinku, np. dropoff | pickup | dropoff,pickup,dropoff.

Winda jak z pada: /lift_cmd (Int16, PWM), wysylane co 50 ms (plugin i lift_sim
zatrzymuja winde po 0.5 s bez komendy). Koniec ruchu: pozycja lift_joint
z /joint_states (sim) albo czas lift_time (prawdziwy robot - krancowki silownikow).

Uzycie (po launch_sim + nav_sim i ustawieniu pozycji AMCL):
    ros2 run my_bot platform_dropoff.py --ros-args -p use_sim_time:=true
    ros2 run my_bot platform_dropoff.py --ros-args -p skip_lift_up:=true   # winda juz w gorze
"""

import math
import time

import rclpy
import tf2_ros
from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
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
        # Kontrola pozycji z taga przed ruchem windy. Skosy stacji lapia 8 mm, ale blad kata tez zjada
        # zapas (kliny palety sa 0.15-0.16 m od srodka). Suma ponad align_max -> cofnij i dokuj jeszcze raz.
        self.declare_parameter('align_max', 0.006)       # m, 0 = bez kontroli
        self.declare_parameter('align_retries', 2)
        # Punkt kontrolny przed stacja (osobny dock na ten sam tag): dopiero gdy robot stoi tam prosto,
        # wjezdza miedzy slupki. Bez tego wjazd pod katem 8-10 st. zrzucal palete. '' = pomin.
        self.declare_parameter('pre_station', 'stacja_1_przed')
        self.declare_parameter('pre_type', 'platform_station_pre')
        self.declare_parameter('pre_distance', 1.43)     # m, os kol - tag w punkcie kontrolnym
        self.declare_parameter('pre_max_side', 0.030)    # m (reszte wyrownuje odcinek do lock_distance)
        self.declare_parameter('pre_max_angle', 1.5)     # st
        self.declare_parameter('pre_retries', 4)
        # Tag poza kadrem w staging (np. AMCL przesuniety w bok): obroty w miejscu [st] wzgledem
        # kierunku z chwili bledu, az tag sie pojawi. Pusta lista / 0 prob = od razu blad.
        self.declare_parameter('search_angles', [15.0, -15.0, 30.0, -30.0, 45.0, -45.0])
        self.declare_parameter('search_retries', 2)
        # Wjazd na wprost (zamiast docking_server, ktory skreca tym mocniej, im blizej celu)
        self.declare_parameter('straight_approach', True)
        # Dojazd: Nav2 tylko do staging, potem obrot w strone osi - prosto na os - obrot - prosto do stacji
        self.declare_parameter('station_pose', [1.855, 2.034, 3.14159])  # mapa: x, y, kat robota w stacji
        self.declare_parameter('staging_distance', 1.25)  # m przed stacja
        self.declare_parameter('axis_max_side', 0.020)    # m, mniejszy bok wyrownuje sam wjazd
        self.declare_parameter('lock_distance', 0.50)    # m przed stacja: od tad zadnych korekt toru
        self.declare_parameter('lock_max_side', 0.005)   # m, wiecej na granicy = cofnij i jeszcze raz
        self.declare_parameter('lock_max_angle', 1.2)    # st
        self.declare_parameter('approach_speed', 0.12)   # m/s
        self.declare_parameter('det_max_age', 0.5)       # s, starsze detekcje taga sa ignorowane
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('tag_distance', 0.53)     # m, os kol - tag przy idealnym zadokowaniu
        self.declare_parameter('camera_x', 0.265)        # m, obiektyw przed osia kol
        self.declare_parameter('measure_pause', 0.0)     # s postoju po zadokowaniu (testy: pomiar pozycji z gz)
        self.declare_parameter('mission', 'dropoff')  # kroki po przecinku: dropoff, pickup

        self.lift_pub = self.create_publisher(Int16, '/lift_cmd', 10)
        self.lift_pos = None
        self.det_stamp = None
        self.station_odom = None  # (x, y, kat) stacji w odom
        # twist_mux: wyzej niz nawigacja, nizej niz pad
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel_docking', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.nav_ac = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)

    def on_det(self, msg):
        # most taga potrafi powtarzac ostatnia pozycje z TF jeszcze ok. 10 s po zniknieciu taga -
        # 2027-01-01 robot pojechal przez to na slepo. Liczy sie tylko swieza i nowa detekcja.
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.now() - stamp > float(self.get_parameter('det_max_age').value) or stamp == self.det_stamp:
            return
        self.det_stamp = stamp
        self.last_det = msg

    def on_js(self, msg):
        if 'lift_joint' in msg.name:
            self.lift_pos = msg.position[msg.name.index('lift_joint')]

    def move_lift(self, up):
        pwm = int(self.get_parameter('lift_pwm').value) * (1 if up else -1)
        stroke = float(self.get_parameter('lift_stroke').value)
        t_max = float(self.get_parameter('lift_time').value)
        name = 'gore' if up else 'dol'
        self.get_logger().info(f'Winda w {name}')
        # czas z zegara wezla: w symulacji zwolnionej obciazeniem 6 s zegara sciennego to za malo
        now = lambda: self.get_clock().now().nanoseconds * 1e-9
        while now() <= 0.0:  # use_sim_time: poczekaj na /clock
            rclpy.spin_once(self, timeout_sec=0.05)
        t0 = now()
        done = False
        while now() - t0 < t_max:
            self.lift_pub.publish(Int16(data=pwm))
            rclpy.spin_once(self, timeout_sec=0.05)
            p = self.lift_pos
            if p is not None and ((up and p >= stroke - 0.0002) or (not up and p <= 0.0002)):
                done = True
                break
        self.lift_pub.publish(Int16(data=0))
        took = now() - t0
        end = time.monotonic() + float(self.get_parameter('settle').value)
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        pos = f'{self.lift_pos * 1000:.1f} mm' if self.lift_pos is not None else 'brak odczytu'
        self.get_logger().info(f'Winda w {name}: {took:.1f} s, pozycja {pos}')
        if self.lift_pos is not None and not done:
            self.get_logger().error('Winda nie dojechala do konca - przerywam (paleta zahaczylaby o polki)')
            return False
        return True

    def tag_pose(self, det):
        """Robot wzgledem stacji: (odleglosc tagu wzdluz osi, bok w lewo [m], kat [rad], + = skrecony w prawo)."""
        p, q = det.pose.position, det.pose.orientation
        # normalna taga (os Z w strone kamery) i pozycja kamery w ramce optycznej (z przod, x prawo)
        nx = 2.0 * (q.x * q.z + q.w * q.y)
        nz = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        yaw = math.atan2(nx, -nz)
        d = p.z + float(self.get_parameter('camera_x').value)  # tag przed osia kol
        c, s = math.cos(yaw), math.sin(yaw)
        return d * c - p.x * s, d * s + p.x * c, yaw

    # --- jazda na wprost ---------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom_pose(self, stamp=None, frame=None):
        odom, base = frame or self.get_parameter('odom_frame').value, self.get_parameter('base_frame').value
        for s in ((stamp,) if stamp is not None else ()) + (rclpy.time.Time(),):
            try:
                tr = self.tf_buffer.lookup_transform(odom, base, s).transform
            except tf2_ros.TransformException:
                continue
            q = tr.rotation
            return tr.translation.x, tr.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        return None

    def drive_cmd(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.get_parameter('base_frame').value
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.cmd_pub.publish(m)

    def stop(self):
        for _ in range(5):
            self.drive_cmd(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.02)

    def observe_station(self, det, gain):
        """Uaktualnia pozycje stacji w odom z jednej detekcji. gain 1 = nadpisz."""
        P = self.odom_pose(rclpy.time.Time.from_msg(det.header.stamp))
        if P is None:
            return
        dist, side, yaw = self.tag_pose(det)
        rem = dist - float(self.get_parameter('tag_distance').value)
        th = P[2] + yaw
        c, s = math.cos(th), math.sin(th)
        new = (P[0] + rem * c + side * s, P[1] + rem * s - side * c, th)
        old = self.station_odom
        if old is None or gain >= 1.0:
            self.station_odom = new
            return
        dth = math.atan2(math.sin(new[2] - old[2]), math.cos(new[2] - old[2]))
        self.station_odom = (old[0] + gain * (new[0] - old[0]), old[1] + gain * (new[1] - old[1]), old[2] + gain * dth)

    def in_station(self):
        """(ile brakuje do konca, bok w lewo, kat w lewo) robota wzgledem stacji z odometrii."""
        P, S = self.odom_pose(), self.station_odom
        if P is None or S is None:
            return None
        c, s = math.cos(S[2]), math.sin(S[2])
        dx, dy = P[0] - S[0], P[1] - S[1]
        return -(dx * c + dy * s), -dx * s + dy * c, math.atan2(math.sin(P[2] - S[2]), math.cos(P[2] - S[2]))

    def drive_line(self, goal, steer):
        """Jazda wzdluz osi stacji, az do konca zostanie goal [m]. steer: korekty toru przed lock_distance.

        Zwraca 'ok', 'krzywo' (stoi na granicy lock_distance) albo 'blad'.
        """
        lock = float(self.get_parameter('lock_distance').value)
        vmax = float(self.get_parameter('approach_speed').value)
        side_max = float(self.get_parameter('lock_max_side').value)
        ang_max = math.radians(float(self.get_parameter('lock_max_angle').value))
        locked = not steer
        v = 0.0
        t_last = t_det = t_move = self.now()
        e = self.in_station()
        if e is None:
            self.get_logger().error('Brak TF odom - nie jade')
            return 'blad'
        back = e[0] < goal
        ref = e[0]
        prev = self.odom_pose()
        path, path_max = 0.0, abs(e[0] - goal) + 0.15  # twardy limit drogi
        self.last_det = None
        try:
            while True:
                rclpy.spin_once(self, timeout_sec=0.01)
                if self.last_det is not None:
                    if not locked:  # po zablokowaniu toru tag juz nie przesuwa celu w bok
                        self.observe_station(self.last_det, 0.15)
                    self.last_det, t_det = None, self.now()
                t = self.now()
                if t - t_last < 0.04:
                    continue
                dt, t_last = min(t - t_last, 0.2), t
                e = self.in_station()
                P = self.odom_pose()
                path += math.hypot(P[0] - prev[0], P[1] - prev[1])
                prev = P
                if path > path_max:
                    self.get_logger().error(f'Przejechane {path * 100:.0f} cm, a powinno byc mniej - przerywam')
                    return 'blad'
                left = (goal - e[0]) if back else (e[0] - goal)
                if left <= 0.002:
                    return 'ok'
                if abs(e[0] - ref) > 0.005:
                    ref, t_move = e[0], t
                if t - t_move > 3.0:
                    self.get_logger().error(f'Robot stoi mimo komendy, {left * 100:.0f} cm przed celem - przerywam')
                    return 'blad'
                if not locked:
                    if t - t_det > 1.0:
                        self.get_logger().error('Zgubiony tag w czasie wjazdu - przerywam')
                        return 'blad'
                    if e[0] <= lock:
                        ok = abs(e[1]) <= side_max and abs(e[2]) <= ang_max
                        self.get_logger().info(
                            f'Tor zablokowany {e[0] * 100:.0f} cm przed stacja: bok {e[1] * 1000:+.1f} mm, '
                            f'kat {math.degrees(e[2]):+.1f} st -> {"prosto" if ok else "cofam"}')
                        if not ok:
                            return 'krzywo'
                        locked = True
                want = 0.0
                if not locked:  # powrot na os, a tuz przed granica juz tylko rownanie kata
                    fade = min(1.0, max(0.0, (e[0] - lock) / 0.10))
                    want = max(-0.10, min(0.10, -5.0 * e[1])) * fade
                w = max(-0.25, min(0.25, 2.0 * (want - e[2])))
                v = min(vmax, v + 0.25 * dt, max(0.02, math.sqrt(2 * 0.08 * left)))
                self.drive_cmd(-v if back else v, w)
        finally:
            self.stop()

    def turn(self, angle):
        """Jeden dokladny obrot w miejscu o angle [rad] z odometrii (akcja spin przestrzeliwala o 2-6 st.)."""
        P = self.odom_pose()
        if P is None:
            return False
        target, w, t_last = P[2] + angle, 0.0, self.now()
        t_end, settled = t_last + 10.0, 0
        try:
            while self.now() < t_end:
                rclpy.spin_once(self, timeout_sec=0.01)
                t = self.now()
                if t - t_last < 0.04:
                    continue
                dt, t_last = min(t - t_last, 0.2), t
                err = math.atan2(math.sin(target - self.odom_pose()[2]), math.cos(target - self.odom_pose()[2]))
                settled = settled + 1 if abs(err) < math.radians(0.4) else 0
                if settled >= 5:
                    return True
                want = math.copysign(min(0.4, max(0.06, 1.5 * abs(err))), err) if not settled else 0.0
                w += max(-0.8 * dt, min(0.8 * dt, want - w))
                self.drive_cmd(0.0, w)
        finally:
            self.stop()
        return False

    def observe_standing(self):
        """Pozycja stacji z taga usredniona na postoju."""
        self.station_odom = None
        n, end = 0, time.monotonic() + 4.0
        while n < 15 and time.monotonic() < end:
            self.last_det = None
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.last_det is not None:
                n += 1
                self.observe_station(self.last_det, 1.0 / n)
        return n >= 5 and self.station_odom is not None

    def go_staging(self):
        x, y, a = self.get_parameter('station_pose').value
        d = float(self.get_parameter('staging_distance').value)
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x, g.pose.pose.position.y = x - d * math.cos(a), y - d * math.sin(a)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        if not self.nav_ac.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Brak serwera navigate_to_pose')
            return False
        t0 = time.monotonic()
        handle = self.wait_future(self.nav_ac.send_goal_async(g), 10.0)
        if handle is None or not handle.accepted:
            self.get_logger().error('Nawigacja do stacji: cel odrzucony')
            return False
        fut = handle.get_result_async()
        self.last_det = None
        gx, gy, best = g.pose.pose.position.x, g.pose.pose.position.y, math.inf
        while rclpy.ok() and not fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            # Nav2 potrafi minac cel o > 10 cm i zawracac lukiem. Przejmujemy jazde, gdy tag jest widoczny
            # i robot stoi przed stacja, albo gdy robot wlasnie minal cel na mapie (tag moze byc poza kadrem).
            why = None
            if self.last_det is not None:
                self.observe_station(self.last_det, 1.0)
                self.last_det = None
                e = self.in_station()
                if e and 1.0 < e[0] <= d + 0.05 and abs(e[1]) < 0.20 and abs(e[2]) < math.radians(30.0):
                    why = 'tag widoczny'
            M = self.odom_pose(frame='map')
            if why is None and M is not None:
                dist = math.hypot(M[0] - gx, M[1] - gy)
                best = min(best, dist)
                if best < 0.25 and dist > best + 0.03:
                    why = 'cel miniety'
            if why is None:
                continue
            self.wait_future(handle.cancel_goal_async(), 3.0)
            self.wait_future(fut, 5.0)
            if not fut.done():
                self.get_logger().error('Nawigacja nie daje sie przerwac')
                return False
            self.stop()
            self.get_logger().info(f'Przed stacja, {why} - przejmuje jazde po {time.monotonic() - t0:.1f} s')
            if why == 'cel miniety':
                M = self.odom_pose(frame='map')
                return M is not None and self.turn(math.atan2(math.sin(a - M[2]), math.cos(a - M[2])))
            return True
        ok = fut.done() and fut.result().status == 4  # STATUS_SUCCEEDED
        self.get_logger().info(f'Nawigacja przed stacje: {"OK" if ok else "BLAD"} w {time.monotonic() - t0:.1f} s')
        return ok

    def in_zone(self):
        e = self.in_station()
        return e is not None and 0.75 < e[0] < 2.0 and abs(e[1]) < 0.35

    def get_on_axis(self):
        """Ustawia robota na osi stacji, przodem do niej: najwyzej obrot - prosto - obrot."""
        pre = float(self.get_parameter('pre_distance').value) - float(self.get_parameter('tag_distance').value)
        staging = float(self.get_parameter('staging_distance').value)
        side_max = float(self.get_parameter('axis_max_side').value)
        # juz przed stacja (np. po wyjezdzie na wprost)? wtedy bez nawigacji
        if not (self.sees_tag() and self.observe_standing() and self.in_zone()):
            if not self.go_staging() and not self.go_staging():  # jedna ponowna proba
                return False
            for k in range(int(self.get_parameter('search_retries').value) + 1):
                if self.observe_standing() and self.in_zone():
                    break
                if k == int(self.get_parameter('search_retries').value) or not self.find_tag():
                    self.get_logger().error('Nie widac stacji ze staging')
                    return False
        for _ in range(4):
            e = self.in_station()
            self.get_logger().info(f'Przed stacja: {e[0] * 100:.0f} cm, bok {e[1] * 1000:+.0f} mm, kat {math.degrees(e[2]):+.1f} st')
            if abs(e[1]) <= side_max:
                if abs(e[2]) > math.radians(1.5) and not self.turn(-e[2]):
                    return False
                return True
            run = e[0] - pre
            bearing = math.atan2(-e[1], run) if run > 0.02 else math.pi
            if abs(bearing) > math.radians(40.0):  # za blisko na lagodny skos: prosto do tylu
                if not self.turn(-e[2]) or self.drive_line(staging + 0.10, steer=False) != 'ok':
                    return False
            else:
                S = self.station_odom
                if not self.turn(bearing - e[2]):
                    return False
                # jazda na wprost do punktu na osi: ten sam sterownik, cel = punkt kontrolny pod katem bearing
                c, s = math.cos(S[2]), math.sin(S[2])
                self.station_odom = (S[0] - pre * c, S[1] - pre * s, S[2] + bearing)
                res = self.drive_line(0.0, steer=False)
                self.station_odom = S
                if res != 'ok' or not self.turn(-self.in_station()[2]):
                    return False
            if not self.observe_standing():
                self.get_logger().error('Zgubiony tag przed stacja')
                return False
        self.get_logger().error('Nie udalo sie stanac na osi stacji')
        return False

    def straight_in(self):
        """Z punktu kontrolnego na wprost do stacji."""
        pre = float(self.get_parameter('pre_distance').value) - float(self.get_parameter('tag_distance').value)
        for k in range(int(self.get_parameter('align_retries').value) + 1):
            if not self.observe_standing():
                self.get_logger().error('Brak taga przed wjazdem')
                return False
            e = self.in_station()
            if e is None or not 0.75 < e[0] < 1.6 or abs(e[1]) > 0.04 or abs(e[2]) > 0.10:
                self.get_logger().error(f'Robot nie stoi na osi stacji {e} - nie wjezdzam')
                return False
            res = self.drive_line(0.0, steer=True)
            if res == 'ok':
                return True
            if res == 'blad' or self.drive_line(pre, steer=False) != 'ok':
                return False
        self.get_logger().error('Nie udalo sie wjechac prosto')
        return False

    def leave(self, dock_type):
        """Wyjazd ze stacji: na wprost do punktu kontrolnego (albo undock Nav2)."""
        if not self.get_parameter('straight_approach').value:
            return self.undock(dock_type)
        pre = float(self.get_parameter('pre_distance').value) - float(self.get_parameter('tag_distance').value)
        if self.station_odom is None or self.drive_line(pre, steer=False) != 'ok':
            return False
        self.get_logger().info('Wyjazd na wprost')
        return True

    def alignment(self, distance, samples=15, timeout=3.0):
        """Blad pozycji robota wzgledem stacji z taga: (przod, bok [m], kat [rad]) albo None."""
        got = []
        end = time.monotonic() + timeout
        while len(got) < samples and time.monotonic() < end:
            self.last_det = None
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.last_det is None:
                continue
            got.append(self.tag_pose(self.last_det))
        if len(got) < 3:
            return None
        got = [sorted(v)[len(v) // 2] for v in zip(*got)]  # mediana
        return got[0] - distance, got[1], got[2]

    def sees_tag(self, timeout=1.5, samples=3):
        n = 0
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.last_det = None
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.last_det is not None:
                n += 1
                if n >= samples:
                    return True
        return False

    def find_tag(self):
        """Szuka taga obrotami w miejscu i ustawia go na srodku kadru. Wolac tylko przed stacja, nie w niej."""
        heading = 0.0
        for a in [0.0] + [math.radians(float(x)) for x in self.get_parameter('search_angles').value]:
            if abs(a - heading) > 1e-3:
                self.get_logger().info(f'Szukam taga: obrot do {math.degrees(a):+.0f} st')
                self.turn(a - heading)
                heading = a
            if self.sees_tag():
                p = self.last_det.pose.position
                off = math.atan2(p.x, p.z)  # > 0: tag po prawej -> obrot w prawo (-)
                self.get_logger().info(f'Tag widoczny, {math.degrees(off):+.1f} st od srodka kadru')
                if abs(off) > math.radians(6.0):
                    self.turn(-off)
                return True
        self.get_logger().error('Nie znalazlem taga')
        return False

    def pre_dock(self):
        """Ustawienie na tag przed stacja; krzywo -> cofnij do staging i jeszcze raz."""
        name = self.get_parameter('pre_station').value
        if not name:
            return True
        side = float(self.get_parameter('pre_max_side').value)
        angle = float(self.get_parameter('pre_max_angle').value)
        retries = int(self.get_parameter('pre_retries').value)
        for k in range(retries + 1):
            ok = self.dock(name, navigate=k == 0)
            for _ in range(int(self.get_parameter('search_retries').value)):
                if ok or not self.find_tag():
                    break
                ok = self.dock(name, navigate=False)
            if not ok:
                return False
            e = self.alignment(float(self.get_parameter('pre_distance').value))
            if e is None:
                self.get_logger().error('Brak detekcji taga w punkcie kontrolnym')
                return False
            # cofanie na wprost zachowuje kat, wiec skos poprawiamy obrotem w miejscu
            for _ in range(3):
                if abs(math.degrees(e[2])) <= angle:
                    break
                self.get_logger().info(f'Punkt kontrolny: kat {math.degrees(e[2]):+.1f} st - obrot')
                # e[2] > 0: robot skrecony w prawo wzgledem osi stacji -> obrot w lewo (+)
                self.turn(e[2])
                e = self.alignment(float(self.get_parameter('pre_distance').value)) or e
            ok = abs(e[1]) <= side and abs(math.degrees(e[2])) <= angle
            self.get_logger().info(
                f'Punkt kontrolny: bok {e[1] * 1000:+.1f} mm, kat {math.degrees(e[2]):+.1f} st -> '
                f'{"wjazd" if ok else "poprawka"}')
            if ok:
                return True
            if k < retries and not self.undock(self.get_parameter('pre_type').value):
                return False
        self.get_logger().error('Nie udalo sie ustawic prosto przed stacja - nie wjezdzam')
        return False

    def dock_aligned(self, station, dock_type):
        limit = float(self.get_parameter('align_max').value)
        retries = int(self.get_parameter('align_retries').value)
        for k in range(retries + 1):
            straight = self.get_parameter('straight_approach').value
            if not (self.get_on_axis() if straight else self.pre_dock()):
                return False
            if straight:
                if not self.straight_in():
                    return False
            elif not self.dock(station, navigate=not self.get_parameter('pre_station').value):
                return False
            if limit <= 0.0:
                return True
            e = self.alignment(float(self.get_parameter('tag_distance').value))
            if e is None:
                self.get_logger().error('Brak detekcji taga po dokowaniu - nie ruszam winda')
                return False
            use = max(abs(e[0]) + 0.16 * abs(e[2]), abs(e[1]) + 0.15 * abs(e[2]))
            self.get_logger().info(
                f'Pozycja z taga: przod {e[0] * 1000:+.1f} mm, bok {e[1] * 1000:+.1f} mm, '
                f'kat {math.degrees(e[2]):+.1f} st -> {use * 1000:.1f} z {limit * 1000:.1f} mm')
            stop = time.monotonic() + float(self.get_parameter('measure_pause').value)
            while time.monotonic() < stop:  # spin, nie sleep: zegar symulacji musi isc dalej
                rclpy.spin_once(self, timeout_sec=0.05)
            if use <= limit:
                return True
            if k < retries:
                self.get_logger().warn('Za duzy blad pozycji - cofam i dokuje jeszcze raz')
                if not self.leave(dock_type):
                    return False
        self.get_logger().error('Pozycja nadal poza tolerancja - nie ruszam winda')
        return False

    def run(self):
        station = self.get_parameter('station').value
        tag = self.get_parameter('station_tag').value
        dock_type = self.get_parameter('station_type').value

        for c in (self.dock_ac, self.undock_ac):
            if not c.wait_for_server(timeout_sec=10.0):
                self.get_logger().error('Brak docking_server (dock_robot/undock_robot)')
                return False

        steps = [m.strip() for m in self.get_parameter('mission').value.split(',') if m.strip()]
        if not steps or any(m not in ('dropoff', 'pickup') for m in steps):
            self.get_logger().error(f'Zly parametr mission: {steps}')
            return False
        for k, step in enumerate(steps):
            drop = step == 'dropoff'
            # przed wjazdem: z paleta winda w gorze, po palete - w dole
            if not (drop and k == 0 and self.get_parameter('skip_lift_up').value):
                if not self.move_lift(up=drop):
                    return False
            if not self.set_tag(tag) or not self.dock_aligned(station, dock_type):
                return False
            if not self.move_lift(up=not drop):
                return False
            if not self.leave(dock_type):
                return False
            self.get_logger().info('Platforma odstawiona na stacje' if drop else 'Platforma odebrana ze stacji')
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
