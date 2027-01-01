#!/usr/bin/env python3
"""
Nasłuchuje transformacji TF od ramki optycznej kamery do ramki AprilTaga
(dock_tag) i republikuje ją jako geometry_msgs/PoseStamped na topiku
'detected_dock_pose', którego oczekuje wtyczka SimpleChargingDock w
docking_server (Nav2). apriltag_ros publikuje tylko /tf i /detections,
NIE publikuje bezpośrednio na detected_dock_pose - stąd ten most.
"""

import math

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo
from rcl_interfaces.msg import SetParametersResult
import tf2_ros
from tf2_ros import TransformException


def quat_angle_diff(q1, q2):
    """Kąt (w radianach) między dwoma kwaternionami, przez iloczyn skalarny."""
    dot = q1.x * q2.x + q1.y * q2.y + q1.z * q2.z + q1.w * q2.w
    dot = max(-1.0, min(1.0, abs(dot)))  # abs() bo q i -q to ta sama orientacja
    return 2.0 * math.acos(dot)


class DetectedDockPosePublisher(Node):
    def __init__(self):
        super().__init__('detected_dock_pose_publisher')

        self.declare_parameter('camera_frame', 'camera_link_optical')
        self.declare_parameter('tag_frame', 'dock_tag')
        self.declare_parameter('publish_rate', 20.0)
        # Próg odrzucania nagłych skoków orientacji (typowy objaw AprilTag
        # "pose ambiguity flip" - fałszywe rozwiązanie estymacji pozy przy
        # patrzeniu na płaski tag niemal prostopadle). Realny ruch robota
        # między klatkami przy 20Hz nie generuje aż tak dużych skoków.
        self.declare_parameter('max_angle_jump_deg', 15.0)
        # Po tylu kolejnych odrzuconych próbkach z rzędu i tak akceptujemy
        # nową wartość - zabezpieczenie przed permanentnym "zablokowaniem
        # się" filtra, gdyby to jednak był prawdziwy, gwałtowny ruch.
        self.declare_parameter('max_consecutive_rejects', 5)

        self.camera_frame = self.get_parameter('camera_frame').value
        self.tag_frame = self.get_parameter('tag_frame').value
        rate = self.get_parameter('publish_rate').value
        self.max_angle_jump = math.radians(
            self.get_parameter('max_angle_jump_deg').value
        )
        self.max_consecutive_rejects = self.get_parameter(
            'max_consecutive_rejects'
        ).value

        # Kilka tagow jednej stacji: wspolny PnP z rogow wszystkich widocznych tagow. Wynik to pozycja
        # tagu glownego (bundle_frame), wiec Nav2 i misja nie widza roznicy. Gdy widac mniej niz 2 tagi,
        # dziala jak dotad (sam tag glowny z TF).
        self.declare_parameter('bundle', False)
        self.declare_parameter('bundle_frame', 'dock_tag_1')
        self.declare_parameter('bundle_ids', [1, 2, 3])
        # srodki tagow w ramce tagu glownego: x w prawo patrzac na tag, y w gore, z w strone kamery
        self.declare_parameter('bundle_xyz', [0.0, 0.0, 0.0, -0.14, 0.0, -0.10, 0.14, 0.0, -0.10])
        self.declare_parameter('tag_size', 0.08)
        self.declare_parameter('bundle_max_error_px', 2.0)
        self.K = self.D = None
        self.bundle_time = None
        ids = list(self.get_parameter('bundle_ids').value)
        xyz = np.array(self.get_parameter('bundle_xyz').value, dtype=float).reshape(-1, 3)
        h = self.get_parameter('tag_size').value / 2.0
        # kolejnosc rogow jak w apriltag_ros
        square = np.array([[-h, -h, 0.0], [h, -h, 0.0], [h, h, 0.0], [-h, h, 0.0]])
        self.bundle = {i: square + c for i, c in zip(ids, xyz)}
        if self.get_parameter('bundle').value:
            self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, qos_profile_sensor_data)
            self.create_subscription(AprilTagDetectionArray, '/detections', self.on_detections, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.pub = self.create_publisher(PoseStamped, 'detected_dock_pose', 10)

        self.last_orientation = None
        self.last_stamp = None
        self.reject_streak = 0

        self.timer = self.create_timer(1.0 / rate, self.timer_callback)

        # tag_frame mozna zmienic w locie (np. skrypt misji przed dokowaniem
        # do innego docka): ros2 param set /detected_dock_pose_publisher tag_frame dock_tag_1
        self.add_on_set_parameters_callback(self.on_params)

        self.get_logger().info(
            f"Nasłuchuję transformacji '{self.camera_frame}' -> '{self.tag_frame}', "
            f"publikuję na 'detected_dock_pose' z częstotliwością {rate} Hz "
            f"(odrzucanie skoków orientacji > {self.get_parameter('max_angle_jump_deg').value}°)"
        )

    def on_params(self, params):
        for p in params:
            if p.name == 'tag_frame' and p.value != self.tag_frame:
                self.tag_frame = p.value
                # Nowy tag = nowa orientacja, nie porownujemy ze starym
                self.last_orientation = None
                self.reject_streak = 0
                self.get_logger().info(f"Przelaczono na tag '{self.tag_frame}'")
        return SetParametersResult(successful=True)

    def on_info(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)
        self.D = np.array(msg.d)

    def on_detections(self, msg):
        if self.K is None or self.tag_frame != self.get_parameter('bundle_frame').value:
            return
        seen = [d for d in msg.detections if d.id in self.bundle]
        if len(seen) < 2:
            return
        obj = np.concatenate([self.bundle[d.id] for d in seen])
        img = np.array([[c.x, c.y] for d in seen for c in d.corners])
        ok, rvec, tvec = cv2.solvePnP(obj, img, self.K, self.D, flags=cv2.SOLVEPNP_SQPNP)
        if not ok:
            return
        rvec, tvec = cv2.solvePnPRefineLM(obj, img, self.K, self.D, rvec, tvec)
        proj = cv2.projectPoints(obj, rvec, tvec, self.K, self.D)[0].reshape(-1, 2)
        err = float(np.sqrt(np.mean(np.sum((proj - img) ** 2, axis=1))))
        if err > self.get_parameter('bundle_max_error_px').value or tvec[2, 0] <= 0.0:
            self.get_logger().warn(f'Zestaw tagow: blad {err:.1f} px - pomijam (sprawdz bundle_xyz)',
                                   throttle_duration_sec=2.0)
            return
        angle = float(np.linalg.norm(rvec))
        axis = rvec.ravel() / angle if angle > 1e-9 else np.zeros(3)
        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.camera_frame
        p, q = out.pose.position, out.pose.orientation
        p.x, p.y, p.z = (float(v) for v in tvec.ravel())
        q.x, q.y, q.z = (float(v) for v in axis * math.sin(angle / 2.0))
        q.w = math.cos(angle / 2.0)
        self.pub.publish(out)
        self.last_orientation = q
        self.reject_streak = 0
        self.bundle_time = self.get_clock().now()
        self.get_logger().info(f'Zestaw tagow: {len(seen)} tagi, blad {err:.2f} px',
                               throttle_duration_sec=5.0)

    def timer_callback(self):
        # swieza pozycja z kilku tagow ma pierwszenstwo
        if self.bundle_time is not None and self.get_clock().now() - self.bundle_time < Duration(seconds=0.4):
            return
        try:
            t = self.tf_buffer.lookup_transform(
                self.camera_frame,
                self.tag_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1)
            )
        except TransformException as ex:
            # Tag chwilowo niewidoczny - to normalne, nie logujemy co klatkę
            return

        # TF oddaje ostatnia pozycje jeszcze ok. 10 s po zniknieciu taga - nie powtarzamy tej samej detekcji
        stamp = (t.header.stamp.sec, t.header.stamp.nanosec)
        if stamp == self.last_stamp:
            return
        self.last_stamp = stamp

        new_orientation = t.transform.rotation

        if self.last_orientation is not None:
            angle_diff = quat_angle_diff(self.last_orientation, new_orientation)
            if angle_diff > self.max_angle_jump:
                self.reject_streak += 1
                if self.reject_streak <= self.max_consecutive_rejects:
                    # Odrzucamy tę próbkę jako prawdopodobny "flip" ambiguity -
                    # nie publikujemy nic, czekamy na kolejną klatkę.
                    self.get_logger().debug(
                        f"Odrzucono skok orientacji {math.degrees(angle_diff):.1f}° "
                        f"(seria: {self.reject_streak})"
                    )
                    return
                else:
                    # Zbyt długa seria odrzuceń - akceptujemy, to mógł być
                    # prawdziwy gwałtowny ruch, nie chcemy się zablokować.
                    self.get_logger().warn(
                        "Akceptuję duży skok orientacji po serii odrzuceń - "
                        "reset filtra."
                    )
                    self.reject_streak = 0

        self.last_orientation = new_orientation
        self.reject_streak = 0

        msg = PoseStamped()
        msg.header.stamp = t.header.stamp
        msg.header.frame_id = self.camera_frame
        msg.pose.position.x = t.transform.translation.x
        msg.pose.position.y = t.transform.translation.y
        msg.pose.position.z = t.transform.translation.z
        msg.pose.orientation = new_orientation

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DetectedDockPosePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
