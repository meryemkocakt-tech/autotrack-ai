#!/usr/bin/env python3
import math
import os
import sys
import traceback

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from ackermann_msgs.msg import AckermannDriveStamped

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'common'))
from autotrack_config import load_config  # noqa: E402  (configs/autotrack.yaml, NFR-06)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from curve_speed import CurveSpeed, DEFAULTS as CURVE_DEFAULTS  # noqa: E402  (FR-19, ayni klasor)
from speed_limiter_core import limit_command, parse_max_speed  # noqa: E402

DRIVE_RAW_SILENT_S = 2.0   # bu kadar sn /drive_raw gelmezse uyari yaz (24 Kasim: speed_out bos)

# ROS parametresi -> CurveSpeed ayari (canli: ros2 param set /speed_limiter_node curve_min_speed 0.15)
CURVE_PARAMS = {
    'curve_enabled': 'enabled',
    'curve_steer_start': 'steer_start',
    'curve_steer_full': 'steer_full',
    'curve_min_speed': 'min_speed',
    'curve_accel': 'accel',
}

class SpeedLimiterNode(Node):
    """
    AutoTrack AI - Otonom Hız Sınırlayıcı ROS 2 Düğümü (NFR-04)
    + virajda yavaşlama (FR-19): direksiyon kırıldıkça hız düşer (curve_speed.py).
    """
    def __init__(self):
        super().__init__('speed_limiter_node')

        # Kanal adlari ve varsayilan hiz siniri ayar dosyasindan (NFR-06)
        cfg = load_config()
        topics = cfg['topics']
        default_max = float(cfg['speed_limiter'].get('max_speed', 0.6))

        self.declare_parameter('max_speed', default_max)
        # .value: Foxy'de '-p max_speed:=1' tam sayi gelir; .double_value onu 0.0 okurdu.
        self.max_speed, warn = parse_max_speed(self.get_parameter('max_speed').value, default_max)
        if warn:
            self.get_logger().error(warn)

        # Virajda yavaslama (FR-19): varsayilanlar curve_speed.py'de, istenirse yaml'da
        curve_cfg = cfg['speed_limiter']
        self.curve = CurveSpeed()
        for ros_name, key in CURVE_PARAMS.items():
            default = curve_cfg.get(ros_name, CURVE_DEFAULTS[key])
            default = bool(default) if key == 'enabled' else float(default)
            self.declare_parameter(ros_name, default)
        self._apply_curve_params({n: self.get_parameter(n).value for n in CURVE_PARAMS})
        self.add_on_set_parameters_callback(self._on_params)

        # Ham otonom komutu dinle
        self.subscription = self.create_subscription(
            AckermannDriveStamped,
            topics['drive_raw'],
            self.drive_callback,
            10
        )
        # Kırpılmış komutu ackermann_mux'un otonom girişine (/drive) yayınla
        self.publisher = self.create_publisher(
            AckermannDriveStamped,
            topics['drive'],
            10
        )

        # Teshis: ilk mesajlari ve uzun sessizligi loga yaz (24 Kasim 21:07'de /drive bos kaldi)
        self.n_in = 0
        self.n_out = 0
        self.last_in = None
        self.silent_warned = False
        self.cb_errors = 0
        self.started = self.get_clock().now().nanoseconds * 1e-9
        self.create_timer(1.0, self._watchdog)

        self.get_logger().info(f'Speed Limiter Node Başlatıldı. Maksimum Hız Sınırı: {self.max_speed} m/s')
        self.get_logger().info('Dinlenen: %s -> yayinlanan: %s' % (topics['drive_raw'], topics['drive']))
        c = self.curve.p
        self.get_logger().info(
            'Virajda yavaslama: %s, direksiyon %.2f-%.2f rad -> en az %.2f m/s, hizlanma %.2f m/s2'
            % ('acik' if c['enabled'] else 'kapali', c['steer_start'], c['steer_full'],
               c['min_speed'], c['accel']))

    def _apply_curve_params(self, values):
        return self.curve.set_params(**{CURVE_PARAMS[n]: v for n, v in values.items()
                                        if n in CURVE_PARAMS})

    def _on_params(self, params):
        changes = {p.name: p.value for p in params if p.name in CURVE_PARAMS}
        if 'max_speed' in [p.name for p in params]:
            v = [p.value for p in params if p.name == 'max_speed'][0]
            value, warn = parse_max_speed(v, self.max_speed)
            if warn:
                return SetParametersResult(successful=False, reason='max_speed gecersiz')
            self.max_speed = value
        if changes and not self._apply_curve_params(changes):
            return SetParametersResult(successful=False, reason='viraj ayari gecersiz')
        return SetParametersResult(successful=True)

    def _watchdog(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        ref = self.last_in if self.last_in is not None else self.started
        if now - ref > DRIVE_RAW_SILENT_S:
            if not self.silent_warned:
                self.get_logger().warn(
                    '%.0f sn\'dir /drive_raw gelmiyor (gelen %d, giden %d). Karar dugumu calisiyor '
                    'ama bu uyari varsa: ROS dugumleri birbirini goremiyor olabilir '
                    '(ros2 node list, gerekirse reboot).' % (now - ref, self.n_in, self.n_out))
                self.silent_warned = True
        else:
            self.silent_warned = False

    def drive_callback(self, msg: AckermannDriveStamped):
        self.n_in += 1
        self.last_in = self.get_clock().now().nanoseconds * 1e-9
        if self.n_in == 1:
            self.get_logger().info('Ilk /drive_raw geldi (hiz %.2f)' % msg.drive.speed)
        limited_msg = AckermannDriveStamped()
        limited_msg.header = msg.header
        limited_msg.drive = msg.drive
        try:
            # Gecersiz deger -> 0, +-max_speed kirpma, virajda yavaslama (FR-19)
            speed, steering, warn = limit_command(
                msg.drive.speed, msg.drive.steering_angle, self.max_speed, self.curve, self.last_in)
            if warn:
                self.get_logger().warn(warn)
        except Exception:   # noqa: BLE001  dugum cokmesin; araci durdur ve sebebi yaz
            self.cb_errors += 1
            if self.cb_errors <= 3:
                self.get_logger().error('Hiz sinirlayici hatasi, arac durduruluyor:\n%s'
                                        % traceback.format_exc())
            speed, steering = 0.0, 0.0
        limited_msg.drive.speed = float(speed)
        limited_msg.drive.steering_angle = float(steering)

        self.publisher.publish(limited_msg)
        self.n_out += 1
        if self.n_out == 1:
            self.get_logger().info('Ilk /drive yayinlandi (hiz %.2f)' % limited_msg.drive.speed)

def main(args=None):
    rclpy.init(args=args)
    try:
        node = SpeedLimiterNode()
    except Exception:   # noqa: BLE001  acilista cokerse sebebi launch loguna acikca yaz
        print('[speed_limiter_node] ACILAMADI, arac gitmeyecek (/drive yayinlanmiyor):\n'
              + traceback.format_exc(), file=sys.stderr, flush=True)
        rclpy.shutdown()
        sys.exit(1)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:   # noqa: BLE001
        node.get_logger().fatal('Hiz sinirlayici durdu, arac gitmeyecek:\n' + traceback.format_exc())
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
