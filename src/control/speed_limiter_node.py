#!/usr/bin/env python3
import math
import os
import sys

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from ackermann_msgs.msg import AckermannDriveStamped

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'common'))
from autotrack_config import load_config  # noqa: E402  (configs/autotrack.yaml, NFR-06)
from curve_speed import CurveSpeed, DEFAULTS as CURVE_DEFAULTS  # noqa: E402  (FR-19, ayni klasor)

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
        self.max_speed = self.get_parameter('max_speed').get_parameter_value().double_value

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

        self.get_logger().info(f'Speed Limiter Node Başlatıldı. Maksimum Hız Sınırı: {self.max_speed} m/s')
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
            if not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0:
                return SetParametersResult(successful=False, reason='max_speed gecersiz')
            self.max_speed = float(v)
        if changes and not self._apply_curve_params(changes):
            return SetParametersResult(successful=False, reason='viraj ayari gecersiz')
        return SetParametersResult(successful=True)

    def drive_callback(self, msg: AckermannDriveStamped):
        limited_msg = AckermannDriveStamped()
        limited_msg.header = msg.header
        limited_msg.drive = msg.drive

        # Gecersiz deger (NaN/inf) gelirse guvenli tarafta kal
        if not math.isfinite(msg.drive.speed):
            self.get_logger().warn('Gecersiz hiz (NaN/inf) geldi, 0 yapildi')
            limited_msg.drive.speed = 0.0
        if not math.isfinite(msg.drive.steering_angle):
            limited_msg.drive.steering_angle = 0.0

        if msg.drive.speed > self.max_speed:
            limited_msg.drive.speed = self.max_speed
        elif msg.drive.speed < -self.max_speed:
            limited_msg.drive.speed = -self.max_speed

        # Virajda yavasla (FR-19): sadece dusurur, hizi asla artirmaz
        now = self.get_clock().now().nanoseconds * 1e-9
        limited_msg.drive.speed = float(self.curve.apply(
            limited_msg.drive.speed, limited_msg.drive.steering_angle, now))

        self.publisher.publish(limited_msg)

def main(args=None):
    rclpy.init(args=args)
    node = SpeedLimiterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
