"""Witの生磁気ベクトルを別topicへ軸別補正して出力する。"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import MagneticField


def correct_field(field, covariance, bias, scale):
    """各軸を (raw-bias)*scale に変換し、共分散を D C Dᵀ で変換する。

    データ単位は入力と同じWit raw register値。scaleは無次元、biasは入力と同単位。
    MagneticFieldの共分散が全ゼロのときは、変換後も未知を表す全ゼロとなる。
    """
    values = tuple(float(v) for v in field)
    if len(values) != 3 or len(bias) != 3 or len(scale) != 3 or len(covariance) != 9:
        raise ValueError('磁気値・bias・scaleは3要素、共分散は9要素必要です')
    if not all(math.isfinite(v) for v in values + tuple(bias) + tuple(scale)):
        raise ValueError('磁気値または補正値が非有限です')
    if any(v <= 0 for v in scale):
        raise ValueError('scaleは正の値が必要です')
    result = [(values[i] - bias[i]) * scale[i] for i in range(3)]
    cov = [covariance[3*i+j] * scale[i] * scale[j] for i in range(3) for j in range(3)]
    return result, cov


class WitMagCorrector(Node):
    """独立プロセスで購読し、元のheaderとframeを保持して発行する。"""
    def __init__(self):
        super().__init__('wit_mag_corrector')
        self.declare_parameter('bias', [0.0, 0.0, 0.0])
        self.declare_parameter('scale', [1.0, 1.0, 1.0])
        self.bias = tuple(self.get_parameter('bias').value)
        self.scale = tuple(self.get_parameter('scale').value)
        # 異常な設定は静かに生値を出さず、起動時に失敗させる。
        correct_field((0, 0, 0), [0.0]*9, self.bias, self.scale)
        self.publisher = self.create_publisher(MagneticField, '/wit/mag_corrected', 10)
        self.subscription = self.create_subscription(
            MagneticField, '/wit/mag', self.on_mag, qos_profile_sensor_data)

    def on_mag(self, message):
        """無効入力を除外し、補正値のみ新しいmessageにコピーする。"""
        field = message.magnetic_field
        try:
            values, covariance = correct_field(
                (field.x, field.y, field.z), message.magnetic_field_covariance,
                self.bias, self.scale)
        except ValueError as exc:
            self.get_logger().warning('磁気データを補正できません: {}'.format(exc))
            return
        output = MagneticField()
        output.header = message.header
        output.magnetic_field.x, output.magnetic_field.y, output.magnetic_field.z = values
        output.magnetic_field_covariance = covariance
        self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = WitMagCorrector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        # launchからの通常停止ではtracebackを出さず、下のfinallyでROSを終了する。
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
