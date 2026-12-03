"""Witの生レジスタからROS配信用の測定値を計算する。"""

import math

from tf_transformations import quaternion_from_euler


def convert_measurement(reg):
    """符号と単位を変換し、IMU座標系の姿勢をquaternionで返す。"""
    v = [0] * 12
    for i in range(12):
        if reg[i] > 32767:
            v[i] = reg[i] - 65536
        else:
            v[i] = reg[i]

    # スケーリングはROS1版と同じ
    acceleration = [v[i] / 32768.0 * 16.0 * 9.8 for i in range(0, 3)]
    angular_velocity = [
        v[i] / 32768.0 * 2000.0 * math.pi / 180.0 for i in range(3, 6)
    ]
    magnetometer = v[6:9]
    angle_degree = [v[i] / 32768.0 * 180.0 for i in range(9, 12)]
    angle_radian = [deg * math.pi / 180.0 for deg in angle_degree]

    # IMUが出しているroll/pitch/yaw (IMU座標系)
    roll_imu = angle_radian[0]  # IMU X軸まわり
    pitch_imu = angle_radian[1]  # IMU Y軸まわり
    yaw_imu = angle_radian[2]  # IMU Z軸まわり

    # センサのEuler角をそのままquaternionへ変換する。
    # RViz表示を合わせる目的で入れていたyaw−90度は適用しない。
    # 取付回転はURDF、磁気方位の校正はheading側の責務とし、混同しない。
    roll_ros = roll_imu
    pitch_ros = pitch_imu
    yaw_ros = yaw_imu

    qua = quaternion_from_euler(roll_ros, pitch_ros, yaw_ros)

    return acceleration, angular_velocity, magnetometer, qua
