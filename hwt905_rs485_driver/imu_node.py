import threading
import time
from .timing_diagnostics import TimingDiagnostics
from .period_schedule import next_deadline

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from sensor_msgs.msg import Imu, MagneticField
from .measurement import convert_measurement

import serial
import serial.tools.list_ports

import modbus_tk
import modbus_tk.defines as cst
from modbus_tk import modbus_rtu


def find_ttyUSB(node: Node) -> None:
    """
    接続されている /dev/ttyUSB* デバイスを列挙してログに出すヘルパ関数。
    IMUに限らずUSBシリアルが複数ある場合の確認用。
    """
    ports = [
        port.device
        for port in serial.tools.list_ports.comports()
        if "USB" in port.device
    ]
    node.get_logger().info(f"現在接続されているUSBシリアルデバイス:{len(ports)} 個：{ports}")


class Hwt905ImuNode(Node):
    """
    HWT905-RS485 (Modbus RTU) IMUドライバノード (ROS2版)
    - /wit/imu (sensor_msgs/Imu)
    - /wit/mag (sensor_msgs/MagneticField)
    をPublishする。
    """

    def __init__(self):
        node_started = time.perf_counter()
        super().__init__("hwt905_imu_node")

        # パラメータ宣言（launchから上書き可）
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("slave_id", 80)  # modbusスレーブID（0x50）
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("poll_hz", 100.0)  # 読み取り周期
        # 同じFC3応答から生成するIMUと磁気に共通の時刻を付ける。
        # post_conversionは従来の時刻付けを必要とする比較用。
        self.declare_parameter("timestamp_mode", "read_midpoint")
        self.timestamp_mode = self.get_parameter("timestamp_mode").value
        if self.timestamp_mode not in ("read_midpoint", "post_conversion"):
            raise ValueError("timestamp_modeはread_midpointまたはpost_conversionを指定してください")
        # A/B用。既定は従来制御を維持し、明示的に有効化したときだけ位相を回復する。
        self.declare_parameter("recover_small_overrun", False)
        self.recover_small_overrun = bool(self.get_parameter("recover_small_overrun").value)
        # 無効時は周期診断用の計測とCSV保存を行わない。
        self.declare_parameter("timing_diagnostics", False)
        self.declare_parameter("timing_csv", "")
        self.declare_parameter("timing_max_samples", 60000)
        self.declare_parameter("timing_startup_seconds", 20.0)
        self._timing = None
        if self.get_parameter("timing_diagnostics").value:
            self._timing = TimingDiagnostics(
                self.get_parameter("timing_csv").value,
                self.get_parameter("timing_max_samples").value,
                self.get_parameter("timing_startup_seconds").value, node_started)
            self.get_logger().info("周期診断CSV: " + str(self._timing.path))

        self.port = self.get_parameter("port").get_parameter_value().string_value
        self.baud = self.get_parameter("baud").get_parameter_value().integer_value
        self.slave_id = (
            self.get_parameter("slave_id").get_parameter_value().integer_value
        )
        self.frame_id = (
            self.get_parameter("frame_id").get_parameter_value().string_value
        )
        self.poll_hz = self.get_parameter("poll_hz").get_parameter_value().double_value

        self.get_logger().info(
            f"IMU Type: Modbus Port: {self.port} Baud: {self.baud} SlaveID: {self.slave_id}"
        )

        find_ttyUSB(self)

        # publisher
        self.imu_pub = self.create_publisher(Imu, "wit/imu", 10)
        self.mag_pub = self.create_publisher(MagneticField, "wit/mag", 10)

        # IMUメッセージの雛形
        self.imu_msg = Imu()
        self.mag_msg = MagneticField()

        # シリアルModbusの初期化
        self.master = None
        self._serial = None
        self._open_serial_and_modbus()
        if self._timing is not None:
            self._timing.mark('connection_finished_s' if self.master is not None else 'connection_failed_s')

        # 読み取りループ用スレッド
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def _open_serial_and_modbus(self):
        """シリアルポートとModbusマスターの初期化"""
        try:
            self._serial = serial.Serial(
                port=self.port, baudrate=self.baud, timeout=0.5
            )
            if self._serial.is_open:
                self.get_logger().info("シリアルポートをオープンしました")
            else:
                self._serial.open()
                self.get_logger().info("シリアルポートをオープンしました２")

            self.master = modbus_rtu.RtuMaster(self._serial)
            self.master.set_timeout(1.0)
            self.master.set_verbose(False)
            self.get_logger().info("Modbus RTU マスターを初期化しました")

        except Exception as e:
            self.get_logger().error(f"シリアルポート初期化に失敗しました：{e}")
            self.master = None

    def _read_loop(self):
        """IMUから定期的にデータを読み取り、トピックにPublishするループ"""
        if self.master is None:
            self.get_logger().error("Modbusマスターが初期化できていないため、読み取りループを終了します")
            return

        period = 1.0 / self.poll_hz if self.poll_hz > 0.0 else 0.005

        # 絶対時刻ベースで次回実行予定時刻を管理する
        next_time = time.perf_counter()
        if self._timing is not None:
            self._timing.mark('read_loop_start_s')

        clock = self.get_clock()
        use_midpoint = self.timestamp_mode == "read_midpoint"
        while rclpy.ok() and self._running:
            if self._timing is not None:
                cycle_start = time.perf_counter()
                scheduled_start = next_time
            try:
                # FC3の前後をROS時計で挟む。変換やpublishの待ちは区間に含めない。
                if use_midpoint:
                    request_stamp = clock.now()
                # レジスタ52から12個（加速度3、角速度3、磁気3、オイラー角3）
                reg = self.master.execute(
                    self.slave_id, cst.READ_HOLDING_REGISTERS, 52, 12
                )
                if use_midpoint:
                    response_stamp = clock.now()
            except Exception as e:
                if self._timing is not None:
                    self._timing.add(cycle_start, scheduled_start, period,
                                     time.perf_counter(), None, None, None, "read_error")
                self.get_logger().warn(f"レジスタ読み取りに失敗しました。接続やボーレートを確認してください：{e}")
                time.sleep(0.1)

                # 長時間待機後は周期基準をリセットする
                next_time = time.perf_counter()
                continue

            # 16bitレジスタを符号付きに変換
            if self._timing is not None:
                read_end = time.perf_counter()
            acceleration, angular_velocity, magnetometer, qua = convert_measurement(reg)

            # 通信区間の中点を測定時刻の近似として使う。時計が通信中に逆行した
            # 場合は無効な区間を平均せず、応答直後の時刻を採用する。
            if use_midpoint:
                before = request_stamp.nanoseconds
                after = response_stamp.nanoseconds
                stamp_ns = (before + after) // 2 if before <= after else after
                stamp = Time(nanoseconds=stamp_ns, clock_type=response_stamp.clock_type).to_msg()
            else:
                stamp = clock.now().to_msg()
            self.imu_msg.header.stamp = stamp
            self.imu_msg.header.frame_id = self.frame_id

            self.mag_msg.header.stamp = stamp
            self.mag_msg.header.frame_id = self.frame_id

            # orientation
            self.imu_msg.orientation.x = qua[0]
            self.imu_msg.orientation.y = qua[1]
            self.imu_msg.orientation.z = qua[2]
            self.imu_msg.orientation.w = qua[3]

            # angular velocity
            self.imu_msg.angular_velocity.x = angular_velocity[0]
            self.imu_msg.angular_velocity.y = angular_velocity[1]
            self.imu_msg.angular_velocity.z = angular_velocity[2]

            # linear acceleration
            self.imu_msg.linear_acceleration.x = acceleration[0]
            self.imu_msg.linear_acceleration.y = acceleration[1]
            self.imu_msg.linear_acceleration.z = acceleration[2]

            # magnetic field
            self.mag_msg.magnetic_field.x = float(magnetometer[0])
            self.mag_msg.magnetic_field.y = float(magnetometer[1])
            self.mag_msg.magnetic_field.z = float(magnetometer[2])

            # covariance
            self.imu_msg.orientation_covariance = [
                0.01, 0.0,  0.0,
                0.0,  0.01, 0.0,
                0.0,  0.0,  0.1,
            ]
            self.imu_msg.angular_velocity_covariance = [
                5e-08,
                0.0,
                0.0,
                0.0,
                3e-08,
                0.0,
                0.0,
                0.0,
                6e-08,
            ]
            self.imu_msg.linear_acceleration_covariance = [
                6e-06,
                0.0,
                0.0,
                0.0,
                8e-06,
                0.0,
                0.0,
                0.0,
                4e-06,
            ]
            # Publish
            if self._timing is not None:
                conversion_end = time.perf_counter()
            self.imu_pub.publish(self.imu_msg)
            self.mag_pub.publish(self.mag_msg)
            if self._timing is not None:
                publish_end = time.perf_counter()


            # 次回の絶対実行予定時刻を更新
            now = time.perf_counter()
            if self._timing is not None:
                self._timing.add(cycle_start, scheduled_start, period, read_end,
                                 conversion_end, publish_end, now, "ok")
            next_time = next_deadline(next_time, now, period, self.recover_small_overrun)
            sleep_time = next_time - now
            if sleep_time > 0:
                time.sleep(sleep_time)
            # 小さな超過時は即座に次の実測へ進み、後続の余裕で位相を回復する。
            # 1周期以上の超過はhelperが基準を戻し、無制限のcatch-upを防ぐ。

        self.get_logger().info("IMU読み取りループを終了します")

    def destroy_node(self):
        """ノード終了時のクリーンアップ"""
        self._running = False
        if hasattr(self, "_thread") and self._thread.is_alive():
            # Modbus timeout中もworker終了を待ち、CSV保存中の競合を防ぐ。
            self._thread.join()
        if self._timing is not None:
            try:
                self._timing.save()
            except OSError as exc:
                self.get_logger().error("周期診断CSV保存失敗: " + str(exc))
        if self.master is not None:
            try:
                self.master.close()
            except Exception:
                pass
        if self._serial is not None and self._serial.is_open:
            try:
                self._serial.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Hwt905ImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
