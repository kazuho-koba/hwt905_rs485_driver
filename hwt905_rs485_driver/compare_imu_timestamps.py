"""同じ手動旋回でWitの時刻付けをOAKのジャイロと比較する。"""

import argparse
import csv
import json
from pathlib import Path
import time

from .probe_device_clock import acquire, align, summarize


def write_csv(path, rows):
    """生データや集計を上書きせずに保存する。"""
    if rows:
        with path.open('x', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)


def gyro_counts(row):
    """Witの角速度3軸を符号付きのレジスタ値として取り出す。"""
    unsigned = [int(v, 16) for v in row['motion_registers'].split()[3:6]]
    return [v if v < 32768 else v - 65536 for v in unsigned]


def wait_for_motion(collect, timeout):
    """手動旋回を検出するまで100 Hzで読み、合図の伝達時間を吸収する。"""
    print('旋回開始を待機しています。準備できたら手動で旋回してください。', flush=True)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        chunk = collect(1.0, 100)
        # 約0.059 rad/sを超えた応答が1秒内に8件あれば、静止ノイズと区別する。
        moving = sum(sum(v*v for v in gyro_counts(row)) >= 55**2
                     for row in chunk if row['motion_registers'])
        if moving >= 8:
            print('旋回を検出しました。比較区間を開始します。', flush=True)
            return
    raise RuntimeError('指定した待機時間内に旋回を検出できませんでした')


def capture(args):
    """OAKだけを起動し、Witの時刻と手動旋回の区間を収録する。"""
    import os
    import shutil
    import signal
    import subprocess
    import threading

    from ament_index_python.packages import get_package_prefix
    from diagnostic_msgs.msg import DiagnosticArray
    from modbus_tk.modbus_rtu import RtuMaster
    import rclpy
    from sensor_msgs.msg import Imu
    import serial

    from .measurement import convert_measurement

    # 別のROSドメインを明示し、既存の走行系やOAK配信を購読しない。
    if os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        raise ValueError('試験用のROS_DOMAIN_IDを明示してください（例: 87）')
    port_check = shutil.which('fuser')
    if not port_check:
        raise RuntimeError('ポートの使用確認にfuserが必要です')
    if subprocess.run([port_check, args.port], capture_output=True).returncode == 0:
        raise RuntimeError('Witポート使用中。通常Coreを終了してから実行してください')
    executable = (Path(get_package_prefix('depthai_driver')) / 'lib/depthai_driver'
                  / 'oakd_vio_rgbd_node')
    args.output.mkdir(parents=True, exist_ok=False)
    oak_options = ['--ros-args', '-p', 'publish_depth_confidence:=false']
    rclpy.init(args=[])
    node = rclpy.create_node('wit_oak_time_comparison')
    imu, offsets = {}, {}
    stop = threading.Event()

    def receive_imu(message):
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        gyro = message.angular_velocity
        imu[stamp] = (gyro.x, gyro.y, gyro.z)

    def receive_metadata(message):
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        for status in message.status:
            values = {item.key: item.value for item in status.values}
            if 'gyroscope_host_synced_timestamp_ns' in values:
                # IMUメッセージのheaderは加速度時刻。ホスト同期時刻の差を加え、
                # 角速度をジャイロ自身の時刻へ戻す。組が欠けたメッセージは使わない。
                offsets[stamp] = (
                    int(values['gyroscope_host_synced_timestamp_ns'])
                    - int(values['accelerometer_host_synced_timestamp_ns']),
                    int(values['gyroscope_device_timestamp_ns']),
                )

    node.create_subscription(Imu, '/oak/imu/data', receive_imu, 100)
    node.create_subscription(DiagnosticArray, '/oak/diagnostics/imu_packet',
                             receive_metadata, 200)

    def receive():
        while not stop.is_set():
            rclpy.spin_once(node, timeout_sec=.05)

    listener = threading.Thread(target=receive)
    proc = None
    rows, events = [], []
    training = []
    try:
        with (args.output / 'oak.log').open('x') as log:
            proc = subprocess.Popen([str(executable), *oak_options],
                                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            listener.start()
            deadline = time.monotonic() + 25
            while min(len(imu), len(offsets)) < 100:
                if proc.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError('OAKのIMUと診断が揃いません。oak.logを確認してください')
                time.sleep(.1)
            print('校正を開始します。WitとOAKを同じ剛体に固定したまま静止してください。', flush=True)
            with serial.Serial(args.port, args.baud, timeout=.15, exclusive=True) as port:
                master = RtuMaster(port)
                master.set_timeout(.15)

                def stamp_after_conversion(registers):
                    convert_measurement(registers)
                    return node.get_clock().now().nanoseconds

                def collect(seconds, rate):
                    chunk = acquire(master, args.slave_id, True, seconds, rate,
                                    measurement_stamp=stamp_after_conversion)
                    rows.extend(chunk)
                    return chunk

                training = collect(args.calibration_seconds, 100)
                if args.wait_for_motion:
                    wait_for_motion(collect, args.wait_for_motion)
                for condition, rate in [('100Hz', 100), ('max', 0)]:
                    for index in range(1, args.repeats + 1):
                        print(f'{condition} {index}/{args.repeats} 準備。静止のまま待機。', flush=True)
                        collect(1.5, rate)
                        print('今、手で1回旋回し、そのまま静止。', flush=True)
                        start = time.time_ns()
                        chunk = collect(args.motion_seconds, rate)
                        events.append({
                            'condition': condition, 'index': index, 'start_ns': start,
                            'end_ns': time.time_ns(), 'communication': summarize(chunk),
                        })
                        print('静止。', flush=True)
                        if proc.poll() is not None:
                            raise RuntimeError('収録中にOAKが終了しました')
    finally:
        stop.set()
        try:
            if listener.ident is not None:
                listener.join()
            if proc is not None and proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=20)
        finally:
            node.destroy_node()
            rclpy.shutdown()
            # ウィンドウ不足や中断時も、取得済みのCSVは診断用に残す。
            mapping = align([r for r in training if r['device_ns'] is not None], rows)
            write_csv(args.output / 'wit.csv', rows)
            oak = []
            seen = set()
            for stamp in sorted(imu.keys() & offsets.keys()):
                delta, device = offsets[stamp]
                if device in seen:
                    continue
                seen.add(device)
                gx, gy, gz = imu[stamp]
                oak.append({'gyro_stamp_ns': stamp + delta, 'gx': gx, 'gy': gy, 'gz': gz})
            oak.sort(key=lambda row: row['gyro_stamp_ns'])
            write_csv(args.output / 'oak.csv', oak)
            (args.output / 'capture.json').write_text(json.dumps({
                'events': events, 'mapping': mapping, 'oak_imu_received': len(imu),
                'port': args.port, 'baud': args.baud, 'slave_id': args.slave_id,
                'calibration_seconds': args.calibration_seconds,
                'wait_for_motion_seconds': args.wait_for_motion,
                'oak_metadata_received': len(offsets), 'oak_unique_joined_gyro': len(oak),
            }, ensure_ascii=False, indent=2))


def best_lag(reference_t, reference, stamp, values, grid, limit_ms):
    """共通の時刻格子上で相関を最大化する、WitとOAKの時間差を求める。"""
    import numpy as np

    # 補間で欠測を隠さないよう、候補ラグの全範囲に十分な観測があることを
    # 呼出し側で確認する。正値は同じ動きにWitが遅いstampを付けたことを表す。
    ref = np.interp(grid, reference_t, reference)
    ref -= ref.mean()
    if np.std(ref) < .04:
        return None
    result = []
    for lag_ms in range(-limit_ms, limit_ms + 1):
        wave = np.interp(grid + lag_ms / 1000, stamp, values)
        wave -= wave.mean()
        norm = np.linalg.norm(ref) * np.linalg.norm(wave)
        result.append(float(ref @ wave / norm) if norm else -1)
    index = int(np.argmax(result))
    if index in (0, len(result)-1) or result[index] < .75:
        return None
    return {'lag_ms': index - limit_ms, 'correlation': round(result[index], 5)}


def analyze(root, limit_ms=150):
    """校正後の同じWitサンプル集合で比較し、旋回単位と条件別の結果を保存する。"""
    import numpy as np

    capture_data = json.loads((root / 'capture.json').read_text())
    if capture_data['mapping']['state'] != 'estimated':
        raise ValueError('内蔵時刻の換算が成立していません。capture.jsonを確認してください')
    with (root / 'wit.csv').open() as f:
        wit = [r for r in csv.DictReader(f) if r['aligned_os_ns'] and r['legacy_stamp_ns']]
    with (root / 'oak.csv').open() as f:
        oak = list(csv.DictReader(f))
    if len(wit) < 2 or len(oak) < 2:
        raise ValueError('比較できるサンプルがありません')
    origin = int(oak[0]['gyro_stamp_ns'])
    reference_t = np.array([(int(r['gyro_stamp_ns']) - origin) / 1e9 for r in oak])
    reference = np.linalg.norm([[float(r[k]) for k in ('gx', 'gy', 'gz')] for r in oak], axis=1)
    clock_values = {
        'legacy': [int(r['legacy_stamp_ns']) for r in wit],
        'midpoint': [(int(r['os_start_ns'])+int(r['os_end_ns']))//2 for r in wit],
        'internal': [int(r['aligned_os_ns']) for r in wit],
    }
    stamps = {k: np.array([(v-origin)/1e9 for v in values]) for k,values in clock_values.items()}

    def gyro_norm(row):
        return float(np.linalg.norm(gyro_counts(row)) * np.deg2rad(2000) / 32768)

    wit_values = np.array([gyro_norm(r) for r in wit])
    results = []
    for event in capture_data['events']:
        first = (event['start_ns'] - origin) / 1e9
        last = (event['end_ns'] - origin) / 1e9
        # 旋回区間の端から探索幅を除き、同じ格子で3種類の時刻を比較する。
        # 角速度の大きさを使うため、センサの取付軸が異なっていても比較できる。
        margin = limit_ms / 1000 + .035
        grid = np.arange(first + margin, last - margin, .001)
        result = {'condition': event['condition'], 'index': event['index'],
                  'state': 'ok'}
        for name, clock, values in [('oak', reference_t, reference),
                                    *((k, v, wit_values) for k,v in stamps.items())]:
            section = clock[(clock >= first) & (clock <= last)]
            if (len(grid) < 100 or len(section) < 2 or
                    section[0] > first + .035 or section[-1] < last - .035 or
                    np.any(np.diff(section) <= 0) or np.max(np.diff(section)) > .035):
                result['state'] = f'{name}: 時刻の不連続または観測不足'
                break
            if name != 'oak':
                lag = best_lag(reference_t, reference, clock, values, grid, limit_ms)
                if lag is None:
                    result['state'] = f'{name}: 動き不足、相関不足または探索範囲外'
                    break
                result[name] = lag
        results.append(result)
    metrics = {}
    for condition in ('100Hz', 'max'):
        complete = [r for r in results if r['condition'] == condition and r['state'] == 'ok']
        metrics[condition] = {'accepted_events': len(complete)}
        for name in stamps:
            if complete:
                lag = np.array([r[name]['lag_ms'] for r in complete])
                center = float(np.median(lag))
                metrics[condition][name] = {
                    'median_lag_ms': center,
                    'mad_ms': float(np.median(np.abs(lag-center))),
                    'min_ms': int(lag.min()), 'max_ms': int(lag.max()),
                }
    output = {'metrics': metrics, 'events': results}
    (root / 'comparison.json').write_text(json.dumps(output, ensure_ascii=False, indent=2))
    print(json.dumps(metrics, ensure_ascii=False, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    record = commands.add_parser('capture', help='収録と解析を続けて実行')
    record.add_argument('output', type=Path)
    record.add_argument('--port', default='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0')
    record.add_argument('--baud', type=int, default=230400)
    record.add_argument('--slave-id', type=int, default=80)
    record.add_argument('--calibration-seconds', type=float, default=15)
    record.add_argument('--motion-seconds', type=float, default=3.5)
    record.add_argument('--repeats', type=int, default=4)
    record.add_argument('--wait-for-motion', type=float, default=0, metavar='SECONDS',
                        help='静止校正後、旋回を検出するまで指定秒数待つ（0で無効）')
    offline = commands.add_parser('analyze', help='取得済みCSVを再解析')
    offline.add_argument('output', type=Path)
    offline.add_argument('--lag-ms', type=int, default=150)
    args = parser.parse_args()
    if args.command == 'capture':
        if not (5 <= args.calibration_seconds <= 120 and 2 <= args.motion_seconds <= 10
                and 0 <= args.wait_for_motion <= 300 and 1 <= args.repeats <= 20 and args.baud > 0 and 1 <= args.slave_id <= 247):
            parser.error('収録時間、反復回数またはシリアル設定が範囲外です')
        capture(args)
        analyze(args.output)
    elif 1 <= args.lag_ms <= 500:
        analyze(args.output, args.lag_ms)
    else:
        parser.error('--lag-msは1〜500で指定してください')


if __name__ == '__main__':
    main()
