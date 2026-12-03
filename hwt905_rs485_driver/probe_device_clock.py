"""HWT905-RS485の内蔵時計とFC3読み取り周期を、設定を変更せず比較する。"""

import argparse
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
from statistics import median
import time

from .period_schedule import next_deadline


def decode_clock(registers):
    """0x30〜0x33の年月日と時分秒を整数nsへ変換する。

    センサ側の時刻帯は仮定せず、日付の差分を整数で扱う座標としてUTC形式を
    使う。Jetson時刻へ換算するまでは、この値を実際のUTCとして扱わない。
    """
    mmyy, hhdd, ssmm, milliseconds = registers
    if milliseconds > 999:
        raise ValueError('ミリ秒が範囲外')
    dt = datetime(2000 + (mmyy & 255), mmyy >> 8, hhdd & 255, hhdd >> 8,
                  ssmm & 255, ssmm >> 8, tzinfo=timezone.utc)
    return int(dt.timestamp()) * 10**9 + milliseconds * 10**6


def clock_coordinate(registers):
    """年月が未設定でも、連続性を検証できる日単位の座標を返す。"""
    mmyy, hhdd, ssmm, milliseconds = registers
    if mmyy != 0:
        return 'calendar', decode_clock(registers)
    day, hour = hhdd & 255, hhdd >> 8
    minute, second = ssmm & 255, ssmm >> 8
    if hour >= 24 or minute >= 60 or second >= 60 or milliseconds >= 1000:
        raise ValueError('相対時刻のフィールドが範囲外')
    seconds = ((day * 24 + hour) * 60 + minute) * 60 + second
    return 'relative_day', seconds * 10**9 + milliseconds * 10**6


def stats(values):
    """ms単位で中央値、p95、p99、最大値を返す。"""
    if not values:
        return None
    ordered = sorted(values)
    return {key: round(value, 6) for key, value in (
        ('median', median(ordered)), ('p95', ordered[math.ceil(.95 * len(ordered))-1]),
        ('p99', ordered[math.ceil(.99 * len(ordered))-1]), ('max', ordered[-1]))}


def acquire(master, slave, extended, seconds, rate, measurement_stamp=None):
    """FC3応答を検査し、単調時計で周期、OS時刻で要求前後を記録する。"""
    rows = []
    origin = deadline = time.monotonic()
    period = 1.0 / rate if rate else None
    address, count = (0x30, 16) if extended else (0x34, 12)
    while time.monotonic() - origin < seconds:
        start = time.monotonic_ns()
        os_start = time.time_ns()
        try:
            registers = master.execute(slave, 3, address, count)
            if len(registers) != count:
                raise ValueError('レジスタ数が不一致')
            error = ''
        except Exception as exc:
            registers, error = (), str(exc)
        os_end = time.time_ns()
        end = time.monotonic_ns()
        # 比較収録では通常ドライバと同じ値変換の直後にROS時刻を採る。
        # 通信中点用のos_end_nsには、その値変換にかかった時間を含めない。
        legacy_stamp = measurement_stamp(registers[-12:]) if registers and measurement_stamp else None
        row = {'legacy_stamp_ns': legacy_stamp, 'mono_start_ns': start, 'mono_end_ns': end,
               'os_start_ns': os_start, 'os_end_ns': os_end,
               'error': error, 'clock_error': '', 'clock_kind': '', 'device_ns': None,
               'aligned_os_ns': None, 'clock_registers': '', 'motion_registers': ''}
        if registers:
            row['motion_registers'] = ' '.join(f'{v:04x}' for v in registers[-12:])
            if extended:
                row['clock_registers'] = ' '.join(f'{v:04x}' for v in registers[:4])
                try:
                    row['clock_kind'], row['device_ns'] = clock_coordinate(registers[:4])
                except ValueError as exc:
                    row['clock_error'] = str(exc)
        rows.append(row)
        if period is not None:
            now = time.monotonic()
            deadline = next_deadline(deadline, now, period, recover=True)
            if deadline > now:
                time.sleep(deadline - now)
    return rows


def align(training, rows):
    """校正区間で時計のオフセットと進む速さを推定し、別区間にも適用する。

    要求・応答の中点をホスト側の近似時刻とする。残差は通信遅延の非対称性と
    センサ時計のずれを含み、物理的な測定時刻の精度を示すものではない。
    """
    def midpoint(row):
        return (row['os_start_ns'] + row['os_end_ns']) // 2

    valid = [row for row in rows if row['device_ns'] is not None]
    if len(valid) < 4 or len(training) < 4:
        return {'state': 'insufficient_valid_clock'}
    clock_kinds = {row['clock_kind'] for row in valid}
    if len(clock_kinds) != 1:
        return {'state': 'device_clock_format_changed'}
    if any(b['device_ns'] < a['device_ns'] for a, b in zip(valid, valid[1:])):
        return {'state': 'device_clock_reversed'}
    if valid[-1]['device_ns'] <= valid[0]['device_ns']:
        return {'state': 'device_clock_static'}
    device_span = valid[-1]['device_ns'] - valid[0]['device_ns']
    host_span = valid[-1]['mono_start_ns'] - valid[0]['mono_start_ns']
    if not .98 <= device_span / host_span <= 1.02:
        return {'state': 'device_clock_rate_inconsistent'}
    # 実時間と単調時計の対応に大きな段差がある区間では固定換算を適用しない。
    bases = [row['os_start_ns'] - row['mono_start_ns'] for row in valid]
    if max(bases) - min(bases) > 5_000_000:
        return {'state': 'host_clock_offset_changed'}
    # 校正区間を等件数に分け、各区間でRTTの短い応答を代表にする。
    # nsの絶対時刻同士をfloatで回帰せず、原点からの差だけを使う。
    reference = training[0]['device_ns']
    groups = min(12, len(training) // 2)
    points = []
    for i in range(groups):
        group = training[i*len(training)//groups:(i+1)*len(training)//groups]
        short = sorted(group, key=lambda row: row['mono_end_ns'] - row['mono_start_ns'])
        short = short[:max(1, len(short) // 5)]
        points.append((median([row['device_ns'] - reference for row in short]),
                       sorted(midpoint(row) - row['device_ns'] for row in short)[len(short)//2]))
    x0, y0 = points[0]
    centered = [(x-x0, y-y0) for x,y in points]
    avg_x = sum(x for x,_ in centered) / len(centered)
    avg_y = sum(y for _,y in centered) / len(centered)
    variance = sum((x-avg_x)**2 for x,_ in centered)
    if not variance:
        return {'state': 'insufficient_calibration_span'}
    drift = sum((x-avg_x)*(y-avg_y) for x,y in centered) / variance
    if abs(drift) > .02:
        return {'state': 'calibration_rate_inconsistent'}
    offset = round(y0) + round(avg_y - drift*(avg_x+x0))
    fixed_offsets = sorted(midpoint(row) - row['device_ns'] for row in training)
    fixed_offset = fixed_offsets[len(fixed_offsets) // 2]
    for row in valid:
        device = row['device_ns']
        row['aligned_os_ns'] = device + offset + round(drift*(device-reference))
    training_end = training[-1]['mono_start_ns']
    holdout = [row for row in valid if row['mono_start_ns'] > training_end]
    return {'state': 'estimated', 'offset_ns': offset,
            'reference_device_ns': reference, 'os_per_device_ns': 1 + drift,
            'clock_kind': next(iter(clock_kinds)),
            'device_minus_host_rate_ppm': (device_span / host_span - 1) * 1e6,
            'held_out_fixed_offset_residual_ms': stats([
                abs(midpoint(row) - row['device_ns'] - fixed_offset) / 1e6 for row in holdout]),
            'held_out_abs_midpoint_residual_ms': stats([
                abs(midpoint(row) - row['aligned_os_ns']) / 1e6 for row in holdout]),
            'max_host_clock_offset_span_ms': (max(bases) - min(bases)) / 1e6,
            'abs_midpoint_residual_ms': stats([
                abs(midpoint(row) - row['aligned_os_ns']) / 1e6 for row in valid])}


def summarize(rows):
    """成功応答間隔は失敗による空白も含めて集計する。"""
    good = [row for row in rows if not row['error'] and row['motion_registers']]
    stamps = [row['mono_end_ns'] for row in good]
    clock = [row['device_ns'] for row in good if row['device_ns'] is not None]
    diffs = [b - a for a, b in zip(clock, clock[1:])]
    first = good[0] if good else {}
    return {
        'attempts': len(rows), 'success': len(good), 'errors': len(rows) - len(good),
        'first_error': next((row['error'] for row in rows if row['error']), ''),
        'success_hz': (len(stamps)-1)*1e9/(stamps[-1]-stamps[0]) if len(stamps)>1 else 0,
        'rtt_ms': stats([(r['mono_end_ns'] - r['mono_start_ns']) / 1e6 for r in good]),
        'success_interval_ms': stats([(b-a)/1e6 for a,b in zip(stamps, stamps[1:])]),
        'valid_clock': len(clock),
        'clock_kinds': sorted({r['clock_kind'] for r in good if r['clock_kind']}), 'clock_invalid': sum(bool(r['clock_error']) for r in good),
        'clock_repeats': diffs.count(0), 'clock_reversed': sum(d < 0 for d in diffs),
        'clock_positive_interval_ms': stats([d/1e6 for d in diffs if d > 0]),
        'distinct_clock_registers': len({r['clock_registers'] for r in good}),
        'first_clock_registers': first.get('clock_registers'),
        'motion_changes': sum(a['motion_registers'] != b['motion_registers']
                              for a, b in zip(good, good[1:])),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--port', default='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0')
    parser.add_argument('--baud', type=int, default=230400)
    parser.add_argument('--slave-id', type=int, default=80)
    parser.add_argument('--rate', type=float, default=100)
    parser.add_argument('--seconds', type=float, default=12)
    parser.add_argument('--max-seconds', type=float, default=5)
    args = parser.parse_args()
    if (not all(math.isfinite(x) and x > 0 for x in (args.rate,args.seconds,args.max_seconds))
            or args.baud <= 0 or not 1 <= args.slave_id <= 247):
        parser.error('速度・時間・slave IDの範囲が不正')
    import serial
    from modbus_tk.modbus_rtu import RtuMaster

    args.output.mkdir(parents=True, exist_ok=False)
    results = {'port': args.port, 'baud': args.baud, 'slave': args.slave_id,
               'target_hz': args.rate, 'runs': {}}
    batches = {}
    # Jetson上で対象ポートを使う既存プロセスを事前確認してから実行する。
    with serial.Serial(args.port, args.baud, timeout=.15, exclusive=True) as port:
        master = RtuMaster(port)
        master.set_timeout(.15)
        for name, extended, length, rate in (
            ('A1', False, args.seconds, args.rate), ('B1', True, args.seconds, args.rate),
            ('B2', True, args.seconds, args.rate), ('A2', False, args.seconds, args.rate),
            ('max_A', False, args.max_seconds, 0), ('max_B', True, args.max_seconds, 0),
        ):
            print(f'{name}: {length:g} s', flush=True)
            batches[name] = acquire(master, args.slave_id, extended, length, rate)
            results['runs'][name] = summarize(batches[name])
    combined = batches['B1'] + batches['B2'] + batches['max_B']
    training = [row for row in batches['B1'] if row['device_ns'] is not None]
    results['mapping'] = align(training, combined)
    for name, rows in batches.items():
        with (args.output / (name + '.csv')).open('x', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    (args.output / 'summary.json').write_text(json.dumps(results, ensure_ascii=False, indent=2))
    print(args.output / 'summary.json', flush=True)


if __name__ == '__main__':
    main()
