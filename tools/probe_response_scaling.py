#!/usr/bin/env python3
"""応答長と要求間の休止を変え、通信待ちの長さ依存・要求頻度依存を測る。"""
import argparse
import csv
import json
import random
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from hwt905_rs485_driver.fixed_fc3 import FixedFC3
from trace_hwt905_transport import TracedSerial, aggregate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--iterations', type=int, default=200)
    args = parser.parse_args()
    if args.iterations < 1:
        parser.error('iterationsは正の値が必要です')
    import serial
    args.output.mkdir(parents=True, exist_ok=False)
    rows = []
    # 同じ接続のまま条件を交互に変えて、温度・時間経過による偏りを抑える。
    # address52から既知の12レジスタの一部だけ読む。設定書込み・SAVEは行わない。
    conditions = [(count, pause) for count in (1, 3, 6, 12)
                  for pause in (0, 10, 20)]
    randomizer = random.Random(905)
    with serial.Serial('/dev/ttyUSB0', 230400, timeout=1, exclusive=True) as port:
        traced = TracedSerial(port)
        readers = {count: FixedFC3(traced, count=count) for count in (1, 3, 6, 12)}
        for cycle in range(args.iterations + 10):
            randomizer.shuffle(conditions)
            for count, pause in conditions:
                # 前要求完了後の休止。sleep中の時間は読取り所要時間に含めない。
                time.sleep(pause / 1000)
                traced.trace = {}
                start = time.perf_counter()
                error = ''
                try:
                    readers[count].read_registers()
                except Exception as exc:
                    error = repr(exc)
                if cycle >= 10:
                    rows.append(dict(traced.trace, count=count, pause_ms=pause,
                                     sequence=cycle-10, error=error,
                                     total_ms=(time.perf_counter()-start)*1000))
    # ポートを閉じてから保存し、計測中のディスクI/Oの影響を避ける。
    keys = ['count', 'pause_ms', 'sequence', 'error', 'total_ms',
            'reset_input_ms', 'reset_output_ms', 'write_ms', 'flush_ms',
            'first_byte_wait_ms', 'remaining_read_ms']
    with (args.output/'transactions.csv').open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)
    summaries = []
    for count, pause in sorted(conditions):
        summary = aggregate([r for r in rows
                             if r['count'] == count and r['pause_ms'] == pause])
        # 8N1の要求8byte＋応答(5+2N)byteの連続転送時間。
        # 実際のwire開始時刻は測っていないため、差分をセンサ遅延と断定しない。
        summary.update(count=count, pause_ms=pause,
                       wire_minimum_ms=(13+2*count)*10/230400*1000)
        summaries.append(summary)
    (args.output/'summary.json').write_text(json.dumps(summaries, indent=2))
    print(json.dumps(summaries), flush=True)


if __name__ == '__main__':
    main()
