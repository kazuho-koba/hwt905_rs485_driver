#!/usr/bin/env python3
"""usbmonとserial復帰ログを同じ単調時計に合わせ、応答ごとの遅延を比較する。"""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path
import statistics


def usb_transactions(path, reference_ns):
    """Linux 5.10のtext時刻は秒の下位12bit。4096秒周期を復元する。

    単一masterのFC3/12項目と29byteの一括応答のみ対応付ける。
    欠落・分割・不正statusは採用せず、Python側の未対応数で検出する。
    """
    period = 4096 * 10**9
    previous = reference_ns
    pending = None
    result = []
    for line in Path(path).read_text().splitlines():
        fields = line.split()
        if len(fields) < 6:
            continue
        raw = int(fields[1])*1000
        # 時計の基準を任意のoffsetでfitしない。既知の周期の整数倍のみ補う。
        stamp = raw + round((previous-raw)/period)*period
        previous = stamp
        data = b''
        if ' = ' in line:
            try:
                data = bytes.fromhex(line.split(' = ',1)[1])
            except ValueError:
                continue
        kind, endpoint = fields[2:4]
        if kind == 'S' and endpoint.startswith('Bo:') and data == bytes.fromhex('50030034000c0980'):
            pending = dict(urb=fields[0], submit_ns=stamp)
        elif kind == 'C' and endpoint.startswith('Bo:') and pending and pending['urb'] == fields[0] and fields[4] == '0':
            pending['out_ns'] = stamp
        elif kind == 'C' and endpoint.startswith('Bi:') and fields[4] == '0' and len(data) == 29 and data[:3] == b'\x50\x03\x18' and pending:
            if 'out_ns' in pending:
                result.append(dict(pending, in_ns=stamp, data=data.hex()))
            pending = None
    return result


def stats(values):
    values = sorted(values)
    if not values:
        return None
    return dict(mean=statistics.mean(values), median=statistics.median(values),
                p95=values[math.ceil(.95*len(values))-1],
                p99=values[math.ceil(.99*len(values))-1], max=max(values))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial', type=Path)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    capture = json.loads((args.capture/'capture.json').read_text())
    transactions = usb_transactions(args.capture/'usbmon.txt', int(capture['mono_start_s']*1e9))
    ends = [r['in_ns'] for r in transactions]
    rows = []
    missing = 0
    used = set()
    for path in args.trial.glob('serial_*.csv'):
        write_start = None
        with path.open() as stream:
            for row in csv.DictReader(stream):
                if row['operation'] == 'write':
                    write_start = int(row['start_ns']) if row['data'] == '50030034000c0980' else None
                    continue
                if row['operation'] != 'read' or len(row['data']) != 58:
                    continue
                start, end = int(row['start_ns']), int(row['end_ns'])
                index = bisect.bisect_right(ends, end)-1
                # write後にスレッドが遅れるとread呼出し前にUSB受信済みの場合もある。
                # これを欠落扱いせず、対応する要求送信開始から復帰までを許容する。
                if index < 0 or write_start is None or transactions[index]['submit_ns'] < write_start or transactions[index]['data'] != row['data'] or index in used:
                    missing += 1
                    continue
                used.add(index)
                tx = transactions[index]
                rows.append(dict(start_ns=start, end_ns=end,
                                 usb_to_read_ms=(end-tx['in_ns'])/1e6,
                                 usb_transport_ms=(tx['in_ns']-tx['out_ns'])/1e6,
                                 read_ms=(end-start)/1e6))
    rows.sort(key=lambda r:r['start_ns'])
    summaries = []
    for stage in json.loads((args.trial/'stages.json').read_text()):
        if 'warmup' in stage['label']:
            continue
        # 条件切替・起動の最初10秒を除外し、各条件の有効区間だけを集計。
        group = [r for r in rows if stage['start_ns']+10*10**9 <= r['start_ns'] < stage['end_ns']]
        starts = [r['start_ns'] for r in group]
        gaps = [(b-a)/1e6 for a,b in zip(starts,starts[1:])]
        summary = dict(label=stage['label'], samples=len(group),
                       read_start_hz=(len(starts)-1)*1e9/(starts[-1]-starts[0]) if len(starts)>1 else None,
                       start_interval_ms=stats(gaps))
        for key in ('usb_to_read_ms','usb_transport_ms','read_ms'):
            summary[key] = stats([r[key] for r in group])
        summaries.append(summary)
    result = dict(matched=len(rows), unmatched_python_reads=missing,
                  unused_usb_transactions=len(transactions)-len(used), stages=summaries)
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/'summary.json').write_text(json.dumps(result,indent=2))
    if rows:
        with (args.output/'matched.csv').open('x',newline='') as stream:
            writer = csv.DictWriter(stream,fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    print(json.dumps(result,indent=2))


if __name__ == '__main__':
    main()
