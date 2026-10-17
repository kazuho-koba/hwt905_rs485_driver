#!/usr/bin/env python3
"""対象adapterのusbmonから12レジスタ要求と応答の時間を集計する。"""
import argparse
import csv
import json
from pathlib import Path
import statistics


def analyze(path, initial_delay=3000):
    """単一master・逐次要求を前提に、Bulk OUTと次の正しい長さの応答を対応付ける。

    USB完了時刻はRS485線上の送受信時刻ではない。分割受信は成功と見なさず
    unmatchedとして明示する。今回は29byte応答が単一URBで届くかも確認する。
    """
    pending=None
    delay=initial_delay
    rows=[]
    unmatched=0
    wrap=0
    previous=None
    for line in Path(path).read_text().splitlines():
        fields=line.split()
        if len(fields)<6:
            continue
        raw_time=int(fields[1])
        if previous is not None and raw_time<previous and previous-raw_time>2**31:
            wrap+=2**32
        previous=raw_time
        stamp=raw_time+wrap
        kind,endpoint=fields[2:4]
        data=b''
        if ' = ' in line:
            try:
                data=bytes.fromhex(line.split(' = ',1)[1].strip())
            except ValueError:
                continue
        if kind=='S' and endpoint.startswith('Bo:') and len(data)>=8 and data[0]==80:
            if data[1]==6 and data[2:4]==b'\x00\x74':
                delay=int.from_bytes(data[4:6],'big')
            elif data[1]==3 and data[2:6]==b'\x00\x34\x00\x0c':
                if pending is not None:
                    unmatched+=1
                pending={'urb':fields[0],'delay_us':delay,'submit_us':stamp}
        elif kind=='C' and endpoint.startswith('Bo:') and pending and pending['urb']==fields[0]:
            pending['out_complete_us']=stamp
        elif kind=='C' and endpoint.startswith('Bi:') and len(data)==29 and data[:3]==b'\x50\x03\x18' and pending:
            if 'out_complete_us' in pending:
                rows.append({'delay_us':pending['delay_us'],
                    'out_submit_to_complete_ms':(pending['out_complete_us']-pending['submit_us'])/1000,
                    'out_complete_to_in_complete_ms':(stamp-pending['out_complete_us'])/1000,
                    'out_submit_to_in_complete_ms':(stamp-pending['submit_us'])/1000,
                    'reply_bytes':len(data)})
            else:
                unmatched+=1
            pending=None
    if pending is not None:
        unmatched+=1
    summary={'matched':len(rows),'unmatched':unmatched,'conditions':[]}
    for value in sorted({r['delay_us'] for r in rows},reverse=True):
        group=[r for r in rows if r['delay_us']==value]
        result={'delay_us':value,'count':len(group)}
        for key in ('out_submit_to_complete_ms','out_complete_to_in_complete_ms','out_submit_to_in_complete_ms'):
            values=sorted(r[key] for r in group)
            result[key]={'mean':statistics.mean(values),'median':statistics.median(values),
                'p95':values[max(0,__import__('math').ceil(len(values)*.95)-1)],'max':max(values)}
        summary['conditions'].append(result)
    return summary,rows


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('usbmon',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    summary,rows=analyze(args.usbmon)
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2))
    if rows:
        with (args.output/'transactions.csv').open('x',newline='') as stream:
            writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    main()
