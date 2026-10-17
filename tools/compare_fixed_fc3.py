#!/usr/bin/env python3
"""同じserial・同じ12registerで従来/固定FC3をABBA比較する。sensor設定を書かない。"""
import argparse
import csv
import json
from pathlib import Path
import statistics
import sys
import time

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from hwt905_rs485_driver.fixed_fc3 import FixedFC3
from trace_hwt905_transport import TracedSerial,aggregate


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',default='/dev/ttyUSB0')
    parser.add_argument('--iterations',type=int,default=1000)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.iterations<1:
        parser.error('iterationsは正の値にしてください')
    import serial
    from modbus_tk import modbus_rtu
    import modbus_tk.defines as cst
    args.output.mkdir(parents=True,exist_ok=False)
    summaries=[]
    # 同一portを1回だけ開き、両readerが交互に排他的に使用する。
    with serial.Serial(args.port,230400,timeout=1,exclusive=True) as ser:
        traced=TracedSerial(ser)
        master=modbus_rtu.RtuMaster(traced)
        master.set_timeout(1)
        fixed=FixedFC3(traced)
        for label,fast in [('A1',False),('B1',True),('B2',True),('A2',False)]:
            rows=[]
            for i in range(50+args.iterations):
                traced.trace={}
                start=time.perf_counter()
                error=''
                try:
                    data=fixed.read_registers() if fast else master.execute(80,cst.READ_HOLDING_REGISTERS,52,12)
                    if len(data)!=12:
                        raise ValueError('12項目以外の応答')
                except Exception as exc:
                    error=repr(exc)
                total=(time.perf_counter()-start)*1000
                if i>=50:
                    rows.append(dict(traced.trace,sequence=i-50,error=error,total_ms=total))
            summary=aggregate(rows)
            # 受信後のCRC/parse等を含む残余。serial各段階との差で近似し、純CPU時間ではない。
            good=[r for r in rows if not r['error']]
            summary['residual_mean_ms']=statistics.mean(r['total_ms']-sum(r.get(k,0) for k in ['reset_input_ms','reset_output_ms','write_ms','flush_ms','first_byte_wait_ms','remaining_read_ms']) for r in good) if good else None
            summary['label']=label
            summary['fixed_fc3']=fast
            summaries.append(summary)
            with (args.output/(label+'.csv')).open('x',newline='') as f:
                writer=csv.DictWriter(f,fieldnames=['sequence','error','total_ms','reset_input_ms','reset_output_ms','write_ms','flush_ms','first_byte_wait_ms','remaining_read_ms'])
                writer.writeheader()
                writer.writerows(rows)
            print(json.dumps(summary),flush=True)
        master.close()
    (args.output/'summary.json').write_text(json.dumps(summaries,indent=2))


if __name__=='__main__':
    main()
