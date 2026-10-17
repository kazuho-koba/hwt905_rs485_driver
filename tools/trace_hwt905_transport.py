#!/usr/bin/env python3
"""Modbusを変えずserial呼出し時間を分解し、flush省略を試験する。"""
import argparse
import csv
import json
from pathlib import Path
import statistics
import time

from compare_hwt905_moddelay import access


class TracedSerial:
    """pyserialを委譲し、既存modbus_tkのCRC・応答検査をそのまま使う。

    readを先頭1byteと残りに分割するため、計測自体の負荷は小さいがゼロではない。
    先頭byte時刻はホストでread完了した時刻で、wire上の先頭到着時刻ではない。
    """
    def __init__(self, serial, skip_flush=False):
        object.__setattr__(self,'serial',serial)
        object.__setattr__(self,'skip_flush',skip_flush)
        object.__setattr__(self,'trace',{})

    def __getattr__(self, key):
        return getattr(self.serial,key)

    def __setattr__(self,key,value):
        if key in ('serial','skip_flush','trace'):
            object.__setattr__(self,key,value)
        else:
            setattr(self.serial,key,value)

    def timed(self,name,operation):
        start=time.perf_counter()
        result=operation()
        self.trace[name]=(time.perf_counter()-start)*1000
        return result

    def reset_input_buffer(self):
        return self.timed('reset_input_ms',self.serial.reset_input_buffer)

    def reset_output_buffer(self):
        return self.timed('reset_output_ms',self.serial.reset_output_buffer)

    def write(self,data):
        return self.timed('write_ms',lambda:self.serial.write(data))

    def flush(self):
        # 省略はprobe内だけ。通常driverもセンサ設定もこの比較では変更しない。
        return self.timed('flush_ms',lambda:None) if self.skip_flush else self.timed('flush_ms',self.serial.flush)

    def read(self,size=1):
        first=self.timed('first_byte_wait_ms',lambda:self.serial.read(1))
        if not first or size<=1:
            return first
        tail=self.timed('remaining_read_ms',lambda:self.serial.read(size-1))
        return first+tail


def aggregate(rows):
    """成功例の各host処理時間を集計。失敗数は別に必ず残す。"""
    good=[r for r in rows if not r['error']]
    result={'samples':len(rows),'errors':len(rows)-len(good)}
    for key in ('total_ms','reset_input_ms','reset_output_ms','write_ms',
                'flush_ms','first_byte_wait_ms','remaining_read_ms'):
        values=sorted(r[key] for r in good if key in r)
        if values:
            result[key]={'mean':statistics.mean(values),'median':statistics.median(values),
                         'p95':values[max(0,__import__('math').ceil(len(values)*.95)-1)],'max':max(values)}
    if good:
        result['total_work_ceiling_hz']=1000/result['total_ms']['mean']
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--iterations',type=int,default=500)
    args=parser.parse_args()
    if args.iterations<1:
        parser.error('iterationsは正の値にしてください')
    args.output.mkdir(parents=True,exist_ok=False)
    port,baud,slave='/dev/ttyUSB0',230400,80
    original=access(port,baud,slave)
    import serial
    from modbus_tk import modbus_rtu
    import modbus_tk.defines as cst
    results={'original_moddelay_us':original,'conditions':[],'restored':False}
    try:
        for delay in (3000,2000,1000):
            access(port,baud,slave,delay)
            for skip in (False,True):
                print('TRACE delay={} skip_flush={}'.format(delay,skip),flush=True)
                with serial.Serial(port,baud,timeout=.5,exclusive=True) as ser:
                    traced=TracedSerial(ser,skip)
                    master=modbus_rtu.RtuMaster(traced)
                    master.set_timeout(1)
                    rows=[]
                    try:
                        for i in range(20+args.iterations):
                            traced.trace={}
                            start=time.perf_counter()
                            error=''
                            try:
                                master.execute(slave,cst.READ_HOLDING_REGISTERS,52,12)
                            except Exception as exc:
                                error=repr(exc)
                            if i>=20:
                                rows.append(dict(traced.trace,sequence=i-20,error=error,
                                                 total_ms=(time.perf_counter()-start)*1000))
                    finally:
                        master.close()
                # 計測中のディスクI/Oを避け、serialを閉じた後に保存する。
                path=args.output/('trace_{}_{}.csv'.format(delay,'no_flush' if skip else 'flush'))
                keys=['sequence','error','total_ms','reset_input_ms','reset_output_ms',
                      'write_ms','flush_ms','first_byte_wait_ms','remaining_read_ms']
                with path.open('x',newline='') as stream:
                    writer=csv.DictWriter(stream,fieldnames=keys)
                    writer.writeheader()
                    writer.writerows(rows)
                summary=aggregate(rows)
                summary.update(delay_us=delay,skip_flush=skip,csv=str(path))
                results['conditions'].append(summary)
                print(json.dumps(summary),flush=True)
    finally:
        try:
            results['restored_moddelay_us']=access(port,baud,slave,original)
            results['restored']=True
        finally:
            (args.output/'summary.json').write_text(json.dumps(results,indent=2))


if __name__=='__main__':
    main()
