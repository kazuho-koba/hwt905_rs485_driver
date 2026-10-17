#!/usr/bin/env python3
"""現行設定のModbus/ROS取得上限を測る。センサ設定は書き換えない。"""
import argparse
import csv
import importlib.util
import json
from pathlib import Path
import signal
import statistics
import subprocess
import time


def load_tool(name):
    """既存の通信benchmarkと診断解析を再利用する。"""
    path = Path(__file__).with_name(name+'.py')
    spec = importlib.util.spec_from_file_location(name,path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def raw_summary(rows):
    """全試行の実時間を用い、通信失敗を成功レートの分母から除外しない。"""
    valid = [r for r in rows if not r['error']]
    # N件の開始間隔はN-1個。workはserial処理と変換だけでpublishを含まない。
    periods = [float(r['period_ms']) for r in rows if r['period_ms']!='']
    out = {'samples':len(rows),'success':len(valid),'errors':len(rows)-len(valid)}
    out['request_hz'] = 1000/statistics.mean(periods) if periods else None
    out['success_fraction'] = len(valid)/len(rows) if rows else 0
    for key in ('transaction_ms','processing_ms','work_ms'):
        values = sorted(float(r[key]) for r in valid)
        if values:
            out[key] = {'mean':statistics.mean(values),'median':statistics.median(values),
                        'p95':values[max(0,__import__('math').ceil(len(values)*.95)-1)],'max':max(values)}
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--port',default='/dev/ttyUSB0')
    parser.add_argument('--baud',type=int,default=230400)
    parser.add_argument('--slave-id',type=int,default=80)
    parser.add_argument('--counts',type=int,nargs='+',default=[1,3,6,12])
    parser.add_argument('--iterations',type=int,default=1000)
    parser.add_argument('--repeats',type=int,default=2)
    parser.add_argument('--ros',action='store_true')
    parser.add_argument('--rates',type=float,nargs='+',default=[100,125,150,200])
    parser.add_argument('--duration',type=float,default=20)
    args = parser.parse_args()
    if (args.iterations<2 or args.repeats<1 or args.duration<=0 or
            any(n<1 or n>12 for n in args.counts) or any(r<=0 for r in args.rates)):
        parser.error('回数・時間・周波数は正、countは1〜12で指定してください')
    args.output.mkdir(parents=True,exist_ok=False)
    results = {'settings':{'port':args.port,'baud':args.baud,'slave_id':args.slave_id},
               'raw':[],'ros':[],
               'limits':'取得レートはセンサ内部の独立した新規測定レートの証明ではない'}
    bench = load_tool('benchmark_hwt905_modbus')
    import serial
    from modbus_tk import modbus_rtu
    # ロック可能なLinux serialを専有。既存ノード停止は事前に別途確認する。
    with serial.Serial(args.port,args.baud,timeout=.5,exclusive=True) as ser:
        master = modbus_rtu.RtuMaster(ser)
        master.set_timeout(1)
        master.set_verbose(False)
        try:
            # 型番によるRRATEの意味の違いを考慮し、ここでは生値のみ保存する。
            import modbus_tk.defines as cst
            results['sensor_registers'] = {hex(reg):int(master.execute(
                args.slave_id,cst.READ_HOLDING_REGISTERS,reg,1)[0]) for reg in (3,31,116)}
            for count in args.counts:
                for trial in range(args.repeats):
                    print('RAW count={} trial={}'.format(count,trial+1),flush=True)
                    rows = bench.run_case(master,args.slave_id,52,count,args.iterations,30,0)
                    path = args.output/'raw_{}_{}.csv'.format(count,trial+1)
                    with path.open('x',newline='') as stream:
                        writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
                        writer.writeheader()
                        writer.writerows(rows)
                    result = raw_summary(rows)
                    result.update(register_count=count,trial=trial+1,csv=str(path))
                    results['raw'].append(result)
                    print(json.dumps(result),flush=True)
        finally:
            master.close()
    if args.ros:
        # ros2 run wrapperを避け、実nodeのPIDへSIGINTを届ける。サービスは起動しない。
        from ament_index_python.packages import get_package_prefix
        node = Path(get_package_prefix('hwt905_rs485_driver'))/'lib/hwt905_rs485_driver/hwt905_imu_node'
        analyzer = load_tool('analyze_imu_timing')
        for rate in args.rates:
            for trial in range(args.repeats):
                path = args.output/'ros_{}_{}.csv'.format(rate,trial+1)
                command=[str(node),'--ros-args','-p','port:='+args.port,'-p','baud:='+str(args.baud),
                         '-p','slave_id:='+str(args.slave_id),'-p','poll_hz:='+str(float(rate)),
                         '-p','recover_small_overrun:=true','-p','timing_diagnostics:=true',
                         '-p','timing_csv:='+str(path)]
                print('ROS rate={} trial={}'.format(rate,trial+1),flush=True)
                with path.with_suffix('.log').open('x') as log:
                    proc=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
                    try:
                        end=time.monotonic()+args.duration
                        while proc.poll() is None and time.monotonic()<end:
                            time.sleep(.1)
                    finally:
                        if proc.poll() is None:
                            proc.send_signal(signal.SIGINT)
                        # 停止できなければ例外で中止。次のserial利用試行を開始しない。
                        proc.wait(timeout=15)
                if proc.returncode!=0:
                    raise RuntimeError('driver終了失敗: '+str(proc.returncode)+' '+str(path))
                result=analyzer.summarize(path,boundaries=(5,10))
                results['ros'].append({'target_hz':rate,'trial':trial+1,'csv':str(path),'summary':result})
                print(json.dumps({'target':rate,'trial':trial+1,
                    'actual_hz':result.get('successful_cycles_hz'),'errors':result['read_errors']}),flush=True)
    (args.output/'summary.json').write_text(json.dumps(results,indent=2,ensure_ascii=False))
    print('SAVED '+str(args.output/'summary.json'),flush=True)


if __name__=='__main__':
    main()
