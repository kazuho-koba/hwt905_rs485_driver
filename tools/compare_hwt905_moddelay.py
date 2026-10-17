#!/usr/bin/env python3
"""MODDELAYを一時変更して既存上限試験を反復し、最後に元の値へ戻す。"""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import time


def change_delay(master, slave, value):
    """FC6でKEYとMODDELAYだけ書く。SAVE/baud/校正レジスタには触れない。"""
    import modbus_tk.defines as cst
    if not 1000 <= value <= 3000:
        raise ValueError('今回の試験では1000〜3000 usだけ許可します')
    current = int(master.execute(slave,cst.READ_HOLDING_REGISTERS,0x74,1)[0])
    if current != value:
        master.execute(slave,cst.WRITE_SINGLE_REGISTER,0x69,output_value=0xB588)
        time.sleep(.1)
        master.execute(slave,cst.WRITE_SINGLE_REGISTER,0x74,output_value=value)
        time.sleep(.1)
    actual = int(master.execute(slave,cst.READ_HOLDING_REGISTERS,0x74,1)[0])
    if actual != value:
        raise RuntimeError('MODDELAY読み戻し不一致: '+str(actual))
    return actual


def access(port, baud, slave, value=None):
    """子のdriverがserialを閉じてから設定用接続を短時間だけ開く。"""
    import serial
    from modbus_tk import modbus_rtu
    import modbus_tk.defines as cst
    with serial.Serial(port,baud,timeout=.5,exclusive=True) as ser:
        master=modbus_rtu.RtuMaster(ser)
        master.set_timeout(1)
        try:
            if value is None:
                return int(master.execute(slave,cst.READ_HOLDING_REGISTERS,0x74,1)[0])
            return change_delay(master,slave,value)
        finally:
            master.close()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--port',default='/dev/ttyUSB0')
    parser.add_argument('--baud',type=int,default=230400)
    parser.add_argument('--slave-id',type=int,default=80)
    parser.add_argument('--iterations',type=int,default=1000)
    parser.add_argument('--repeats',type=int,default=2)
    parser.add_argument('--duration',type=float,default=15)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    original=access(args.port,args.baud,args.slave_id)
    # 範囲外の元値を持つ機器は今回の試験対象とせず、書込み前に止める。
    if not 1000<=original<=3000:
        raise RuntimeError('想定外の元MODDELAY: '+str(original))
    result={'original_moddelay_us':original,'conditions':[],'restored':False}
    script=Path(__file__).with_name('measure_hwt905_max_rate.py')
    try:
        for delay in (3000,2000,1000):
            actual=access(args.port,args.baud,args.slave_id,delay)
            print('MODDELAY={} us verified'.format(actual),flush=True)
            folder=args.output/('delay_'+str(delay))
            command=['python3',str(script),'--output',str(folder),'--port',args.port,
                '--baud',str(args.baud),'--slave-id',str(args.slave_id),'--counts','12',
                '--iterations',str(args.iterations),'--repeats',str(args.repeats),
                '--ros','--rates','100','200','--duration',str(args.duration)]
            # 専用groupだけを制御し、SSH接続と復元処理を終了まで維持する。
            proc=subprocess.Popen(command,start_new_session=True)
            try:
                code=proc.wait()
            finally:
                if proc.poll() is None:
                    os.killpg(proc.pid,signal.SIGINT)
                    proc.wait(timeout=30)
            if code:
                raise RuntimeError('試験失敗: '+str(code))
            result['conditions'].append({'delay_us':delay,
                'measurement':json.loads((folder/'summary.json').read_text())})
            (args.output/'comparison.json').write_text(json.dumps(result,indent=2))
    finally:
        # 通常終了も例外も復元を試み、読み戻し結果を残す。永続SAVEは行わない。
        try:
            result['restored_moddelay_us']=access(args.port,args.baud,args.slave_id,original)
            result['restored']=True
        except Exception as exc:
            result['restore_error']=str(exc)
            raise
        finally:
            (args.output/'comparison.json').write_text(json.dumps(result,indent=2))
    print('RESTORED MODDELAY='+str(original),flush=True)


if __name__=='__main__':
    main()
