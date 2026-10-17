#!/usr/bin/env python3
"""管理者が実行するUSB転送取得。CH341アダプタ以外のログは保存しない。"""
import argparse
import json
import os
from pathlib import Path
import pwd
import select
import signal
import subprocess
import sys
import time


def target_event(line,bus,device):
    """usbmonのendpoint欄だけで対象を判定し、他デバイスのpayloadを保存しない。"""
    fields=line.split()
    if len(fields)<4:
        return False
    endpoint=fields[3].split(':')
    try:
        return len(endpoint)==4 and int(endpoint[1])==bus and int(endpoint[2])==device
    except ValueError:
        return False


def probe_command(user,trace,output,iterations):
    """root専用のUSB監視と、ユーザー環境のserial試験を分離する。"""
    if not user or user=='root':
        raise ValueError('sudo実行元ユーザーまたは--probe-userを指定してください')
    return ['/usr/sbin/runuser','-u',user,'--','/usr/bin/python3',str(trace),
            '--output',str(output),'--iterations',str(iterations)]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--iterations',type=int,default=300)
    parser.add_argument('--probe-user',default=os.environ.get('SUDO_USER',''),
                        help='センサ試験を行うユーザー。既定はsudo実行元')
    args=parser.parse_args()
    if os.geteuid()!=0:
        parser.error('USB監視のためsudoで実行してください。パスワードを共有する必要はありません')
    try:
        account=pwd.getpwnam(args.probe_user)
        command=probe_command(args.probe_user,Path(__file__).with_name('trace_hwt905_transport.py'),
                              args.output/'trace',args.iterations)
        # センサ設定に触れる前に、user-siteの通信依存と実行権限を確認する。
        subprocess.run(['/usr/sbin/runuser','-u',args.probe_user,'--','/usr/bin/python3',
                        '-c','import serial,modbus_tk'],check=True)
    except (KeyError,ValueError,subprocess.CalledProcessError) as exc:
        parser.error('probeユーザー環境の確認失敗: '+str(exc))
    # ttyUSB0を収容するUSB device親を辿り、型番を確認して別デバイス操作を防ぐ。
    path=Path('/sys/class/tty/ttyUSB0/device').resolve()
    parents=[path]+list(path.parents)
    device_path=next((p for p in parents if (p/'idVendor').is_file()),None)
    if device_path is None or (device_path/'idVendor').read_text().strip()!='1a86' or (device_path/'idProduct').read_text().strip()!='7523':
        raise RuntimeError('ttyUSB0が想定したCH341アダプタではありません')
    bus=int((device_path/'busnum').read_text())
    device=int((device_path/'devnum').read_text())
    monitor=Path('/sys/kernel/debug/usb/usbmon')/(str(bus)+'u')
    if not monitor.is_file():
        raise RuntimeError('usbmonがありません。管理者がsudo modprobe usbmonを実行して再試行してください')
    args.output.mkdir(parents=True,exist_ok=False)
    # 今回新規作成した結果directoryだけをユーザー所有にする。
    # 既存workspaceやデバイスの権限は変更しない。
    os.chown(args.output,account.pw_uid,account.pw_gid)
    trace=Path(__file__).with_name('trace_hwt905_transport.py')
    probe=None
    capture=None
    try:
        capture=subprocess.Popen(['cat',str(monitor)],stdout=subprocess.PIPE,stderr=subprocess.PIPE)
        with (args.output/'probe.log').open('x') as probe_log, (args.output/'usbmon.txt').open('x') as output:
            probe=subprocess.Popen(command,stdout=probe_log,stderr=subprocess.STDOUT)
            pending=b''
            drain_until=None
            while True:
                if probe.poll() is not None and drain_until is None:
                    drain_until=time.monotonic()+.5
                if drain_until is not None and time.monotonic()>=drain_until:
                    break
                readable,_,_=select.select([capture.stdout],[],[],.1)
                if readable:
                    # TextIO.readlineとselectを混ぜると内部bufferの行を取り残す。
                    # fdから塊で読み、完全な行だけ分割して対象deviceへ絞る。
                    chunk=os.read(capture.stdout.fileno(),65536)
                    if not chunk:
                        raise RuntimeError('usbmon取得が終了しました')
                    pending+=chunk
                    lines=pending.split(b'\n')
                    pending=lines.pop()
                    for raw in lines:
                        line=raw.decode('ascii',errors='replace')
                        if target_event(line,bus,device):
                            output.write(line+'\n')
            if probe.returncode:
                raise RuntimeError('probeが失敗しました: '+str(args.output/'probe.log'))
    finally:
        # 取得スクリプト終了時もセンサ復元を待つ。既存ROSやサービスには触れない。
        if probe is not None and probe.poll() is None:
            probe.send_signal(signal.SIGINT)
            probe.wait(timeout=30)
        if capture is not None and capture.poll() is None:
            capture.send_signal(signal.SIGINT)
            capture.wait(timeout=10)
    (args.output/'usb_device.json').write_text(json.dumps({'bus':bus,'device':device,
        'sysfs':str(device_path),'filtered':True},indent=2))
    print('保存完了: '+str(args.output))


if __name__=='__main__':
    main()
