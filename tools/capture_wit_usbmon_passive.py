#!/usr/bin/env python3
"""対象WitアダプタのUSBイベントだけを受動取得する。センサを開かない。"""
import argparse
import json
import os
from pathlib import Path
import select
import signal
import time

from collect_hwt905_usbmon import target_event


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=600)
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error('secondsは正の値が必要です')
    if os.geteuid() != 0:
        parser.error('usbmonの読取りにはsudoが必要です')
    path = Path('/sys/class/tty/ttyUSB0/device').resolve()
    device_path = next((p for p in [path]+list(path.parents)
                        if (p/'idVendor').is_file()), None)
    if (device_path is None or
        (device_path/'idVendor').read_text().strip() != '1a86' or
        (device_path/'idProduct').read_text().strip() != '7523'):
        parser.error('ttyUSB0が想定したCH341ではありません')
    bus = int((device_path/'busnum').read_text())
    device = int((device_path/'devnum').read_text())
    monitor = Path('/sys/kernel/debug/usb/usbmon')/(str(bus)+'u')
    args.output.mkdir(parents=True, exist_ok=False)
    # 所有権・カーネル設定・センサ設定は変更しない。既存ログも上書きしない。
    stopped = [False]
    def stop(_signum, _frame):
        stopped[0] = True
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    metadata = dict(bus=bus, device=device, sysfs=str(device_path),
                    mono_start_s=time.monotonic(), wall_start_s=time.time(),
                    clock_note='usbmon時刻との対応は解析時に検証する。wall時計とは直接比較しない')
    (args.output/'capture.json').write_text(json.dumps(metadata, indent=2))
    deadline = time.monotonic()+args.seconds
    pending = b''
    # O_NONBLOCKとselectで終了要求を定期確認。別デバイスのpayloadは保存しない。
    fd = os.open(str(monitor), os.O_RDONLY | os.O_NONBLOCK)
    print('監視開始: '+str(args.output), flush=True)
    try:
        with (args.output/'usbmon.txt').open('x') as output:
            while not stopped[0] and time.monotonic() < deadline:
                if not select.select([fd], [], [], .2)[0]:
                    continue
                try:
                    chunk = os.read(fd, 65536)
                except BlockingIOError:
                    continue
                if not chunk:
                    raise RuntimeError('usbmonの読取りが終了しました')
                pending += chunk
                lines = pending.split(b'\n')
                pending = lines.pop()
                for raw in lines:
                    line = raw.decode('ascii', errors='replace')
                    if target_event(line, bus, device):
                        output.write(line+'\n')
    finally:
        os.close(fd)
        metadata.update(mono_end_s=time.monotonic(), wall_end_s=time.time(),
                        incomplete_tail_bytes=len(pending))
        (args.output/'capture.json').write_text(json.dumps(metadata, indent=2))
    print('監視終了', flush=True)


if __name__ == '__main__':
    main()
