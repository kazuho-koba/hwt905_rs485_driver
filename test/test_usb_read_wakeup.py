"""時計周期の復元と、単一の要求/正常応答の対応付けを検証する。"""
import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location('wakeup', Path(__file__).parents[1]/'tools/analyze_usb_read_wakeup.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_clock_wrap(tmp_path):
    path = tmp_path/'usbmon.txt'
    reply = '500318'+'00'*24+'0000'
    path.write_text('a 4095999000 S Bo:1:7:2 -115 8 = 50030034000c0980\n'
                    'a 4095999100 C Bo:1:7:2 0 8\n'
                    'b 1000 C Bi:1:7:2 0 29 = '+reply+'\n')
    rows = module.usb_transactions(path, 8191*10**9)
    assert len(rows) == 1
    assert rows[0]['in_ns']-rows[0]['out_ns'] == 1900000
    assert rows[0]['in_ns'] == 8192*10**9+1000000
