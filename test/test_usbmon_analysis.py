"""要求/応答対応と遅延条件の判定を合成USBログで検証する。"""
import importlib.util
from pathlib import Path


def test_usb_timing(tmp_path):
    spec=importlib.util.spec_from_file_location('usb_analysis',Path(__file__).parents[1]/'tools/analyze_hwt905_usbmon.py')
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    path=tmp_path/'usb.txt'
    reply='500318'+'00'*26
    path.write_text('a 100 S Bo:1:007:2 -115 8 = 5006007403e80000\n'
        'b 200 S Bo:1:007:2 -115 8 = 50030034000c0000\n'
        'b 300 C Bo:1:007:2 0 8 >\n'
        'c 7000 C Bi:1:007:2 0 29 = '+reply+'\n')
    summary,rows=module.analyze(path)
    assert summary['matched']==1 and summary['unmatched']==0
    assert rows[0]['delay_us']==1000
    assert rows[0]['out_complete_to_in_complete_ms']==6.7
