"""モックModbusで書込み先・読み戻し・安全範囲を確認する。"""
import importlib.util
from pathlib import Path
import pytest


def test_delay_writes_and_range():
    pytest.importorskip('modbus_tk')
    spec=importlib.util.spec_from_file_location('compare',Path(__file__).parents[1]/'tools/compare_hwt905_moddelay.py')
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    class Master:
        value=3000
        writes=[]
        def execute(self,slave,function,address,count=0,output_value=None):
            if output_value is not None:
                self.writes.append((address,output_value))
                if address==0x74:
                    self.value=output_value
            return (self.value,)
    master=Master()
    assert module.change_delay(master,80,2000)==2000
    assert master.writes==[(0x69,0xB588),(0x74,2000)]
    assert module.change_delay(master,80,3000)==3000
    with pytest.raises(ValueError):
        module.change_delay(master,80,0)
