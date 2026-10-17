"""実機不要で上限benchmarkの集計を検証する。"""
import importlib.util
from pathlib import Path
import pytest


def test_summary():
    spec=importlib.util.spec_from_file_location('max_rate',Path(__file__).parents[1]/'tools/measure_hwt905_max_rate.py')
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    rows=[{'error':'','period_ms':'','transaction_ms':7,'processing_ms':1,'work_ms':8},
          {'error':'','period_ms':10,'transaction_ms':7,'processing_ms':1,'work_ms':8},
          {'error':'failure','period_ms':20}]
    out=module.raw_summary(rows)
    assert out['request_hz']==pytest.approx(1000/15)
    assert out['success']==2 and out['errors']==1
    assert out['work_ms']['mean']==8
