"""センサ不要で境界条件と位相回復を確認する。"""
from hwt905_rs485_driver.period_schedule import next_deadline


def test_small_overrun():
    assert next_deadline(1.0, 1.012, .01, False) == 1.012
    assert next_deadline(1.0, 1.012, .01, True) == 1.01


def test_large_overrun():
    assert next_deadline(1.0, 1.1, .01, True) == 1.1


def test_no_overrun():
    assert next_deadline(1.0, 1.008, .01, True) == 1.01
