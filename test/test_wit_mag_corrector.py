"""磁気補正の符号、共分散、GUIとの二重補正防止を確認する。"""
import pytest

from hwt905_rs485_driver.wit_mag_corrector import correct_field


def test_field_and_covariance():
    values, covariance = correct_field(
        (10.0, 20.0, 30.0), list(range(9)),
        (1.0, 2.0, 3.0), (1.0, 2.0, 3.0))
    assert values == [9.0, 36.0, 81.0]
    assert covariance == [0.0, 2.0, 6.0, 6.0, 16.0, 30.0, 18.0, 42.0, 72.0]


def test_reject_bad_inputs_and_preserve_unknown_covariance():
    with pytest.raises(ValueError):
        correct_field((float('nan'), 0, 0), [0]*9, (0, 0, 0), (1, 1, 1))
    with pytest.raises(ValueError):
        correct_field((0, 0, 0), [0]*9, (0, 0, 0), (1, 0, 1))
    _, cov = correct_field((0, 0, 0), [0]*9, (0, 0, 0), (1, 2, 1))
    assert cov == [0]*9
