"""オフライン比較で既知の時刻差と無励振区間を判定できるか確認する。"""

import numpy as np

from hwt905_rs485_driver.compare_imu_timestamps import best_lag


def test_find_known_offset_on_different_sampling_grids():
    oak = np.arange(0, 3, .008)
    wit = np.arange(0, 3, .010)
    grid = np.arange(.2, 2.8, .001)

    def wave(t):
        return np.exp(-((t-1.1)/.14)**2) + .4 * np.exp(-((t-1.55)/.26)**2)

    result = best_lag(oak, wave(oak), wit + .023, wave(wit), grid, 150)

    assert result['lag_ms'] == 23
    assert result['correlation'] > .999


def test_static_data_does_not_produce_offset():
    stamp = np.arange(0, 3, .010)
    wave = np.full_like(stamp, .01)

    assert best_lag(stamp, wave, stamp, wave, stamp[20:-20], 100) is None
