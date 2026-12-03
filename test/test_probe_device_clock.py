"""暦未設定の時計変換と、不連続な時刻を採用しない判定を検証する。"""

from hwt905_rs485_driver.probe_device_clock import align, clock_coordinate


def test_relative_clock_rolls_over_second():
    kind, before = clock_coordinate([0, 0x130A, 0x0D28, 999])
    _, after = clock_coordinate([0, 0x130A, 0x0E28, 0])

    assert kind == 'relative_day'
    assert after - before == 1_000_000


def test_alignment_estimates_offset_and_rejects_clock_reset():
    rows = []
    offset = 1_700_000_000_000_000_000
    for i in range(6):
        sample = i * 10_000_000
        rows.append({
            'device_ns': sample, 'clock_kind': 'relative_day',
            'os_start_ns': offset + sample - 1000, 'os_end_ns': offset + sample + 1000,
            'mono_start_ns': sample, 'mono_end_ns': sample + 2000,
        })

    result = align(rows[:4], rows)
    assert result['offset_ns'] == offset
    assert result['held_out_abs_midpoint_residual_ms']['max'] == 0
    rows[-1]['device_ns'] = 0
    assert align(rows[:4], rows)['state'] == 'device_clock_reversed'
