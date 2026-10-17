"""有界な位相回復。時刻と周期は単調時計の秒で指定する。"""


def next_deadline(previous, now, period, recover=False):
    """小さな超過は位相を維持し、1周期以上の超過は追いかけない。

    recover=Falseは従来の動作。Trueでも測定の複製・補間はせず、次の
    実Modbus読み取りを早めるだけ。長時間stallや恒常的過負荷は回復できない。
    """
    deadline = previous + period
    if now > deadline and (not recover or now - deadline >= period):
        return now
    return deadline
