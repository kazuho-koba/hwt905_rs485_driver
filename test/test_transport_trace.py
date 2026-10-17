"""serial委譲とsplit readを、実機なしで検証する。"""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).parents[1]/'tools'))
from trace_hwt905_transport import TracedSerial, aggregate
from collect_hwt905_usbmon import target_event, probe_command


def test_split_read_and_flush():
    class Serial:
        timeout=1
        flushed=0
        sizes=[]
        def read(self,size):
            self.sizes.append(size)
            return b'x'*size
        def flush(self):
            self.flushed+=1
    serial=Serial()
    traced=TracedSerial(serial)
    traced.timeout=2
    assert serial.timeout==2
    assert traced.read(29)==b'x'*29
    assert serial.sizes==[1,28]
    traced.flush()
    assert serial.flushed==1
    traced.skip_flush=True
    traced.flush()
    assert serial.flushed==1
    result=aggregate([dict(traced.trace,total_ms=5,error=''),{'error':'CRC'}])
    assert result['errors']==1
    assert result['total_work_ceiling_hz']==200


def test_usb_filter():
    assert target_event('abcd 12345 C Bi:1:004:2 0 29 = 5003',1,4)
    assert not target_event('abcd 12345 C Bi:1:005:2 0 29 = 5003',1,4)
    assert not target_event('malformed',1,4)


def test_probe_runs_as_user():
    import pytest
    command=probe_command('nvidia','trace.py','output',300)
    assert command[:6]==['/usr/sbin/runuser','-u','nvidia','--','/usr/bin/python3','trace.py']
    with pytest.raises(ValueError):
        probe_command('root','trace.py','output',300)
