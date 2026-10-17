"""実機を開かず、標準CRCと応答検査・送受信手順を検証する。"""
import struct
import pytest
from hwt905_rs485_driver.fixed_fc3 import FixedFC3,crc16


def packet(body):
    return body+struct.pack('<H',crc16(body))


def test_known_crc():
    assert crc16(b'123456789')==0x4B37
    assert FixedFC3(None).request==bytes.fromhex('50030034000c0980')


def test_full_registers():
    values=tuple(range(12))
    assert FixedFC3(None).decode(packet(bytes([80,3,24])+struct.pack('>12H',*values)))==values


@pytest.mark.parametrize('body',[bytes([81,3,24])+bytes(24),bytes([80,4,24])+bytes(24),bytes([80,3,22])+bytes(24),bytes([80,0x83,2])])
def test_reject_invalid_fields_and_exception(body):
    with pytest.raises(ValueError):
        FixedFC3(None).decode(packet(body))


def test_crc_and_truncation():
    response=packet(bytes([80,3,24])+bytes(24))
    with pytest.raises(ValueError):
        FixedFC3(None).decode(response[:-1])
    with pytest.raises(ValueError):
        FixedFC3(None).decode(response[:-1]+bytes([response[-1]^1]))


def test_transaction_order():
    events=[]
    class Serial:
        def reset_input_buffer(self): events.append('reset_input')
        def reset_output_buffer(self): events.append('reset_output')
        def write(self,data): events.append('write'); return len(data)
        def flush(self): events.append('flush')
        def read(self,count): events.append(('read',count)); return packet(bytes([80,3,24])+bytes(24))
    assert FixedFC3(Serial()).read_registers()==(0,)*12
    assert events==['reset_input','reset_output','write','flush',('read',29)]
