"""固定FC3要求の試験用reader。全12項目とCRC/応答検査を維持する。"""
import struct


def _crc_table():
    """ModbusのCRC16を初回import時だけ展開し、受信ごとのbit演算を減らす。"""
    table=[]
    for value in range(256):
        for _ in range(8):
            value=(value>>1)^0xA001 if value&1 else value>>1
        table.append(value)
    return tuple(table)


_TABLE=_crc_table()


def crc16(data):
    """wireでは下位byteが先。戻り値は通常の16bit整数。"""
    value=0xFFFF
    for byte in data:
        value=(value>>8)^_TABLE[(value^byte)&0xFF]
    return value


class FixedFC3:
    """serialを所有せず、呼出し元が同一portへのアクセスを排他的に管理する。"""

    def __init__(self, serial, slave=80, address=52, count=12):
        if not 1<=slave<=247 or not 1<=count<=125 or not 0<=address<=65535:
            raise ValueError('Modbus要求の範囲が不正です')
        self.serial=serial
        self.slave=slave
        self.count=count
        body=struct.pack('>BBHH',slave,3,address,count)
        self.request=body+struct.pack('<H',crc16(body))
        self.expected=5+count*2
        self.format='>'+str(count)+'H'

    def decode(self, response):
        """長さ・CRC・slave・function・byte countを検査してunsigned registerを返す。"""
        exception=len(response)==5 and response[1]==0x83
        if len(response)!=self.expected and not exception:
            raise ValueError('応答長不正: '+str(len(response)))
        if crc16(response[:-2])!=struct.unpack('<H',response[-2:])[0]:
            raise ValueError('応答CRC不正')
        if response[0]!=self.slave:
            raise ValueError('応答slave不一致')
        if exception:
            raise ValueError('Modbus例外応答: '+str(response[2]))
        if response[1]!=3 or response[2]!=self.count*2:
            raise ValueError('応答function/byte count不一致')
        return struct.unpack(self.format,response[3:-2])

    def read_registers(self):
        """従来と同じflush/resetと一要求一応答を保つ。追加要求や補間は行わない。"""
        self.serial.reset_input_buffer()
        self.serial.reset_output_buffer()
        written=self.serial.write(self.request)
        if written!=len(self.request):
            raise IOError('要求を全byte送信できませんでした')
        self.serial.flush()
        return self.decode(self.serial.read(self.expected))
