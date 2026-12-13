"""One-way application payload: LE fields, CRC16/CCITT-FALSE, COBS and zero delimiter."""
import struct
from binascii import crc_hqx
def encode(o,source,seq,age_ms):
    if not 1 <= source <= 65535 or age_ms < 0: raise ValueError("source/age")
    if age_ms>255 and (o.flags or o.support or o.quality or o.clear_mm): raise ValueError("unrepresentable evidence age")
    raw=struct.pack("<BBHHhhhBBBBh",0x31,20,source,seq & 65535,o.e_mm,o.psi_mrad,o.clear_mm,o.support,o.quality,o.flags,min(age_ms,255),o.wall_mrad)
    raw+=struct.pack("<H",crc_hqx(raw,0xffff))
    parts=raw.split(b'\x00')
    return b''.join(bytes((len(a)+1,))+a for a in parts)+b'\x00'
