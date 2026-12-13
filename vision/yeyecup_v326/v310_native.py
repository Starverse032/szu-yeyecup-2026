"""Single-pass observation from a borrowed 320x240 NV21 buffer. No NumPy/dependency."""
import ctypes as C
import os
from collections import namedtuple
FRAME_BYTES=115200
HERE=os.path.dirname(os.path.abspath(__file__))
Obs=namedtuple("Obs","e_mm psi_mrad clear_mm support quality flags wall_mrad")
EMPTY=Obs(0,0,0,0,0,0,-32768)
START=EMPTY._replace(flags=32)
END=EMPTY._replace(flags=64)
class Metric(C.Structure):
    _fields_=[(k,C.c_int16) for k in ("e","psi","clear")]+[(k,C.c_uint8) for k in ("support","quality","flags","pad")]+[("wall_mrad",C.c_int16)]
FrameView=C.c_uint8*FRAME_BYTES
_bytes=C.pythonapi.PyBytes_AsString
_bytes.argtypes=(C.py_object,);_bytes.restype=C.c_void_p
_name=C.pythonapi.PyCapsule_GetName
_name.argtypes=(C.py_object,);_name.restype=C.c_char_p
_pointer=C.pythonapi.PyCapsule_GetPointer
_pointer.argtypes=(C.py_object,C.c_char_p);_pointer.restype=C.c_void_p
def borrow_camera_buffer(owner):
    try:
        cap=owner.data(); p=_pointer(cap,_name(cap))
    except (AttributeError,TypeError,ValueError,NotImplementedError):
        d=owner.to_bytes(copy=False)
        return d if type(d) is bytes and len(d)==FRAME_BYTES else None
    if not p:return None
    a=FrameView.from_address(p);a._capsule_owner=cap
    return a
class Vision31:
    def __init__(self,dll_path=None,enable_finish_stop=False):
        if type(enable_finish_stop) is not bool:raise ValueError("enable_finish_stop must be boolean")
        self.enable_finish_stop=enable_finish_stop
        lib=C.CDLL(os.fspath(dll_path or os.path.join(HERE,"libv310_vision.so")))
        lib.v310_abi.restype=C.c_uint32;lib.v310_ctx_size.restype=C.c_uint32
        if lib.v310_abi()!=0x31001 or C.sizeof(Metric)!=12:raise ValueError("v310 native ABI")
        n=lib.v310_ctx_size()
        if not 1<=n<=1024*1024:raise ValueError("v310 context")
        self.ctx=(C.c_uint64*((n+7)//8))()
        lib.v310_reset.argtypes=(C.c_void_p,);lib.v310_reset.restype=None
        lib.v310_missed.argtypes=(C.c_void_p,C.c_uint32);lib.v310_missed.restype=None
        lib.v310_process.argtypes=(C.c_void_p,C.c_void_p,C.c_uint32,C.c_uint32,C.POINTER(Metric))
        lib.v310_process.restype=C.c_int
        lib.v250_vision_configure.argtypes=(C.c_void_p,C.c_int,C.c_double,C.c_double,C.c_uint32,C.c_int)
        lib.v250_vision_configure.restype=C.c_int
        self.lib=lib;self.r=Metric();self.ref=C.byref(self.r);self.reset()
    def reset(self):
        self.lib.v310_reset(self.ctx)
        if self.lib.v250_vision_configure(self.ctx,self.enable_finish_stop,10.5,21.4,240,0):raise ValueError("native configure failed")
    def missed(self,now_ms):
        self.lib.v310_missed(self.ctx,now_ms&0xffffffff);return EMPTY
    def observe(self,nv21,now_ms):
        if type(nv21) is bytes:
            if len(nv21)!=FRAME_BYTES:raise ValueError("NV21 length")
            p=_bytes(nv21)
        elif type(nv21) is FrameView:p=C.addressof(nv21)
        else:
            # Simulator or mutable backing storage. Enforces contiguous 115200 bytes.
            x=memoryview(nv21)
            if x.nbytes!=FRAME_BYTES or not x.c_contiguous:raise ValueError("bad NV21")
            if x.readonly:raise ValueError("pass bytes or a writable contiguous buffer")
            keep=FrameView.from_buffer(x);p=C.addressof(keep)
        if self.lib.v310_process(self.ctx,p,FRAME_BYTES,now_ms&0xffffffff,self.ref):raise ValueError("native rejected frame")
        r=self.r
        return Obs(r.e,r.psi,r.clear,r.support,r.quality,r.flags,r.wall_mrad)
