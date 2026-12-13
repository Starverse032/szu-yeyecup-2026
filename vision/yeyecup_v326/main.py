"""Yeyecup v3.2.5. USB/UART return is neither opened nor required."""
import os,time,json
from protocol_v31 import encode
from v310_native import Vision31,START,END,FRAME_BYTES,borrow_camera_buffer
from csv_log import CsvLog
HERE=os.path.dirname(os.path.abspath(__file__))
def finish_hint(o,enabled):
    # Lane-only packet. Neither a wall nor a stripe. The sentinel lets the MCU
    # distinguish explicit AUTO permission from old firmware and OFF.
    if enabled and o.flags in (17,81) and o.support==3 and not o.clear_mm and o.wall_mrad==-32768:
        return o._replace(wall_mrad=-32767)
    return o
def run_loop(cam,fmt,port,tracker,log,done,source,physical_age_bound=85,clock=time.monotonic_ns):
    if type(physical_age_bound) is not int or not 1<=physical_age_bound<=200:raise ValueError("invalid capture delivery bound")
    start=clock();seq=0
    def send(obs,age,prepared=None):
        nonlocal seq
        frame=encode(obs,source,seq,age)
        if prepared is not None and (not port.ready() or clock()-prepared>1000000):return False
        if port.write(frame)!=len(frame):raise OSError("short UART write")
        seq=(seq+1)&65535
        return True
    for i in range(3):send(START,0)
    warm=0
    try:
        while not done():
            owner=cam.read(block=True,block_ms=250); data=None
            try:
                t=clock();ms=(t-start)//1000000
                if owner is not None and (owner.width(),owner.height(),owner.format(),owner.data_size())==(320,240,fmt,FRAME_BYTES):
                    data=borrow_camera_buffer(owner)
                if warm<15:
                    warm+=data is not None
                    continue
                o=tracker.observe(data,ms) if data is not None else tracker.missed(ms)
                o=finish_hint(o,tracker.enable_finish_stop)
                prepared=clock();elapsed=prepared-t
                # 1ms preparation + 22B at 115200 8N1 (1.91ms) + margin.
                # 85ms is an independently configured sensor-delivery bound, not an exposure PTS.
                age=physical_age_bound+(elapsed+999999)//1000000+5
                if age>255: o=tracker.missed(ms)  # no timestamp truncation may create usable evidence
                if not send(o,age,prepared):continue
                log.submit((ms,(seq-1)&65535,*o,age,elapsed//1000,source,log.dropped))
            finally:del data,owner
    finally:
        send(END,0)
def main():
    from maix import app,camera,err,image,pinmap
    from tx_only import Tx
    err.check_raise(pinmap.set_pin_function("A19","UART1_TX"),"UART1 TX mapping")
    with open(os.path.join(HERE,"config.json"),encoding="utf8") as f:cfg=json.load(f)
    port=Tx();cam=log=None
    try:
        fmt=image.Format.FMT_YVU420SP
        tracker=Vision31(enable_finish_stop=cfg["enable_finish_stop"])
        cam=camera.Camera(320,240,fmt,fps=30,buff_num=1)
        log=CsvLog(cfg["log_root"]);source=int.from_bytes(os.urandom(2),"little") or 1
        run_loop(cam,fmt,port,tracker,log,app.need_exit,source,cfg["exposure_bound_ms"])
    finally:
        try:port.close()
        finally:
            try:
                if cam:cam.close()
            finally:
                if log:log.close()
if __name__=="__main__":main()
