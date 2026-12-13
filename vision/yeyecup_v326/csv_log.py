"""Bounded nonblocking CSV; no images, no subprocess, worker owns storage."""
import csv,os,queue,time,threading
class CsvLog:
    def __init__(self,root):
        self.q=queue.Queue(128);self.dropped=self.written=0;self.error=None;self.done=threading.Event()
        os.makedirs(root,exist_ok=True)
        self.path=os.path.join(root,"frames_%d_%d_%s.csv"%(time.time_ns(),os.getpid(),os.urandom(3).hex()))
        self.t=threading.Thread(target=self._worker,daemon=True);self.t.start()
    def submit(self,row):
        try:self.q.put_nowait(row)
        except queue.Full:self.dropped+=1
    def _worker(self):
        try:
            with open(self.path,"x",newline="") as f:
                w=csv.writer(f);w.writerow(("ms","seq","e_mm","psi_mrad","clear_mm","support","quality","flags","wall_mrad","age_ms","detect_us","source","dropped"))
                t=last_flush=time.monotonic()
                while not self.done.is_set() or not self.q.empty():
                    try:r=self.q.get(timeout=.05);w.writerow(r);self.written+=1
                    except queue.Empty:pass
                    now=time.monotonic()
                    if now-last_flush>=.25:f.flush();last_flush=now
                    if now-t>=2:f.flush();os.fsync(f.fileno());t=now
                f.flush();os.fsync(f.fileno())
        except (OSError,ValueError) as e:self.error=repr(e)
    def close(self):self.done.set();self.t.join()
