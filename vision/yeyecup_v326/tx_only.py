"""Linux POSIX UART. Opens TX-only fd; no RX worker and no accumulating TX backlog."""
import os,termios
from array import array
from fcntl import ioctl
class Tx:
    def __init__(self,path="/dev/ttyS1"):
        self.fd=os.open(path,os.O_WRONLY|os.O_NONBLOCK|os.O_NOCTTY)
        self.q=array("i",[0])
        try:
            a=termios.tcgetattr(self.fd)
            a[:6]=[0,0,termios.CS8|termios.CLOCAL,0,termios.B115200,termios.B115200]
            termios.tcsetattr(self.fd,termios.TCSANOW,a)
            termios.tcflush(self.fd,termios.TCOFLUSH)
            os.write(self.fd,b'\x00')  # discard partial COBS left by previous process
        except BaseException:os.close(self.fd);raise
    def ready(self):
        ioctl(self.fd,termios.TIOCOUTQ,self.q,True)
        return not self.q[0]
    def write(self,p):return os.write(self.fd,p)
    def close(self):os.close(self.fd)
