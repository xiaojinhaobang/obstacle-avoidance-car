"""Exercise real test sequencing with a simulated MCU, without serial hardware."""
import struct
import time
import unittest
from unittest.mock import patch, Mock
from minimal_stop_test import run


class Port:
    def __init__(self, moving=True):
        self.is_open=True; self.count=0; self.state=0; self.last=0; self.speed=0
        self.seq=0; self.next_enc=0; self.moving=moving
    @property
    def in_waiting(self): return 1
    def fileno(self): return 0
    def write(self,data):
        self.count+=1; self.last=time.monotonic(); self.state=1
        self.speed=int.from_bytes(data[4:6],'little')
        return len(data)
    def read(self,n):
        time.sleep(.005); now=time.monotonic()
        if self.state==1 and now-self.last>=.3:self.state=2; self.speed=0
        def frame(i,p):return bytes([85,i,6])+p+bytes([sum(p)%256,187])
        data=frame(9,bytes([56,1,104,0,72,104]))
        data+=frame(13,struct.pack('<HHBB',self.count,min(65535,int((now-self.last)*1000)),self.state,2 if self.state==2 else 0))
        if now>=self.next_enc:
            self.next_enc=now+.05
            ticks=7 if self.speed and self.moving else 0
            data+=frame(10,struct.pack('<hhBB',ticks,ticks,self.seq%256,10));self.seq+=1
        return data
    def close(self):self.is_open=False


class Tests(unittest.TestCase):
    def test_scenarios(self):
        for case,moving,expected in [('zero',True,True),('timeout',True,True),('timeout',False,False)]:
            with self.subTest(case=case,moving=moving), patch('minimal_stop_test.subprocess.Popen',return_value=Mock()):
                result=run(Port(moving),case)
                self.assertEqual(result['pass_test'],expected,result['fault'])
                self.assertTrue(result['serial_closed'])
                if case=='timeout':
                    motion=[t for t,p,i,data in result['rows'] if p=='stopping']
                    self.assertFalse(any(motion[0]<=t<=motion[-1] for t,data in result['writes']))


if __name__=='__main__':unittest.main()
