import math
import struct
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from protocol import Parser, EncoderStream, StartupTimebase, ProtocolError


def payload(left=0,right=0,seq=0,ticks=10,boot=False):
    return struct.pack('<hhBB',left,right,seq,ticks|(128 if boot else 0))


class ProtocolTests(unittest.TestCase):
    def stream(self):return EncoderStream(0.0325,0.0325,0.11,1560)
    def test_fragment_crc_signed(self):
        d=payload(-300,400,3);f=bytes([85,10,6])+d+bytes([sum(d)%256,187]);p=Parser()
        self.assertEqual(p.feed(b'noise'+f[:4]),[])
        self.assertEqual(p.feed(f[4:]),[(10,d)])
        self.assertEqual(p.feed(f[:-2]+b'\x00\xbb'),[])
    def test_straight(self):
        s=self.stream();self.assertIsNone(s.update(payload(boot=True),1))
        r=s.update(payload(100,100,1),1.05)
        self.assertAlmostEqual(r[0],100*2*math.pi*.0325/1560);self.assertEqual(r[1],0);self.assertEqual(r[2],0)
    def test_turn(self):
        s=self.stream();s.update(payload(),1);r=s.update(payload(-100,100,1),1.05)
        self.assertEqual(r[0],0);self.assertGreater(r[2],0)
    def test_exact_arc(self):
        s=self.stream();s.update(payload(),1);r=s.update(payload(0,100,1),1.05)
        self.assertAlmostEqual(r[0],.055*math.sin(r[2]));self.assertAlmostEqual(r[1],.055*(1-math.cos(r[2])))
    def test_sequence_wrap(self):
        s=self.stream();s.update(payload(seq=255),1);self.assertIsNotNone(s.update(payload(seq=0),1.05))
    def test_gap_latches(self):
        s=self.stream();s.update(payload(),1)
        with self.assertRaises(ProtocolError):s.update(payload(seq=2),1.1)
        with self.assertRaises(ProtocolError):s.update(payload(seq=1),1.15)
    def test_reboot(self):
        s=self.stream();s.update(payload(),1)
        with self.assertRaises(ProtocolError):s.update(payload(seq=1,boot=True),1.05)
    def test_timing(self):
        s=self.stream();s.update(payload(),1)
        with self.assertRaises(ProtocolError):s.update(payload(seq=1),1.001)
    def test_urdf_root(self):
        tree=ET.parse(Path(__file__).with_name('robot_stage0.urdf'));children=[j.find('child').get('link') for j in tree.findall('joint')]
        self.assertNotIn('base_link',children);self.assertEqual(len(children),len(set(children)))
        j=tree.find("joint[@name='base_link_to_base_footprint']")
        self.assertEqual(j.find('origin').get('xyz'),'0 0 -0.0285')
        self.assertIsNone(tree.find("link[@name='icm40607_link']"))

class StartupTests(unittest.TestCase):
    def test_observed_startup_compression(self):
        s=StartupTimebase()
        self.assertFalse(s.observe(payload(20,20,81),1.0))
        self.assertFalse(s.observe(payload(20,20,82),1.0136454))
        self.assertEqual(s.valid_intervals,0)
        for seq,t in [(83,1.06358),(84,1.11413)]:self.assertFalse(s.observe(payload(20,20,seq),t))
        self.assertTrue(s.observe(payload(20,20,85),1.16414))
        self.assertEqual(s.excluded_counts,[100,100])
    def test_burst_cannot_establish_timebase(self):
        s=StartupTimebase()
        for i in range(20):self.assertFalse(s.observe(payload(seq=i),1+i*0.001))
    def test_gap_restarts_initialization(self):
        s=StartupTimebase();s.observe(payload(seq=1),1);s.observe(payload(seq=2),1.05)
        s.observe(payload(seq=4),1.10);self.assertEqual(s.valid_intervals,0)
    def test_runtime_threshold_not_relaxed(self):
        s=EncoderStream(.0325,.0325,.11,1560);s.update(payload(seq=0),1)
        with self.assertRaises(ProtocolError):s.update(payload(seq=1),1.0136454)

if __name__=='__main__':unittest.main()
