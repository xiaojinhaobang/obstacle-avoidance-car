import struct,unittest
from encoder_turn_count import DeltaCounter
from protocol import ProtocolError
def p(l=0,r=0,seq=0,flags=10):return struct.pack('<hhBB',l,r,seq,flags)
class CounterTests(unittest.TestCase):
    def test_counts_not_speed_or_radius_dependent(self):
        c=DeltaCounter();c.add(p(seq=0),False);c.add(p(13,-20,1),True);c.add(p(7,-10,2),True)
        self.assertEqual(c.counts,[20,-30])
    def test_excludes_baseline(self):
        c=DeltaCounter();c.add(p(10,0,0),False);self.assertEqual(c.counts,[0,0])
    def test_wrap(self):
        c=DeltaCounter();c.add(p(seq=255),False);c.add(p(12,0,0),True);self.assertEqual(c.counts[0],12)
    def test_drop_rejects_and_latches(self):
        c=DeltaCounter();c.add(p(seq=0),False)
        with self.assertRaisesRegex(ProtocolError,'SEQUENCE'):c.add(p(20,0,2),True)
        with self.assertRaisesRegex(ProtocolError,'LATCHED'):c.add(p(20,0,1),True)
    def test_reboot_rejected(self):
        c=DeltaCounter();c.add(p(seq=0),False)
        with self.assertRaisesRegex(ProtocolError,'REBOOT'):c.add(p(seq=1,flags=138),True)
if __name__=='__main__':unittest.main()
