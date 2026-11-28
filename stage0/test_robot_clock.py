import unittest
from robot_clock import assess, restore_decision

NOW = 1794824875
RV = 'leap=00, stratum=3, offset=5.24, tc=6, reftime=eea5590a.0'
PEER = '*139.199.214.202 9.11.178.62 2 u 20 64 377 70.0 1.6 22.0'


class ClockTests(unittest.TestCase):
    def test_real_ntpd_selected_even_timedatectl_reports_na(self):
        self.assertTrue(assess(PEER, RV, NOW)['ready'])
    def test_no_selected_peer(self):
        self.assertFalse(assess(PEER.replace('*','+'), RV, NOW)['ready'])
    def test_boot_2000_cannot_pass(self):
        self.assertFalse(assess(PEER, RV, 946684800)['ready'])
    def test_unsync_or_excess_offset_or_stale(self):
        for rv,now in [(RV.replace('leap=00','leap=11'),NOW), (RV.replace('offset=5.24','offset=200'),NOW), (RV,NOW+1000)]:
            self.assertFalse(assess(PEER,rv,now)['ready'])
    def test_fresh_peer_with_filter_reference_older_than_three_polls(self):
        self.assertTrue(assess(PEER,RV,NOW+300)['ready'])
    def test_stale_or_unreachable_peer_rejected(self):
        for peer in [PEER.replace('u 20','u 250'),PEER.replace('377','0')]:
            self.assertFalse(assess(peer,RV,NOW)['ready'])
    def test_zero_age_dash_requires_nonzero_reach(self):
        self.assertTrue(assess(PEER.replace('u 20','u -'),RV,NOW)['ready'])
        self.assertFalse(assess(PEER.replace('u 20','u -').replace('377','0'),RV,NOW)['ready'])
    def test_floor_advances_2000_but_never_rolls_back_correct_clock(self):
        saved={'ready':True,'utc_epoch':NOW}
        self.assertEqual(restore_decision(saved,946684800),NOW)
        self.assertIsNone(restore_decision(saved,NOW+10))
    def test_invalid_persisted_time_rejected(self):
        for saved in [{'ready':False,'utc_epoch':NOW},{'ready':True,'utc_epoch':float('nan')}]:
            with self.assertRaises(ValueError):restore_decision(saved,NOW)


if __name__ == '__main__':unittest.main()
