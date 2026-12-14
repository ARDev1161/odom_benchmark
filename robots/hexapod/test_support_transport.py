import unittest
from support_transport import decode, audit

class SupportTransportTest(unittest.TestCase):
    def test_unknown_is_not_unloaded(self):
        self.assertEqual(decode(b"10 20 0000?0"), (10,20,"0000?0"))
        for bad in (b"10 20 00000", b"10 20 00000x", b"-10 20 000000"):
            with self.assertRaises(ValueError):
                decode(bad)

    def test_counts_losses_and_receipt_delay(self):
        wire=[{"stamp_ns":10,"tx_ns":100,"rx_ns":108,"feet":"000001"},
              {"stamp_ns":30,"tx_ns":300,"rx_ns":304,"feet":"000000"}]
        r=audit({10:"000001",20:"000000",30:"000000"},wire)
        self.assertEqual(r["missing_between_receipts"],1)
        self.assertEqual(r["delay_ns"]["max"],8)

    def test_cross_check_and_time(self):
        with self.assertRaises(ValueError):
            audit({10:"0000?0"},[{"stamp_ns":10,"tx_ns":100,"rx_ns":99,"feet":"0000?0"}])
        with self.assertRaises(ValueError):
            audit({10:"0000?0"},[{"stamp_ns":10,"tx_ns":100,"rx_ns":109,"feet":"000000"}])
