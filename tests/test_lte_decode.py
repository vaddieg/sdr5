from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import decode_lte  # noqa: E402


class LteCellIdDecodeTests(unittest.TestCase):
    def test_pci_210(self):
        result = decode_lte.decode_iq(decode_lte.make_sync_capture(70, 0))
        self.assertTrue(result["sync_ok"])
        self.assertTrue(result["sss_ok"])
        self.assertEqual(result["root"], 34)
        self.assertEqual(result["nid1"], 70)
        self.assertEqual(result["nid2"], 0)
        self.assertEqual(result["pci"], 210)

    def test_other_nid2_and_pci(self):
        for nid1, nid2, pci in ((12, 2, 38), (167, 1, 502), (0, 0, 0)):
            with self.subTest(nid1=nid1, nid2=nid2):
                result = decode_lte.decode_iq(decode_lte.make_sync_capture(nid1, nid2))
                self.assertTrue(result["sss_ok"])
                self.assertEqual(result["nid1"], nid1)
                self.assertEqual(result["nid2"], nid2)
                self.assertEqual(result["pci"], pci)

    def test_zero_input_is_not_a_cell(self):
        result = decode_lte.decode_iq(np.zeros((10000, 2), dtype=np.int16))
        self.assertFalse(result["sync_ok"])
        self.assertFalse(result["sss_ok"])
        self.assertEqual(result["pci"], -1)


if __name__ == "__main__":
    unittest.main()
