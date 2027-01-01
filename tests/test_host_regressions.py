from pathlib import Path
import sys
import unittest
import zlib

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "app"))
sys.path.insert(0, str(ROOT / "tools"))

import analysis  # noqa: E402
from sweep import BandSurvey  # noqa: E402
from sdr5_iqdump import IQSession  # noqa: E402


class _BurstLink:
    def __init__(self, count=None, error=None):
        self.count = count
        self.error = error

    def acquire_burst(self, n_frames, mhz, span_index, gain):
        if self.error:
            raise self.error
        count = n_frames if self.count is None else self.count
        return [(mhz, 20.0, np.zeros(8, dtype=np.int16)) for _ in range(count)]


class SweepTests(unittest.TestCase):
    def test_incomplete_burst_is_an_error(self):
        survey = BandSurvey(_BurstLink(count=1), fstart=400, fstop=410,
                            step=10, frames=2)
        completed = []
        survey.run(on_done=completed.append)
        self.assertTrue(survey.done)
        self.assertIn("incomplete ACQUIRE", survey.error)
        self.assertEqual(completed, [survey.error])
        self.assertEqual(survey.progress, 0.0)

    def test_async_complete_and_link_error_always_call_back(self):
        for link, expected_error in ((_BurstLink(), None),
                                     (_BurstLink(error=RuntimeError("USB gone")), "USB gone")):
            with self.subTest(expected_error=expected_error):
                survey = BandSurvey(link, fstart=400, fstop=400,
                                    step=10, frames=2)
                completed = []
                self.assertTrue(survey.run_async(on_done=completed.append))
                survey._thread.join(2)
                self.assertFalse(survey.running())
                self.assertTrue(survey.done)
                self.assertEqual(len(completed), 1)
                if expected_error is None:
                    self.assertIsNone(completed[0])
                    self.assertEqual(survey.progress, 1.0)
                else:
                    self.assertIn(expected_error, completed[0])


class AnalysisTests(unittest.TestCase):
    def setUp(self):
        self.freqs = 2090 + np.arange(200) * 0.1
        self.center = 2100.0

    def test_symmetric_lo_spurs_are_not_called_a_transmitter(self):
        spec = np.full(self.freqs.size, -60, dtype=np.int16)
        for frequency in (self.center - 3, self.center + 3):
            spec[int(np.argmin(abs(self.freqs - frequency)))] = -20
        observations = analysis.signal_heuristics(
            self.freqs, spec, self.center, 20.0)
        text = "\n".join(observations)
        self.assertIn("LO spur", text)
        self.assertNotIn("continuous-wave", text)

    def test_single_narrow_tone_keeps_existing_interpretation(self):
        spec = np.full(self.freqs.size, -60, dtype=np.int16)
        spec[self.freqs.size // 2] = -20
        observations = analysis.signal_heuristics(
            self.freqs, spec, self.center, 20.0)
        self.assertIn("continuous-wave", "\n".join(observations))
        self.assertNotIn("LO spur", "\n".join(observations))


class IQProtocolTests(unittest.TestCase):
    @staticmethod
    def _frame(magic, payload):
        crc = zlib.crc32(payload) & 0xFFFFFFFF
        return magic + payload + crc.to_bytes(4, "little")

    def test_mhz_header_and_fragmented_frames(self):
        header = ((7125).to_bytes(4, "little") +
                  (10_000_000).to_bytes(4, "little") +
                  (2).to_bytes(4, "little"))
        # Two int16 values (one complex sample), with CRC over length + payload.
        id_payload = (2).to_bytes(2, "little") + b"\x01\x00\x02\x00"
        wire = (self._frame(b"S5IQ", header) +
                self._frame(b"S5ID", id_payload) +
                self._frame(b"S5IE", b""))
        parser = IQSession()
        parser.feed(wire[:7])
        parser.feed(wire[7:])
        self.assertTrue(parser.end)
        self.assertEqual(parser.header["freq_mhz"], 7125)
        self.assertEqual(parser.header["rate_hz"], 10_000_000)
        self.assertEqual(parser.header["nvals"], 2)
        self.assertEqual(bytes(parser.iq), b"\x01\x00\x02\x00")
        self.assertEqual(parser.frames, 1)


if __name__ == "__main__":
    unittest.main()
