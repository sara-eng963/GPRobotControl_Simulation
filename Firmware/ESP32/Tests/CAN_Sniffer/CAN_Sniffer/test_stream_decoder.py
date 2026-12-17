import struct
import unittest
from capture import MAGIC, checksum
from stream_decoder import StreamDecoder, SessionLog


def packet(kind, seq, body):
    h = struct.pack("<BBHI", 2, kind, len(body), seq)
    return MAGIC + h + struct.pack("<I", checksum(body, checksum(h))) + body


def frame(seq=0):
    body = struct.pack("<QHIIB", 1000, 1, 7, 0x606, 4) + bytes.fromhex("40406000")
    return packet(1, seq, body)


def stat(seq, timestamp, errors=0, drops=0, baud=1500000):
    return packet(2, seq, struct.pack("<Q11I", timestamp, 1, errors, 1, 0,
                                       drops, 1, 2, 0, 0, baud, baud))


class StreamTests(unittest.TestCase):
    def test_all_split_points(self):
        raw = frame() + stat(1, 2000)
        for split in range(len(raw) + 1):
            with self.subTest(split=split):
                d = StreamDecoder()
                result = d.feed(raw[:split]) + d.feed(raw[split:])
                self.assertEqual(result[0], ("F", 1007, 0x606, 4,
                                            bytes.fromhex("40406000"), 0))
                self.assertEqual(result[1][0:2], ("STAT", 2000))
                d.finish()
                self.assertEqual(d.diag["valid_packets"], 2)
                self.assertEqual(d.diag["tail_bytes"], 0)
                self.assertEqual(d.diag["skipped_bytes"], 0)

    def test_noise_bad_checksum_gap_and_tail(self):
        d = StreamDecoder()
        bad = bytearray(frame(1))
        bad[-1] ^= 1
        raw = b"noise" + frame(0) + bad + frame(2) + frame(3)[:9]
        result = []
        for byte in raw:
            result += d.feed(bytes([byte]))
        self.assertEqual(len(result), 2)
        d.finish()
        self.assertEqual(d.diag["bad_checksums"], 1)
        self.assertEqual(d.diag["missing_packets"], 1)
        self.assertEqual(d.diag["tail_bytes"], 9)

    def test_log_and_diagnostics(self):
        session = SessionLog(1500000)
        lines = session.feed(stat(0, 100) + frame(1) +
                             stat(2, 2000, errors=1, drops=2, baud=921600))
        self.assertEqual(session.frames, 1)
        self.assertIn("DLC=4", lines[1])
        self.assertIn("40 40 60 00", lines[1])
        end = "\n".join(session.finish())
        self.assertIn("queue_drops changed 0 -> 2", end)
        self.assertIn("errors changed 0 -> 1", end)
        self.assertIn("baud disagrees", end)
        self.assertIn("cannot establish physical ACK", end)

    def test_sequence_wrap_and_restart(self):
        d = StreamDecoder()
        d.feed(frame(0xffffffff) + frame(0) + frame(0))
        self.assertEqual(d.diag["missing_packets"], 0)
        self.assertEqual(d.diag["restarts_or_duplicates"], 1)

    def test_empty_capture(self):
        self.assertIn("insufficient", "\n".join(SessionLog(1500000).finish()))


if __name__ == "__main__":
    unittest.main()
