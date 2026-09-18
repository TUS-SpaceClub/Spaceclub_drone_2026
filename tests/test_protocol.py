import binascii
from pathlib import Path
import unittest

from telemetry_protocol import HEADER, Reassembler, parse_snapshot

SAMPLE = '1000,0,0,0,1,2,1,0,1,ALT,0,100,NONE,1,1,1,1,CIRCLE,IDLE,1,1,2,1,0,0,123,ACCEPTED'


def packets(text=SAMPLE, seq=1):
    data = text.encode('ascii')
    count = (len(data)+11)//12
    crc = binascii.crc_hqx(data, 0xffff)
    return [HEADER.pack(0xa7, 1, seq, i, count, crc)+data[i*12:i*12+12] for i in range(count)]


class ProtocolTests(unittest.TestCase):
    def test_complete_out_of_order_and_duplicates(self):
        r = Reassembler()
        frames = packets()
        self.assertIsNone(r.feed(frames[0], 0))
        self.assertIsNone(r.feed(frames[0], .01))
        result = None
        for frame in reversed(frames[1:]):
            result = r.feed(frame, .1) or result
        self.assertEqual(result, parse_snapshot(SAMPLE))
        self.assertIsNone(r.feed(frames[-1], .2))

    def test_loss_timeout_and_recovery(self):
        r = Reassembler()
        for packet in packets()[:-1]:
            self.assertIsNone(r.feed(packet, 0))
        self.assertIsNone(r.feed(packets()[-1], 1.1))
        result = None
        for packet in packets(seq=2):
            result = r.feed(packet, 1.2) or result
        self.assertIsNotNone(result)

    def test_corruption_and_invalid_numbers(self):
        for text in (SAMPLE.replace(',0,0,0,', ',nan,0,0,'), SAMPLE+',extra'):
            r = Reassembler()
            self.assertTrue(all(r.feed(p, 0) is None for p in packets(text)))
        frames = packets()
        frames[-1] = frames[-1][:-1]+bytes([frames[-1][-1] ^ 1])
        r = Reassembler()
        self.assertTrue(all(r.feed(p, 0) is None for p in frames))

    def test_old_frames_and_sequence_wrap(self):
        r = Reassembler()
        for p in packets(seq=65535):
            r.feed(p, 0)
        self.assertIsNone(r.feed(packets(seq=65534)[0], .1))
        results = [r.feed(p, .2) for p in packets(seq=0)]
        self.assertIsNotNone(results[-1])

    def test_actual_firmware_packets(self):
        path = Path('test-output/telemetry_packets.txt')
        if not path.exists():
            self.skipTest('Run the C++ harness first for cross-language verification')
        r = Reassembler()
        results = []
        for i, line in enumerate(path.read_text().splitlines()):
            result = r.feed(bytes.fromhex(line), i*.008)
            if result:
                results.append(result)
        self.assertGreaterEqual(len(results), 1)
        self.assertEqual(results[0].agl, 1)
        self.assertTrue(results[0].fc_fresh)


if __name__ == '__main__':
    unittest.main()
