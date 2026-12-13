"""Synthetic tests against the camera app, without loading its shared library."""
from pathlib import Path
import sys
import unittest

APP = Path(__file__).resolve().parents[1] / "vision" / "yeyecup_v326"
sys.path.insert(0, str(APP))
try:
    from main import finish_hint, run_loop
    from protocol_v31 import encode
    from v310_native import EMPTY, END, START
finally:
    sys.path.pop(0)


LANE = EMPTY._replace(e_mm=-12, psi_mrad=300, support=3, quality=99, flags=17)


class WireTests(unittest.TestCase):
    def test_known_frame_and_sequence_wrap(self):
        # CRC-16/CCITT-FALSE of the 18 byte payload is 0x2289.
        expected = bytes.fromhex(
            "05 31 14 34 12 01 05 f4 ff 2c 01 01 09 03 63 11 5f 01 80 89 22 00"
        )
        obs = finish_hint(LANE, True)
        self.assertEqual(encode(obs, 0x1234, 65536, 95), expected)
        self.assertEqual(encode(obs, 0x1234, 0, 95), expected)

    def test_age_and_source_limits(self):
        for source, age in [(0, 1), (65536, 0), (1, -1), (1, 256)]:
            with self.subTest(source=source, age=age), self.assertRaises(ValueError):
                encode(LANE, source, 0, age)
        self.assertEqual(len(encode(LANE, 65535, 0, 255)), 22)
        self.assertEqual(encode(EMPTY, 1, 0, 256), encode(EMPTY, 1, 0, 255))

    def test_auto_marker_is_not_a_finish_detection(self):
        for flags in (17, 81):
            obs = LANE._replace(flags=flags)
            self.assertEqual(finish_hint(obs, False), obs)
            self.assertEqual(finish_hint(obs, True), obs._replace(wall_mrad=-32767))
        for obs in (START, END, EMPTY, LANE._replace(support=1),
                    LANE._replace(clear_mm=1), LANE._replace(wall_mrad=0)):
            self.assertEqual(finish_hint(obs, True), obs)

    def test_stream_lifecycle_and_busy_port(self):
        class Frame:
            def width(self): return 320
            def height(self): return 240
            def format(self): return "nv21"
            def data_size(self): return 115200
            def to_bytes(self, copy): return bytes(115200)

        class Camera:
            count = 0

            def read(self, **kwargs):
                self.count += 1
                return Frame()

        class Tracker:
            enable_finish_stop = True

            def observe(self, data, ms):
                return LANE

        class Port:
            def ready(self): return camera.count != 16

            def write(self, packet):
                packets.append(packet)
                return len(packet)

        class Log:
            dropped = 0

            def submit(self, row):
                rows.append(row)

        camera, packets, rows = Camera(), [], []
        run_loop(camera, "nv21", Port(), Tracker(), Log(),
                 lambda: camera.count == 17, 7, clock=lambda: 0)
        # 15 warm-up frames, one busy write skipped without consuming seq.
        expected = [encode(START, 7, i, 0) for i in range(3)]
        expected += [encode(finish_hint(LANE, True), 7, 3, 90), encode(END, 7, 4, 0)]
        self.assertEqual(packets, expected)
        self.assertEqual([row[1] for row in rows], [3])


if __name__ == "__main__":
    unittest.main()
