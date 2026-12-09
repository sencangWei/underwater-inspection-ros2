#!/usr/bin/env python3
import unittest
from types import SimpleNamespace

import numpy as np
from builtin_interfaces.msg import Time
from sensor_msgs.msg import Image
from std_msgs.msg import Header

from msis_preview import MSISPreview, PPIRenderer, polar_echo_view, rgb_lookup


class TestMsisPreview(unittest.TestCase):
    def test_padded_raw_image(self):
        padded = np.full((500, 416), 255, dtype=np.uint8)
        padded[:, :400] = np.arange(400, dtype=np.uint16).astype(np.uint8)
        for encoding in ("8UC1", "mono8"):
            msg = Image(width=400, height=500, encoding=encoding, step=416, data=padded.tobytes())
            np.testing.assert_array_equal(polar_echo_view(msg), padded[:, :400])

    def test_invalid_raw_image(self):
        for encoding, step, size, expected in (
            ("8UC3", 8, 16, "unsupported.*encoding"),
            ("8UC1", 7, 14, "stride or data length"),
            ("8UC1", 8, 15, "stride or data length"),
        ):
            msg = Image(width=8, height=2, encoding=encoding, step=step, data=bytes(size))
            with self.assertRaisesRegex(ValueError, expected):
                polar_echo_view(msg)

    def test_stonefish_cardinal_orientation(self):
        polar = np.zeros((500, 400), dtype=np.uint8)
        polar[:, :6] = polar[:, -6:] = 40
        polar[:, 94:106] = 80
        polar[:, 194:206] = 120
        polar[:, 294:306] = 160
        rgb = PPIRenderer(201, 0.75, 20, "gray").render(polar)
        points = [(160, 100), (100, 40), (40, 100), (100, 160)]
        np.testing.assert_array_equal([rgb[y, x] for y, x in points], [[40]*3, [80]*3, [120]*3, [160]*3])

    def test_stonefish_far_to_near_rows_and_black_annulus(self):
        polar = np.full((500, 400), 20, dtype=np.uint8)
        polar[:250] = 200
        rgb = PPIRenderer(201, 4, 20, "gray").render(polar)
        points = [(100, 100), (0, 0), (65, 100), (20, 100)]
        np.testing.assert_array_equal([rgb[y, x] for y, x in points], [[0]*3, [0]*3, [20]*3, [200]*3])

    def test_stonefish_hot_colormap_breakpoints(self):
        np.testing.assert_array_equal(rgb_lookup("hot")[[0, 102, 204, 255]],
                                      [[0, 0, 0], [255, 0, 0], [255, 255, 0], [255, 255, 255]])

    def test_publishes_latest_only_and_preserves_header(self):
        sent = []
        preview = SimpleNamespace(
            renderer=PPIRenderer(500, 0.75, 20, "hot"), latest=None, source_key=None,
            publisher=SimpleNamespace(publish=sent.append),
        )

        def receive(stamp, level):
            header = Header(frame_id="bluerov2/msis", stamp=Time(sec=1, nanosec=stamp))
            data = bytes([level]) * (400 * 500)
            MSISPreview.on_image(preview, Image(header=header, width=400, height=500,
                                                encoding="8UC1", step=400, data=data))
            return header

        MSISPreview.emit(preview)
        self.assertEqual(sent, [])
        receive(10, 102)
        newest = receive(20, 204)
        receive(15, 255)
        MSISPreview.emit(preview)
        receive(20, 255)
        MSISPreview.emit(preview)
        self.assertEqual(len(sent), 1)
        msg = sent[0]
        self.assertEqual(msg.header, newest)
        self.assertEqual((msg.height, msg.width, msg.step, msg.encoding), (500, 500, 1500, "rgb8"))
        rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(500, 500, 3)
        self.assertEqual(tuple(rgb[125, 250]), (255, 255, 0))


if __name__ == "__main__":
    unittest.main()
