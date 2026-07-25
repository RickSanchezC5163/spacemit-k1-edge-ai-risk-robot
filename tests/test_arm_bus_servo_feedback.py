from __future__ import annotations

import unittest

from src.arm_bus_servo_feedback import (
    FrameDecoder,
    build_hid_output_report,
    build_position_read_packet,
    build_unload_packet,
    parse_position_response,
)


class ArmBusServoFeedbackTests(unittest.TestCase):
    def test_official_five_servo_read_frame(self) -> None:
        self.assertEqual(
            build_position_read_packet([1, 2, 3, 4, 5]).hex(),
            "55550815050102030405",
        )

    def test_hid_report_wraps_same_controller_frame(self) -> None:
        frame = build_position_read_packet([1, 2, 3, 4, 5])
        self.assertEqual(build_hid_output_report(frame), b"\x00" + frame)

    def test_official_unload_frame(self) -> None:
        self.assertEqual(
            build_unload_packet([1, 2, 3, 4, 5, 6]).hex(),
            "5555091406010203040506",
        )

    def test_parse_position_response(self) -> None:
        frame = bytes.fromhex(
            "555512150501f10102cc02032f0204030105d501"
        )
        self.assertEqual(
            parse_position_response(frame, [1, 2, 3, 4, 5]),
            {1: 497, 2: 716, 3: 559, 4: 259, 5: 469},
        )

    def test_decoder_recovers_fragmented_frame_and_noise(self) -> None:
        frame = bytes.fromhex("555509150201f10102cc02")
        decoder = FrameDecoder()
        self.assertEqual(decoder.feed(b"noise\x55"), [])
        self.assertEqual(decoder.feed(frame[1:6]), [])
        self.assertEqual(decoder.feed(frame[6:]), [frame])

    def test_rejects_missing_id_and_bad_pulse(self) -> None:
        frame = bytes.fromhex("555509150201f10102cc02")
        with self.assertRaisesRegex(ValueError, "ID mismatch"):
            parse_position_response(frame, [1, 3])
        with self.assertRaisesRegex(ValueError, "outside"):
            parse_position_response(bytes.fromhex("555506150101e903"), [1])


if __name__ == "__main__":
    unittest.main()
