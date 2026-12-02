import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest


TOOL, FLATC, SCHEMA = map(Path, sys.argv[1:4])
MAGIC = b"\x89MCAP0\r\n"


def record(opcode, data):
    return struct.pack("<BQ", opcode, len(data)) + data


def sized(data):
    return struct.pack("<I", len(data)) + data


def write_mcap(path, frames):
    header = record(0x01, sized(b"flatbuffer") + sized(b"diagnostics fixture"))
    schema = record(
        0x03, struct.pack("<H", 1) + sized(b"foxglove.CaptureInformation")
        + sized(b"flatbuffer") + sized(b""),
    )
    channels = b"".join(
        record(0x04, struct.pack("<HH", channel, 1) + sized(topic)
               + sized(b"flatbuffer") + sized(b""))
        for channel, topic in [(1, b"/Dart"), (2, b"/unrelated")]
    )
    messages = b"".join(
        record(0x05, struct.pack("<HIQQ", channel, 1, log_time, publish_time) + payload)
        for channel, log_time, publish_time, payload in frames
    )
    data_end = record(0x0F, struct.pack("<I", 0))
    footer = record(0x02, struct.pack("<QQI", 0, 0, 0))
    path.write_bytes(MAGIC + header + schema + channels + messages + data_end + footer + MAGIC)


class OfflineFrameDiagnosticsTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.directory = Path(temporary.name)
        self.recording = self.directory / "fixture.mcap"
        self.output = self.directory / "logs" / "frames.jsonl"

    def make_frame(self, frame_id, data, timestamp=None):
        image = {"frame_id": frame_id, "width": 2, "height": 1,
                 "encoding": "mono8", "step": 2, "data": data}
        if timestamp is not None:
            image["timestamp"] = timestamp
        json_path = self.directory / "frame.json"
        json_path.write_text(json.dumps({"raw_image": image}), encoding="utf-8")
        subprocess.run([FLATC, "--binary", "-o", self.directory, SCHEMA, json_path], check=True)
        return json_path.with_suffix(".bin").read_bytes()

    def run_tool(self):
        self.assertTrue(TOOL.is_file(), "offline_frame_diagnostics executable is missing")
        return subprocess.run([TOOL, self.recording, self.output], capture_output=True, text=True)

    def test_keeps_image_and_recording_times_paired_in_file_order(self):
        first = self.make_frame('camera "A"', [1, 2], {"sec": 10, "nsec": 123})
        second = self.make_frame("camera B", [3, 4], {"sec": 20, "nsec": 321})
        unstamped = self.make_frame("camera C", [5, 6])
        write_mcap(self.recording, [(1, 30_000_000_004, 30_000_000_005, first),
                                    (2, 31, 31, b"ignored"),
                                    (1, 21_000_000_002, 21_000_000_001, second),
                                    (1, 32_000_000_004, 32_000_000_005, unstamped)])

        result = self.run_tool()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(str(self.output), result.stdout)
        lines = [json.loads(line) for line in self.output.read_text().splitlines()]
        self.assertEqual([
            (line["frame_index"], line["image_frame_id"], line["image_payload_time_ns"],
             line["mcap_log_time_ns"], line["mcap_publish_time_ns"], line["capture_time_ms"])
            for line in lines
        ], [(1, 'camera "A"', 10_000_000_123, 30_000_000_004, 30_000_000_005, None),
            (2, "camera B", 20_000_000_321, 21_000_000_002, 21_000_000_001, None),
            (3, "camera C", None, 32_000_000_004, 32_000_000_005, None)])
        self.assertTrue(all(line["source_mcap"] == str(self.recording)
                            and line["source_topic"] == "/Dart" for line in lines))
        self.assertTrue(all(line["image_bytes"] == 2 for line in lines))

    def test_rejects_invalid_image_without_publishing_a_partial_log(self):
        valid = self.make_frame("camera", [1, 2])
        invalid = self.make_frame("camera", [1])
        write_mcap(self.recording, [(1, 1, 1, valid), (1, 2, 2, invalid)])
        result = self.run_tool()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("frame 2", result.stderr)
        self.assertFalse(self.output.exists())

    def test_preserves_existing_output(self):
        write_mcap(self.recording, [(1, 1, 1, self.make_frame("camera", [1, 2]))])
        self.output.parent.mkdir()
        self.output.write_text("existing log\n")
        result = self.run_tool()
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(self.output.read_text(), "existing log\n")


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])
