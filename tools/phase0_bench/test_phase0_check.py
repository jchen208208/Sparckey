"""Tests for phase0_check.py and the firmware's plain C code. No ESP32 needed.

    python -m unittest discover tools/phase0_bench
"""

import binascii
import contextlib
import io
import shutil
import struct
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import phase0_check as pc

FIRMWARE = Path(__file__).resolve().parents[2] / "firmware"


def make_packet(seq, imu=0, time_us=0, samples=4, flags=0, kind=pc.TYPE_SAMPLES, value=0):
    data = pc.HEADER.pack(pc.SYNC, kind, imu, seq, time_us & 0xFFFFFFFF, 1400, flags, samples)
    for i in range(samples):
        data += struct.pack("<6h", value + i, 0, 2048, 0, 0, 0)
    return data + struct.pack("<H", binascii.crc_hqx(data[2:], 0xFFFF))


class FakeBoard:
    """Acts like a serial port with the bench firmware behind it, on a sped-up clock."""

    def __init__(self, self_test="PASS", drop=(), flip=(), flags=None, hang_after=None, samples=(4, 4, 4, 4, 4, 5), start_us=0):
        self.self_test, self.drop, self.flip = self_test, drop, flip
        self.flags, self.hang_after, self.samples = flags or {}, hang_after, samples
        self.start_us = start_us
        self.out, self.imus, self.seq, self.cycle = bytearray(), None, 0, 0

    def write(self, data):
        for line in data.decode().split("\n"):
            if line == "TEST":
                self.out += f"SELFTEST BEGIN\r\n[{self.self_test}] a check\r\nSELFTEST {self.self_test}\r\n".encode()
            elif line.startswith("START"):
                self.imus = [int(c) for c in line[5:].strip()]
                self.out += b"STREAMING\r\n"
            elif line == "STOP":
                if self.imus:
                    self.emit(make_packet(self.seq, kind=pc.TYPE_END, samples=0))
                self.imus = None
                self.out += b"\r\nSTOPPED\r\n"

    def emit(self, packet):
        if self.seq in self.flip:
            packet = packet[:20] + bytes([packet[20] ^ 0x10]) + packet[21:]
        if self.seq not in self.drop:
            self.out += packet
        self.seq += 1

    @property
    def in_waiting(self):
        return len(self.out)

    def read(self, size):
        if self.imus and (self.hang_after is None or self.seq < self.hang_after):
            self.cycle += 1
            for imu in self.imus:
                self.emit(make_packet(self.seq, imu, self.start_us + self.cycle * 10_000,
                                      self.samples[self.cycle % len(self.samples)], self.flags.get(self.seq, 0)))
        # Odd-sized pieces, so packets get split across reads like on a real port.
        size = min(len(self.out), max(size, 101))
        data, self.out = bytes(self.out[:size]), self.out[size:]
        return data


def run(board, seconds=20, imus=(0, 1, 2)):
    """Runs the real test flow against a fake board. Returns (passed, printed text)."""
    checker, reader = pc.StreamChecker(imus), pc.PacketReader()
    text = io.StringIO()
    with contextlib.redirect_stdout(text), mock.patch.object(pc, "STALL_SECONDS", 0.2):
        if not pc.run_self_test(board):
            return False, text.getvalue()
        pc.record(board, checker, reader, seconds)
        passed = pc.print_report(checker, reader.damaged, seconds)
    return passed, text.getvalue()


class WholeRun(unittest.TestCase):
    def assert_fails_on(self, board, reason):
        passed, text = run(board)
        self.assertFalse(passed)
        self.assertRegex(text, r"\[FAIL\] " + reason)

    def test_clean_run_passes_but_is_not_the_gate(self):
        passed, text = run(FakeBoard())
        self.assertTrue(passed, text)
        self.assertIn("short or partial run", text)

    def test_full_length_run_meets_the_gate(self):
        passed, text = run(FakeBoard(), seconds=pc.GATE_SECONDS)
        self.assertTrue(passed, text)
        self.assertIn("gate met", text)

    def test_single_imu(self):
        passed, text = run(FakeBoard(), imus=(1,))
        self.assertTrue(passed, text)

    def test_esp32_clock_wrapping_is_not_an_error(self):
        passed, text = run(FakeBoard(start_us=2**32 - 5_000_000))
        self.assertTrue(passed, text)

    def test_failed_self_test_stops_the_run(self):
        passed, text = run(FakeBoard(self_test="FAIL"))
        self.assertFalse(passed)
        self.assertNotIn("Checks", text)

    def test_one_lost_packet_fails(self):
        self.assert_fails_on(FakeBoard(drop={500}), r"No missing packet numbers \(1 missing")

    def test_one_damaged_packet_fails(self):
        self.assert_fails_on(FakeBoard(flip={500}), r"No packets damaged on the way \([1-9]")

    def test_flags_fail(self):
        self.assert_fails_on(FakeBoard(flags={500: pc.FLAG_OVERRUN}), "No IMU overflow flags")
        self.assert_fails_on(FakeBoard(flags={500: pc.FLAG_BUS_ERROR}), "No failed I2C reads")
        self.assert_fails_on(FakeBoard(flags={500: pc.FLAG_CORRUPT}), "No damaged or skipped")

    def test_wrong_rate_fails(self):
        self.assert_fails_on(FakeBoard(samples=(2,)), "IMU 0 runs at about 416 Hz")

    def test_stream_that_stops_fails(self):
        self.assert_fails_on(FakeBoard(hang_after=900), "IMU 0 streamed for the whole run")


class Checker(unittest.TestCase):
    def test_restart_is_noticed(self):
        checker = pc.StreamChecker([0])
        for raw in (make_packet(0), make_packet(1), make_packet(0)):
            for packet in pc.PacketReader().feed(raw):
                checker.add(packet)
        self.assertEqual(checker.unexpected, 1)

    def test_losing_the_last_packet_is_noticed(self):
        checker, reader = pc.StreamChecker([0]), pc.PacketReader()
        for packet in reader.feed(make_packet(0) + make_packet(2, kind=pc.TYPE_END, samples=0)):
            checker.add(packet)
        self.assertEqual(checker.missing, 1)

    def test_frozen_sensor_is_noticed(self):
        checker = pc.StreamChecker([0])
        for seq in range(3):
            checker.add(pc.PacketReader().feed(make_packet(seq, samples=1))[0])
        self.assertTrue(checker.imus[0].frozen)


class Reader(unittest.TestCase):
    def test_leading_text_is_ignored(self):
        reader = pc.PacketReader()
        packets = reader.feed(b"STREAMING\r\n\xa5\x5a junk that looks like a start" + make_packet(0))
        self.assertEqual([p.seq for p in packets], [0])
        self.assertEqual(reader.damaged, 0)

    def test_one_byte_at_a_time(self):
        reader = pc.PacketReader()
        packets = [p for b in make_packet(0) + make_packet(1) for p in reader.feed(bytes([b]))]
        self.assertEqual([p.seq for p in packets], [0, 1])


class FirmwareC(unittest.TestCase):
    @unittest.skipUnless(shutil.which("gcc"), "gcc is not installed")
    def test_firmware_code_and_packet_format(self):
        components = FIRMWARE / "components"
        with tempfile.TemporaryDirectory() as folder:
            program = str(Path(folder) / "test_firmware_c.exe")
            subprocess.run(
                ["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                 f"-I{components / 'imu/include'}", f"-I{components / 'stream/include'}",
                 str(FIRMWARE / "host_tests/test_firmware_c.c"),
                 str(components / "imu/imu_fifo.c"), str(components / "stream/stream_packet.c"),
                 "-o", program],
                check=True,
            )
            result = subprocess.run([program], capture_output=True)
        self.assertEqual(result.returncode, 0, result.stderr.decode())

        reader = pc.PacketReader()
        packets = reader.feed(result.stdout)
        self.assertEqual(packets, [
            pc.Packet(pc.TYPE_SAMPLES, 2, 0x01020304, 0xFFFFFFF0, 1500, pc.FLAG_OVERRUN,
                      [(1, -2, 2048, -32768, 32767, 0), (4, 5, 6, 7, 8, 9)]),
            pc.Packet(pc.TYPE_END, 0, 0x01020305, 0, 0, 0, []),
        ])


if __name__ == "__main__":
    unittest.main()
