"""Offline joint diagnostics. No SocketCAN access."""

import struct
import time
import unittest
from unittest.mock import patch

import can

from tools import joint_diag as diag


class Bus:
    def __init__(self, enc, issue=None):
        self.enc = enc
        self.issue = issue
        self.sent = []
        self.pending = None

    def send(self, msg, timeout):
        self.sent.append(msg)
        self.pending = msg

    def recv(self, timeout):
        tx, self.pending = self.pending, None
        if tx is None:
            return can.Message() if self.issue == "busy" else None
        j = self.enc.j
        off = tx is self.enc.off
        on = tx is self.enc.on
        if self.issue == "off" and off:
            return None
        if self.issue == "silent_cfg" and (off or on):
            return None
        status = 0x20 if j <= 3 else j | (0 if off else 16)
        pos = 0x8800 if j in (2, 3) else 0x8000
        if not off and len(self.sent) == 2:
            if self.issue == "interrupt":
                raise KeyboardInterrupt
            if self.issue == "fault":
                status = 0xA0 | j
            if self.issue == "jump":
                pos += 100
            if self.issue == "timeout":
                return None
        data = bytes([status, pos >> 8, pos & 255, 128, 8, 0, 50, 50])
        return can.Message(arbitration_id=j, is_extended_id=False, data=data,
                           timestamp=time.time() - (self.issue == "old" and not off))


class TestJointDiag(unittest.TestCase):
    def setUp(self):
        clock = patch.object(diag, "time", wraps=time).start()
        self.addCleanup(patch.stopall)
        clock.monotonic.return_value = 0
        clock.sleep.side_effect = lambda dt: setattr(
            clock.monotonic, "return_value", clock.monotonic.return_value + dt)

    def test_all(self):
        for j in range(1, 8):
            for d in (-1, 1):
                enc = diag.Encoder(j, "legacy")
                bus = Bus(enc)
                diag.operate(bus, enc, d, [])
                if j <= 3:
                    # on + zero probe + 20 move + stop + 2*off
                    self.assertEqual(len(bus.sent), 25)
                    self.assertIs(bus.sent[0], enc.on)
                    self.assertIs(bus.sent[-1], enc.off)
                    cmd = bus.sent[2]
                else:
                    self.assertEqual(len(bus.sent), 23)
                    self.assertIs(bus.sent[0], enc.on)
                    self.assertIs(bus.sent[-1], enc.off)
                    cmd = bus.sent[1]
                if j == 7:
                    self.assertEqual(cmd.arbitration_id, 0x307)
                    p, v, i = struct.unpack("<fHH", cmd.data)
                    self.assertAlmostEqual(p, .01 * d, places=3)
                    self.assertEqual((v, i), (10, 200))
                else:
                    self.assertEqual(cmd.arbitration_id, j)
                    bits = int.from_bytes(cmd.data, "big")
                    code = (bits >> (12 if j <= 3 else 36)) & 4095
                    vmax = 18 if j <= 3 else 10 if j == 4 else 30
                    sign = -1 if j in (3, 5) else 1
                    self.assertAlmostEqual((code / 4095 * 2 - 1) * vmax,
                                           sign * d * .1, delta=.015)

    def test_protocol(self):
        enc = diag.Encoder(2, "7ff")
        self.assertEqual(diag.raw(enc.on), "7FF#00020001")
        bus = Bus(enc, issue="silent_cfg")
        res = diag.operate(bus, enc, 0, [])
        self.assertEqual(diag.raw(bus.sent[0]), "7FF#00020002")
        self.assertEqual(len(bus.sent), 2)
        self.assertIn("通信正常", res)
        bus2 = Bus(enc, issue="silent_cfg")
        diag.operate(bus2, enc, 1, [])
        self.assertEqual(len(bus2.sent), 25)
        self.assertEqual(diag.raw(bus2.sent[0]), "7FF#00020001")
        self.assertEqual(diag.raw(bus2.sent[-1]), "7FF#00020002")

    def test_abort(self):
        enc = diag.Encoder(6, None)
        for issue in ("timeout", "fault", "jump", "old", "interrupt", "busy", "off"):
            bus = Bus(enc, issue)
            with self.subTest(issue=issue):
                with self.assertRaises(KeyboardInterrupt if issue == "interrupt" else diag.Stop):
                    diag.operate(bus, enc, 1, [])
                if issue == "busy":
                    self.assertFalse(bus.sent)
                elif issue == "off":
                    self.assertEqual(bus.sent[-3:], [enc.off] * 3)
                else:
                    self.assertIs(bus.sent[-1], enc.off)
                    self.assertLessEqual(len(bus.sent), 3)

    def test_invalid_feedback(self):
        enc = diag.Encoder(6, None)
        for flag in ("is_extended_id", "is_remote_frame", "is_fd", "is_error_frame"):
            msg = can.Message(arbitration_id=6, data=bytes.fromhex("1680008008003030"),
                              is_extended_id=False)
            setattr(msg, flag, True)
            self.assertIsNone(enc.decode(msg))
        self.assertIsNone(enc.decode(can.Message(arbitration_id=6, data=bytes(8),
                                                 is_extended_id=False)))
