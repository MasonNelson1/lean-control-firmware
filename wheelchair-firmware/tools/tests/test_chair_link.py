"""chair_link: finding the HC-06 via bluetoothctl, flash.py's target fallback,
bt_pull's direct RFCOMM transport. No Bluetooth or USB needed."""

import json
import os
import socket
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import chair_link  # noqa: E402


def fake_bluetoothctl(outputs):
    """subprocess.run stand-in: outputs maps the bluetoothctl argument tuple to its stdout."""
    def run(cmd, **_):
        return subprocess.CompletedProcess(cmd, 0, stdout=outputs.get(tuple(cmd[1:]), ""), stderr="")
    return run


class FindChairTest(unittest.TestCase):
    def setUp(self):
        p = mock.patch.object(chair_link.shutil, "which", return_value="/usr/bin/bluetoothctl")
        p.start()
        self.addCleanup(p.stop)

    def find(self, outputs, **kw):
        with mock.patch.object(chair_link.subprocess, "run", side_effect=fake_bluetoothctl(outputs)):
            return chair_link.find_chair_mac(**kw)

    def test_paired_device_found_by_name(self):
        self.assertEqual(self.find({("devices", "Paired"): "Device 11:22:33:44:55:66 LEANReciever\n"
                                                            "Device AA:BB:CC:DD:EE:FF Headphones\n"}),
                         "11:22:33:44:55:66")

    def test_old_bluez_paired_devices_command(self):
        self.assertEqual(self.find({("devices", "Paired"): "Invalid command in menu main: Paired\n",
                                    ("paired-devices",): "Device 11:22:33:44:55:66 LEANReciever\n"}),
                         "11:22:33:44:55:66")

    def test_unpaired_but_seen(self):
        self.assertEqual(self.find({("devices",): "Device 11:22:33:44:55:66 LEANReciever\n"}), "11:22:33:44:55:66")
        self.assertIsNone(self.find({("devices",): "Device 11:22:33:44:55:66 LEANReciever\n"}, paired_only=True))

    def test_classic_entry_preferred_over_ble(self):
        both = "Device 7C:00:00:00:00:01 LEANReciever\nDevice 98:DA:60:0A:41:3C LEANReciever\n"
        self.assertEqual(self.find({("devices", "Paired"): both}), chair_link.CHAIR_MAC)
        other = "Device 7C:00:00:00:00:01 LEANReciever\nDevice 98:DA:60:00:00:02 LEANReciever\n"
        self.assertEqual(self.find({("devices", "Paired"): other,
                                    ("info", "98:DA:60:00:00:02"): "\tName: LEANReciever\n\tClass: 0x00001f00\n",
                                    ("info", "7C:00:00:00:00:01"): "\tName: LEANReciever\n"}),
                         "98:DA:60:00:00:02")

    def test_nothing_known_falls_back_to_the_chair(self):
        with mock.patch.object(chair_link.subprocess, "run", side_effect=fake_bluetoothctl({})):
            self.assertEqual(chair_link.chair_mac(), chair_link.CHAIR_MAC)
            self.assertEqual(chair_link.chair_mac("98:da:60:0a:41:3c"), "98:DA:60:0A:41:3C")
            with self.assertRaises(SystemExit):
                chair_link.chair_mac("COM7")

    def test_bluetoothd_hang_gives_up(self):
        def hang(cmd, **kw):
            raise subprocess.TimeoutExpired(cmd, kw.get("timeout"))
        with mock.patch.object(chair_link.subprocess, "run", side_effect=hang):
            self.assertEqual(chair_link.bluetoothctl_devices(True), [])


class FlashTargetTest(unittest.TestCase):
    def test_target_from_another_laptop_builds_this_checkout(self):
        import flash
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "flash_target.json")
            json.dump({"dir": "C:/nowhere/on/this/laptop/wheelchair-firmware", "expect": "f0f38cf7", "what": "x"},
                      open(path, "w"))
            with mock.patch.object(flash, "TARGET", path):
                folder, expect, what = flash.target()
            self.assertEqual(folder, flash.ROOT)
            self.assertIsNone(expect)
            self.assertIn("not on this laptop", what)
            json.dump({"dir": d, "expect": "ABC", "what": "here"}, open(path, "w"))
            with mock.patch.object(flash, "TARGET", path):
                self.assertEqual(flash.target(), (d, "abc", "here"))


class RfcommTransportTest(unittest.TestCase):
    def test_send_and_recv(self):
        import bt_pull
        a, b = socket.socketpair()
        self.addCleanup(b.close)
        with mock.patch.object(bt_pull.chair_link, "open_rfcomm", return_value=a):
            t = bt_pull.RfcommTransport("98:DA:60:0A:41:3C")
        t.send(b"ping")
        self.assertEqual(b.recv(10), b"ping")
        self.assertEqual(t.recv(0.05), b"")
        b.sendall(b"BTL 1 x\n")
        self.assertEqual(t.recv(1.0), b"BTL 1 x\n")
        b.close()
        with self.assertRaises(bt_pull.PullError):
            t.recv(1.0)
        t.close()

    def test_connect_failure_is_a_pull_error(self):
        import bt_pull
        with mock.patch.object(bt_pull.chair_link, "open_rfcomm", side_effect=OSError("RFCOMM connect: refused")):
            with self.assertRaises(bt_pull.PullError):
                bt_pull.RfcommTransport("98:DA:60:0A:41:3C")


if __name__ == "__main__":
    unittest.main()
