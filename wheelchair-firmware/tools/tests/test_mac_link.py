import os
import sys
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))
import chair_link
import doctor


class MacLink(unittest.TestCase):
    @mock.patch("chair_link.glob.glob")
    def test_only_unique_receiver(self, ports):
        ports.return_value = ["/dev/cu.Bluetooth-Incoming-Port", "/dev/cu.usbmodem1"]
        with self.assertRaises(OSError):
            chair_link.mac_chair_port()
        ports.return_value.append("/dev/cu.LEANReciever-SPP")
        self.assertEqual(chair_link.mac_chair_port(), ports.return_value[-1])
        ports.return_value.append("/dev/cu.LEANReciever")
        with self.assertRaises(OSError):
            chair_link.mac_chair_port()

    @mock.patch.object(sys, "platform", "darwin")
    @mock.patch("doctor.tap_running", return_value=False)
    @mock.patch("chair_link.mac_chair_port", return_value="/dev/cu.LEANReciever")
    @mock.patch("serial.Serial")
    @mock.patch("doctor.check")
    def test_read_only_probe(self, check, serial, *_):
        link = serial.return_value.__enter__.return_value
        link.readline.side_effect = [b"noise\n", b"DBG BATT lim=7.5\n"]
        doctor.bt_link_check(None)
        check.assert_called_once_with("PASS", "Chair telemetry", "/dev/cu.LEANReciever")
        link.write.assert_not_called()


class ChromeCapture(unittest.TestCase):
    def test_capture_requires_token_and_writes_both_logs(self):
        import http.client
        import io
        import threading
        import mac_capture
        with mac_capture.LocalServer() as server:
            server.token = "sample"
            server.logs = (io.StringIO(), io.StringIO())
            worker = threading.Thread(target=server.serve_forever, daemon=True)
            worker.start()
            try:
                conn = http.client.HTTPConnection(server.host, timeout=3)
                headers = {"Origin": "http://" + server.host}
                data = b"DBG BOOT stamp=12345678\r\n123,4,5\nCalibration rejected: channel R\nProfile 2 unavailable\n"
                conn.request("POST", "/capture", data, headers)
                self.assertEqual(conn.getresponse().status, 403)
                self.assertFalse(server.logs[0].getvalue())
                headers["X-Lean"] = server.token
                conn.request("POST", "/capture", data, headers)
                self.assertEqual(conn.getresponse().read(), b"4")
                import tempfile
                from pathlib import Path
                with tempfile.TemporaryDirectory() as folder:
                    path = Path(folder) / "ride.jsonl"
                    with path.open("w") as server.notes:
                        conn.request("GET", "/")
                        page = conn.getresponse().read()
                        self.assertIn(b"Download report", page)
                        self.assertNotIn(b"/*REVIEW*/", page)
                        for data in (b'{"report":"Parker 4/5"}', b'{"baseline":{"pose":"Mason"}}'):
                            conn.request("POST", "/marker", data, headers)
                            reply = conn.getresponse()
                            self.assertEqual(reply.status, 200)
                            reply.read()
                    self.assertIn("Parker 4/5", path.read_text())
                    report = path.with_suffix(".txt").read_text()
                    self.assertIn("Mason", report)
                    self.assertIn("Parker 4/5", report)
                conn.close()
                self.assertEqual(server.logs[0].getvalue(), server.logs[1].getvalue())
                self.assertIn("Calibration rejected: channel R", server.logs[0].getvalue())
                self.assertIn("Profile 2 unavailable", server.logs[0].getvalue())
                self.assertIn("DBG BOOT stamp=12345678", server.logs[0].getvalue())
            finally:
                server.shutdown()
                worker.join()

    @unittest.skipUnless(__import__("shutil").which("node"), "needs Node")
    def test_guided_session(self):
        import subprocess
        import mac_capture
        subprocess.run(["node", os.path.join(os.path.dirname(__file__), "session.test.cjs")],
                       input=mac_capture.PAGE, text=True, check=True, timeout=15)

    @unittest.skipUnless(__import__("shutil").which("node"), "needs Node")
    def test_practice_review(self):
        import subprocess
        subprocess.run(["node", os.path.join(os.path.dirname(__file__), "practice.test.cjs")],
                       check=True, timeout=15)
