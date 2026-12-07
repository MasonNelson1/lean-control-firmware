"""Tests for tools/vesc_set.py: the allowlist agrees with the firmware's
(src/vesc_patch.h), offsets and encodings match confgenerator_6_06.c / buffer.c,
bounds and cross-field rules, the request bodies, and set / revert end to end
against a fake chair that behaves like vesc_apply.h's Patcher (compare-and-swap,
re-read, a lost reply) on the real configs of the left VESC.

    python -X utf8 -m unittest discover -s tools/tests
"""
import contextlib
import io
import json
import os
import re
import shutil
import struct
import sys
import tempfile
import unittest
import unittest.mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import chair_config as cc  # noqa: E402
import vesc_conf  # noqa: E402
import vesc_set as vs  # noqa: E402

ROOT = os.path.join(HERE, "..", "..")
FIXTURE = os.path.join(ROOT, "debugViewer", "tests", "fixtures", "vconf-real.log")
PATCH_H = os.path.join(ROOT, "src", "vesc_patch.h")
CPP_TYPES = {"U8": "u8", "U16": "uint16", "U32": "uint32", "F16": "float16", "F32Auto": "float32_auto"}


def real_configs():
    """{kind: config bytes (no command byte)} of the left VESC (id 2), 2026-11-22."""
    bufs = vesc_conf.dumps(FIXTURE)
    return {"mcconf": bytearray(bufs[(2, 14)][1][1:]), "appconf": bytearray(bufs[(2, 17)][1][1:])}


class Allowlist(unittest.TestCase):
    def test_matches_firmware(self):
        with open(PATCH_H, encoding="utf-8") as f:
            src = f.read()
        rows = re.findall(r'\{"(\w+)", (true|false), (\d+), Type::(\w+), ([\d.]+), (-?[\d.]+)f?, (-?[\d.]+)f?\}', src)
        self.assertEqual(len(rows), len(vs.ALLOW))
        for name, motor, off, t, scale, lo, hi in rows:
            f = vs.field(name)
            self.assertEqual(f.kind, "mcconf" if motor == "true" else "appconf", name)
            self.assertEqual(f.off, int(off), name)  # vesc_conf.py's layout of confgenerator_6_06.c
            self.assertEqual(f.type, CPP_TYPES[t], name)
            if f.type == "float16":
                self.assertEqual(f.scale, float(scale), name)
            self.assertEqual((float(f.lo), float(f.hi)), (float(lo), float(hi)), name)
        for name, off in re.findall(r"constexpr uint16_t (\w+)Off = (\d+);", src):
            want = {"AbsCurrentMax": "l_abs_current_max", "CurrentMax": "l_current_max", "CurrentMin": "l_current_min",
                    "StatusMsgsR1": "can_status_msgs_r1"}[name]
            self.assertEqual(vs.field(want).off, int(off))

    def test_no_motor_parameters(self):
        for name in vs.ALLOW:
            self.assertFalse(re.search(r"motor_(r|l|flux)|hall_table|sensor_mode|motor_type|offsets|poles|observer",
                                       name), name)
        with self.assertRaises(SystemExit):
            vs.parse_assignments(["foc_motor_r=0.1"])
        with self.assertRaises(SystemExit):
            vs.parse_assignments(["l_abs_current_max=60"])


class Encoding(unittest.TestCase):
    def test_float32_auto_is_ieee_and_decodes(self):
        f = vs.field("s_pid_kp")
        for v in (0.004, 0.0063, 1e-4, 25000.0, -20.0):
            b, held = vs.encode(f, v)
            self.assertEqual(b, struct.pack(">f", v))
            self.assertEqual(vesc_conf.f32_auto(b), held)
        self.assertEqual(vs.encode(f, 1e-40)[0], bytes(4))

    def test_real_config_values(self):
        conf = real_configs()
        get = lambda n: vs.decode(vs.field(n), conf[vs.field(n).kind][vs.field(n).off:vs.field(n).off + vs.field(n).len])  # noqa: E731
        self.assertAlmostEqual(get("l_abs_current_max"), 49.03, places=4)
        self.assertEqual(get("s_pid_kp"), struct.unpack(">f", struct.pack(">f", 0.004))[0])
        self.assertAlmostEqual(get("s_pid_kd_filter"), 0.2)
        self.assertEqual(get("can_status_rate_1"), 50)

    def test_float16_picks_a_value_the_vesc_keeps(self):
        f = vs.field("s_pid_kd_filter")
        self.assertEqual(vs.encode(f, 0.2)[0], struct.pack(">h", 2000))
        for v in [x / 1000 for x in range(10, 1001)]:
            b, held = vs.encode(f, v)
            n = struct.unpack(">h", b)[0]
            self.assertTrue(vs.f16_stable(n, f.scale))
            self.assertLessEqual(abs(held - v), 3 / f.scale)
        # Some int16 values drift on a VESC round trip (truncation in buffer_append_float16).
        self.assertFalse(all(vs.f16_stable(n, 10000.0) for n in range(-32768, 0)))

    def test_integers(self):
        self.assertEqual(vs.encode(vs.field("timeout_msec"), "250")[0], struct.pack(">I", 250))
        self.assertEqual(vs.encode(vs.field("can_status_rate_1"), 100)[0], struct.pack(">H", 100))
        self.assertEqual(vs.encode(vs.field("can_status_msgs_r1"), "31")[0], b"\x1f")
        with self.assertRaises(ValueError):
            vs.encode(vs.field("timeout_msec"), "250.5")
        with self.assertRaises(ValueError):
            vs.encode(vs.field("can_status_msgs_r1"), "300")

    def test_bounds_and_rules(self):
        vs.check_bounds(vs.field("l_in_current_min"), -10.0)
        with self.assertRaises(ValueError):
            vs.check_bounds(vs.field("l_in_current_min"), -10.5)
        with self.assertRaises(ValueError):
            vs.check_bounds(vs.field("s_pid_ramp_erpms_s"), 0.0)
        vs.check_rules("mcconf", {"l_abs_current_max": 49.03, "l_current_min": -24.0, "l_current_max": 32.68})
        with self.assertRaises(ValueError):
            vs.check_rules("mcconf", {"l_abs_current_max": 49.03, "l_current_min": -25.0})
        with self.assertRaises(ValueError):
            vs.check_rules("mcconf", {"l_abs_current_max": 49.03, "l_current_max": 33.0})
        vs.check_rules("appconf", {"can_status_msgs_r1": 31})
        with self.assertRaises(ValueError):
            vs.check_rules("appconf", {"can_status_msgs_r1": 30})

    def test_bodies_match_the_firmware_parser(self):
        kp = vs.field("s_pid_kp")
        body = vs.patch_body("R", "mcconf", [(kp, struct.pack(">f", 0.004), struct.pack(">f", 0.005))])
        self.assertEqual(body.hex(), "010001" + "450104" + "3b83126f" + "3ba3d70a")
        body = vs.read_body("L", "appconf", [vs.field("can_status_rate_1"), vs.field("can_status_msgs_r1")])
        self.assertEqual(body.hex(), "000102" + "0d0002" + "110001")
        # Eight 4-byte fields (the most a patch takes) fit the firmware's 104-byte request.
        eight = [(vs.field(n), bytes(4), bytes(4)) for n in vs.ALLOW
                 if vs.field(n).kind == "mcconf" and vs.field(n).len == 4][:8]
        self.assertEqual(len(eight), 8)
        body = vs.patch_body("L", "mcconf", eight)
        self.assertEqual(len(body), 91)
        self.assertTrue(cc.request_frame(0, vs.CMD_PATCH, body, vs.MAX_REQUEST))
        with self.assertRaises(ValueError):
            cc.request_frame(0, vs.CMD_PATCH, body)  # the dashboard's 48-byte limit still holds by default


class FakeChair:
    """Stands in for cc.Link: answers CMD_PATCH / CMD_READ / CMD_STATUS the way main.cpp and
    vescapply::Patcher do (jobs finish by the next status poll)."""

    def __init__(self):
        conf = real_configs()
        self.conf = {(s, k): bytearray(conf[k]) for s in "LR" for k in vs.KINDS}
        self.token, self.st, self.lose_next_reply, self.before_patch = 0, None, False, None
        self.patches = 0

    def request(self, command, body=b"", read_only=None, limit=cc.MAX_REQUEST):
        self.assertSize(body, limit)
        if command == vs.CMD_STATUS:
            return self._reader(self._status())
        side, kind, n = "LR"[body[0]], vs.KINDS[body[1]], body[2]
        at, entries = 3, []
        for _ in range(n):
            off, ln = struct.unpack_from("<HB", body, at)
            at += 3
            if command == vs.CMD_PATCH:
                entries.append((off, ln, body[at:at + ln], body[at + ln:at + 2 * ln]))
                at += 2 * ln
            else:
                entries.append((off, ln, None, None))
        assert at == len(body)
        conf = self.conf[(side, kind)]
        self.token += 1
        result = vs.OK
        if command == vs.CMD_PATCH:
            self.patches += 1
            if self.before_patch:
                self.before_patch(self)
            if any(conf[o:o + ln] != e for o, ln, e, _ in entries):
                result = vs.RESULTS.index("stale")
            else:
                for o, ln, _, v in entries:
                    conf[o:o + ln] = v
        self.st = (self.token, result, body[0], body[1], [(o, ln, bytes(conf[o:o + ln])) for o, ln, _, _ in entries])
        if self.lose_next_reply:
            self.lose_next_reply = False
            raise cc.BridgeError("lost")
        return self._reader(bytes([vs.RUNNING, self.token]))

    @staticmethod
    def assertSize(body, limit):
        assert len(body) + 6 <= limit

    def _status(self):
        if not self.st:
            return bytes([0, 14, 0, 0, 0])
        token, result, side, kind, entries = self.st
        out = bytes([token, result, side, kind, len(entries)])
        for o, ln, b in entries:
            out += struct.pack("<HB", o, ln) + b
        return out

    @staticmethod
    def _reader(data):
        return cc.Reader(data)

    def value(self, side, name):
        f = vs.field(name)
        return vs.decode(f, self.conf[(side, f.kind)][f.off:f.off + f.len])


class EndToEnd(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self._snapshots = vs.SNAPSHOTS
        vs.SNAPSHOTS = self.tmp
        self.fake = FakeChair()
        self.chair = vs.Chair(self.fake, poll=0)
        self.args = type("A", (), dict(yes=True, log=os.path.join(self.tmp, "none.csv"), host="-", port=0))()

    def tearDown(self):
        vs.SNAPSHOTS = self._snapshots
        shutil.rmtree(self.tmp)

    def run_plan(self, wanted):
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            plan = vs.plan_changes(self.chair, wanted)
            code = vs.run_plan(self.args, self.chair, plan, "test")
        return code, out.getvalue()

    def test_set_both_sides_snapshot_and_readback(self):
        code, out = self.run_plan({s: {"s_pid_kp": "0.005", "can_status_msgs_r1": "31"} for s in "LR"})
        self.assertEqual(code, 0, out)
        for s in "LR":
            self.assertEqual(self.fake.value(s, "s_pid_kp"), struct.unpack(">f", struct.pack(">f", 0.005))[0])
            self.assertEqual(self.fake.value(s, "can_status_msgs_r1"), 31)
        self.assertIn("L s_pid_kp", out)
        self.assertIn("0.004 -> 0.005", out)
        self.assertIn("written and verified", out)
        snaps = os.listdir(self.tmp)
        self.assertEqual(len(snaps), 1)
        with open(os.path.join(self.tmp, snaps[0]), encoding="utf-8") as f:
            snap = json.load(f)
        self.assertEqual(set(snap["sides"]["L"]["fields"]), set(vs.ALLOW))
        self.assertAlmostEqual(snap["sides"]["R"]["fields"]["s_pid_kp"]["value"], 0.004)
        self.assertEqual(self.fake.patches, 4)  # (L, R) x (mc, app)

        # Revert puts back exactly the snapshot's bytes.
        self.args.snapshot = os.path.join(self.tmp, snaps[0])
        self.args.left = self.args.right = False
        before = {k: bytes(v) for k, v in FakeChair().conf.items()}
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out), \
                unittest.mock.patch.object(vs.cc, "Link", lambda *a, **k: self.fake):
            vs.cmd_revert(self.args)
        for key, conf in self.fake.conf.items():
            self.assertEqual(bytes(conf), before[key], key)

    def test_dry_run_writes_nothing(self):
        self.args.yes = False
        code, out = self.run_plan({"L": {"s_pid_min_erpm": "400"}})
        self.assertEqual((code, self.fake.patches), (0, 0))
        self.assertIn("Dry run", out)
        self.assertEqual(os.listdir(self.tmp), [])

    def test_unchanged_value_sends_nothing(self):
        code, out = self.run_plan({"L": {"s_pid_kp": "0.004"}})
        self.assertEqual((code, self.fake.patches), (0, 0))
        self.assertIn("Nothing to change", out)

    def test_stale_view_is_refused(self):
        def meddle(fake):  # someone changed kp on the VESC after the tool read it
            f = vs.field("s_pid_kp")
            fake.conf[("L", "mcconf")][f.off:f.off + 4] = struct.pack(">f", 0.003)
        self.fake.before_patch = meddle
        code, out = self.run_plan({"L": {"s_pid_kp": "0.005"}})
        self.assertEqual(code, 4)
        self.assertIn("stale", out)
        self.assertEqual(self.fake.value("L", "s_pid_kp"), struct.unpack(">f", struct.pack(">f", 0.003))[0])

    def test_rules_use_the_live_abs_max(self):
        with self.assertRaises(ValueError):
            vs.plan_changes(self.chair, {"L": {"l_current_min": "-25"}})  # 49.03 / 2 = 24.5
        plan = vs.plan_changes(self.chair, {"L": {"l_current_min": "-24"}})
        self.assertEqual(len(plan), 1)

    def test_lost_reply_follows_the_job(self):
        self.fake.lose_next_reply = True
        st = self.chair.read("L", "appconf", [vs.field("timeout_msec")])
        self.assertEqual(st["timeout_msec"], struct.pack(">I", 1000))
        self.assertEqual(self.fake.token, 1)  # not sent twice


if __name__ == "__main__":
    unittest.main()
