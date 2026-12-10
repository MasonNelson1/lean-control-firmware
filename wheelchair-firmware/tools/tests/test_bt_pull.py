"""tools/bt_pull.py against a pretend chair: the ride-log commands of
src/bt_log.h over a fake transport that loses, damages and overwrites sectors.

    python -X utf8 -m unittest tools.tests.test_bt_pull
"""
import base64
import datetime as dt
import os
import shutil
import struct
import sys
import tempfile
import unittest
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import bt_pull  # noqa: E402
import chair_config as cc  # noqa: E402
import sd_decode  # noqa: E402
import sd_encode as enc  # noqa: E402

STAMP = 0xEFA27256


def records(start_ms, n):
    """n records: a sample every 20 ms and a text line every 25th."""
    out = []
    for i in range(n):
        ms = start_ms + 20 * i
        out.append(enc.text(ms, f"DBG EVT {ms} tick n={i}") if i % 25 == 0 else
                   enc.sample(ms, mode=2, rpmL=i % 7, raw=(i, i + 1, i + 2, i + 3)))
    return out


def sectors(recs, first_seq=1):
    """The records packed into sealed RAM-store sectors, as btlog::RamSink does."""
    out, payload = {}, b""
    for r in recs:
        if len(payload) + len(r) > enc.PAYLOAD_MAX:
            out[first_seq + len(out)] = enc.data_sector(payload, 0, first_seq + len(out))
            payload = b""
        payload += r
    if payload:
        out[first_seq + len(out)] = enc.data_sector(payload, 0, first_seq + len(out))
    return out


def first_ms(sector):
    p = sector[12:12 + struct.unpack_from("<H", sector, 2)[0]]
    return struct.unpack_from("<I", p, 2)[0]


class FakeChair:
    """The firmware's side: INFO / DUMP / STOP replies as COBS frames, sectors as
    BTL lines among telemetry. Damage is injected per sequence number, once."""

    def __init__(self, store, quiet=True, kind=2, now_ms=600000):
        self.store = dict(store)
        self.quiet, self.kind, self.now_ms = quiet, kind, now_ms
        self.out = bytearray()
        self.drop_once, self.corrupt_once, self.cut_once = set(), set(), set()
        self.overwrite_after_first_dump = 0
        self.clip_end_once = False   # the radio eats the END line; telemetry carries on after it
        self.die_after_dumps = None  # the link drops after this many dumps
        self.dumps, self.sent, self.finds = [], 0, []
        self.inbuf = bytearray()
        self.chatter = False

    @property
    def oldest(self):
        return min(self.store) if self.store else 1

    @property
    def next(self):
        return max(self.store) + 1 if self.store else 1

    # transport API
    def send(self, data):
        if self.die_after_dumps is not None and len(self.dumps) >= self.die_after_dumps:
            raise ConnectionResetError("the link went down")
        self.inbuf += data
        while 0 in self.inbuf:
            i = self.inbuf.index(0)
            frame, self.inbuf = bytes(self.inbuf[:i]), self.inbuf[i + 1:]
            req = cc.cobs_decode(frame) if frame else None
            if not req or len(req) < 6 or req[0] != cc.REQUEST_TAG or cc.crc16(req[:-2]) != \
                    struct.unpack("<H", req[-2:])[0]:
                continue
            self.handle(req[2], req[3], req[4:-2])

    def recv(self, timeout):
        if self.chatter and not self.out:
            self.out += b"0,1,2,3,live telemetry after the dump\n"
        n = min(len(self.out), 1500)  # in pieces, so lines and frames split across reads
        data, self.out = bytes(self.out[:n]), self.out[n:]
        return data

    def close(self):
        pass

    # the firmware
    def reply(self, seq, command, body, status=0):
        data = bytes([cc.RESPONSE_TAG, 1, seq, command, status, 0]) + body
        self.out += b"\x00" + cc.cobs_encode(data + struct.pack("<H", cc.crc16(data)))

    def handle(self, seq, command, body):
        if command == 0x50:
            self.reply(seq, command, bytes([1, self.kind, 1, 0, int(self.quiet)]) +
                       struct.pack("<6I", STAMP, self.now_ms, self.oldest, self.next, 16000, 0))
        elif command == 0x52:
            self.reply(seq, command, b"\x00")
        elif command == 0x53:  # FIND: the newest sector whose first record is at or before ms
            (ms,) = struct.unpack("<I", body)
            self.finds.append(ms)
            held = sorted(self.store)
            at = held[0]
            for q in held:
                if first_ms(self.store[q]) <= ms:
                    at = q
            self.reply(seq, command, struct.pack("<6I", at, first_ms(self.store[at]), self.oldest, self.next,
                                                 first_ms(self.store[held[0]]), first_ms(self.store[held[-1]])))
        elif command == 0x51:
            start, count = struct.unpack("<IH", body)
            if self.kind == 0 or not self.quiet:
                self.reply(seq, command, struct.pack("<B4I", 2 if self.kind == 0 else 1, start, start, self.oldest,
                                                     self.next))
                return
            start = start or self.oldest
            end = min(start + min(count, 256), self.next)
            self.reply(seq, command, struct.pack("<B4I", 0, start, end, self.oldest, self.next))
            self.dumps.append((start, end - start))
            self.out += b"0,1,2,3,a telemetry row that slipped in\n"
            sent, at = 0, start
            self.chatter = False
            if at < self.oldest:
                last = min(self.oldest, end) - 1
                self.out += f"BTL GONE {at} {last}\n".encode()
                at = last + 1
            while at < end:
                line = b"BTL %d " % at + base64.b64encode(self.store[at]) + b"\n"
                if at in self.drop_once:
                    self.drop_once.discard(at)
                elif at in self.corrupt_once:
                    self.corrupt_once.discard(at)
                    self.out += line[:40] + (b"A" if line[40:41] != b"A" else b"B") + line[41:]
                elif at in self.cut_once:
                    self.cut_once.discard(at)
                    self.out += line[:300]  # the radio lost the rest, newline included
                else:
                    self.out += line
                sent += 1
                at += 1
            if self.clip_end_once:
                self.clip_end_once = False
                self.out += f"BTL END {start}".encode()[:10]  # clipped, no newline
                self.chatter = True
            else:
                self.out += f"BTL END {start} {sent} done\n".encode()
            self.sent += sent
            if self.overwrite_after_first_dump and len(self.dumps) == 1:
                for s in list(self.store)[:self.overwrite_after_first_dump]:
                    del self.store[s]


class BtPullTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.dir)
        self.recs = records(1000, 3000)
        self.store = sectors(self.recs)
        saved = bt_pull.SILENCE, bt_pull.say
        self.addCleanup(lambda: (setattr(bt_pull, "SILENCE", saved[0]), setattr(bt_pull, "say", saved[1])))
        bt_pull.SILENCE = 0.05
        bt_pull.say = lambda text: None

    def pull(self, chair, everything=False, minute=0, windows=None, last_s=30.0):
        return bt_pull.pull(bt_pull.Chair(chair, timeout=0.2), self.dir, windows, last_s, everything,
                            now=dt.datetime(2026, 12, 9, 15, minute))

    def decoded(self, path):
        log = sd_decode.read(path)
        return log, [i for i in log.items if i[0] in ("sample", "text") and not str(i[-1]).startswith("BT ")]

    def test_losses_and_damage_are_asked_for_again_until_complete(self):
        chair = FakeChair(self.store)
        chair.drop_once = {3, 4, 5, 90, 200}
        chair.corrupt_once = {7, 150}
        chair.cut_once = {60}
        path, text, complete = self.pull(chair, everything=True)
        self.assertTrue(complete and os.path.exists(path[:-4] + ".tap.csv") and os.path.exists(path[:-4] + ".csv"))
        log, items = self.decoded(path)
        want = sd_decode.decode(enc.build(self.recs, number=0))
        self.assertEqual(items, want.items)
        self.assertEqual(log.header["stamp"], f"{STAMP:08x}")
        self.assertTrue(log.texts[0][1].startswith("BT PULL stamp=efa27256"))
        self.assertGreater(len(chair.dumps), 1)
        self.assertNotIn("missing", text)
        # The re-asks covered only the damaged places and their small surroundings.
        self.assertLess(chair.sent, len(self.store) + 60)

    def test_only_the_marked_windows_are_fetched(self):
        chair = FakeChair(self.store, now_ms=62000)
        # Two overlapping marks (merged), one apart, one long overwritten.
        windows = [(10000, 15000), (13000, 18000), (40000, 45000), (-500000, -480000)]
        path, text, complete = self.pull(chair, windows=windows)
        log, items = self.decoded(path)
        samples = [i[1]["time_ms"] for i in items if i[0] == "sample"]
        self.assertTrue(all(9000 <= t <= 19000 or 39000 <= t <= 46000 for t in samples))
        for edge in (10000, 18000, 40000, 45000):
            self.assertTrue(any(abs(t - edge) <= 20 for t in samples), edge)  # the whole window is there
        texts = [t for _, t in log.texts]
        self.assertEqual(sum(t.startswith("BT SKIP") for t in texts), 1)
        self.assertEqual(sum(t.startswith("BT WINDOW") for t in texts), 4)
        self.assertTrue(any("not on the chair" in t for t in texts))
        self.assertLess(chair.sent, len(self.store) / 2)
        self.assertIn("sectors", text)
        self.assertTrue(complete)

    def test_no_marks_means_the_last_30_seconds(self):
        chair = FakeChair(self.store, now_ms=61000)
        path, _, _ = self.pull(chair)
        _, items = self.decoded(path)
        samples = [i[1]["time_ms"] for i in items if i[0] == "sample"]
        self.assertLess(abs(samples[0] - 31000), 400)
        self.assertEqual(samples[-1], 1000 + 20 * 2999)

    def test_a_clipped_end_line_with_telemetry_after_it_does_not_hang_the_pull(self):
        chair = FakeChair(self.store)
        chair.clip_end_once = True
        chair.drop_once = {3}
        started = dt.datetime.now()
        path, _, complete = self.pull(chair, everything=True)
        self.assertTrue(complete)
        self.assertLess((dt.datetime.now() - started).total_seconds(), 10)

    def test_a_link_that_drops_still_leaves_a_file_with_what_came(self):
        chair = FakeChair(self.store)
        chair.drop_once = {10, 11, 300}
        chair.die_after_dumps = 1  # the re-ask for 10-11 never goes out
        path, text, complete = self.pull(chair, everything=True)
        self.assertFalse(complete)
        self.assertIn("cut short", text)
        log = sd_decode.read(path)
        gaps = [t for _, t in log.texts if t.startswith("BT GAP")]
        self.assertTrue(gaps and gaps[0].startswith("BT GAP sectors 10-11"))
        self.assertIn("CUT SHORT", log.texts[0][1])

    def test_sectors_overwritten_during_the_pull_leave_a_marked_gap(self):
        chair = FakeChair(self.store)
        chair.drop_once = {2, 3}
        chair.overwrite_after_first_dump = 5  # 1..5 go before they can be asked for again
        path, text, complete = self.pull(chair, everything=True)
        self.assertIn("2 missing", text)
        self.assertFalse(complete)
        log = sd_decode.read(path)
        gaps = [t for _, t in log.texts if t.startswith("BT GAP")]
        self.assertEqual(len(gaps), 1)
        self.assertTrue(gaps[0].startswith("BT GAP sectors 2-3 (2 x 496 bytes) did not arrive"))
        self.assertEqual(log.sectors, len(self.store) + 1)  # 2 notes, the data, one gap note in place of 2 and 3

    def test_refusals(self):
        with self.assertRaisesRegex(bt_pull.PullError, "DISARM"):
            self.pull(FakeChair(self.store, quiet=False))
        with self.assertRaisesRegex(bt_pull.PullError, "Pull SD"):
            self.pull(FakeChair(self.store, kind=0))

    def test_silence_is_reported_not_hung(self):
        class Deaf(FakeChair):
            def send(self, data):
                pass
        with self.assertRaisesRegex(bt_pull.PullError, "no reply"):
            self.pull(Deaf(self.store))

    def test_requests_merge_small_holes_only(self):
        self.assertEqual(bt_pull.requests([5, 6, 7, 9, 12, 40]), (5, 8))
        self.assertEqual(bt_pull.requests(list(range(1, 1000))), (1, 256))
        self.assertEqual(bt_pull.requests([3]), (3, 1))

    def test_line_check(self):
        s = self.store[4]
        good = "BTL 4 " + base64.b64encode(s).decode()
        self.assertEqual(bt_pull.check_line(good), (4, s))
        self.assertIsNone(bt_pull.check_line("BTL 5 " + base64.b64encode(s).decode()))  # wrong number
        self.assertIsNone(bt_pull.check_line(good[:-8]))
        bad = bytearray(s)
        bad[100] ^= 1
        self.assertIsNone(bt_pull.check_line("BTL 4 " + base64.b64encode(bytes(bad)).decode()))
        self.assertIsNone(bt_pull.check_line("BTL END 1 5 done"))

    def test_the_firmware_header_and_sector_layout(self):
        """bt_pull's sealing matches the test encoder (and so src/sd_log.h)."""
        self.assertEqual(bt_pull.seal(b"abc", 3, 7), enc.data_sector(b"abc", 7, 3))
        head = bt_pull.file_header(STAMP)
        self.assertEqual(head, enc.file_header(STAMP, 0))
        self.assertEqual(struct.unpack_from("<I", head, 508)[0], zlib.crc32(head[:508]))


if __name__ == "__main__":
    unittest.main()
