"""tools/options_select.py: the four selection lines, the build stamp it predicts,
and the combinations it knows. No PlatformIO here (that is run_tests.py options)."""
import hashlib
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import options_select as o  # noqa: E402


class OptionsSelect(unittest.TestCase):
    def test_render_sets_only_the_four_lines(self):
        text = o.read()
        out = o.render(text, 3, True, False, True)
        self.assertEqual(o.current(out), (3, True, False, True))
        changed = [(a, b) for a, b in zip(text.splitlines(), out.splitlines()) if a != b]
        self.assertLessEqual(len(changed), 4)
        self.assertEqual(len(text.splitlines()), len(out.splitlines()))
        self.assertEqual(o.render(out, *o.current(text)), text)  # and back, byte for byte

    def test_stamp_is_build_stamp_py(self):
        # tools/build_stamp.py, written out here: sha1 over (path, bytes) of src/, first 8 hex digits.
        h = hashlib.sha1()
        for root, dirs, files in sorted(os.walk(o.SRC)):
            dirs.sort()
            for f in sorted(files):
                if f == "build_stamp.h" or not f.endswith((".h", ".cpp", ".c")):
                    continue
                p = os.path.join(root, f)
                h.update(os.path.relpath(p, o.SRC).replace(os.sep, "/").encode())
                h.update(open(p, "rb").read())
        self.assertEqual(o.stamp(), "%08x" % int(h.hexdigest()[:8], 16))
        self.assertEqual(o.stamp(o.read()), o.stamp())

    def test_every_combination_has_its_own_stamp(self):
        stamps = {o.stamp(o.render(o.read(), *v[:4])) for v in o.COMBOS.values()}
        self.assertEqual(len(stamps), len(o.COMBOS))

    def test_names_round_trip(self):
        for n, v in o.COMBOS.items():
            self.assertEqual(o.name_of(v[:4]), n)
        self.assertIsNone(o.name_of((0, False, False, True)))  # refused: D with rung 0

    def test_refused_are_refused_in_options_h(self):
        text = o.read()
        for rung in (0, 1, 4):
            self.assertIn(f"options::D_INTENT && options::A_RUNG == {rung}", text)


if __name__ == "__main__":
    unittest.main()
