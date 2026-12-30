import shutil
import tempfile
import unittest
from pathlib import Path

from occt_boolean import convert, draw_environment, parse


class Conversion(unittest.TestCase):
    @unittest.skipUnless(shutil.which("DRAWEXE"), "needs OCCT DRAW")
    def test_touching_trim_wires_do_not_make_handles(self):
        with tempfile.TemporaryDirectory() as folder:
            env = draw_environment("DRAWEXE", folder)
            path = Path(folder) / "case"
            for commands, area, genus in [
                ("""pcylinder a 1 2
                    dset r sqrt(2)/2
                    box b -r -r 0 2*r 2*r 1
                    bfuse result a b""", 18.8496, 0),
                ("""box a 4 4 4
                    pcylinder b 1 6
                    ttranslate b 2 2 -1
                    bcut result a b""", 114.8496, 1),
            ]:
                path.write_text(f"{commands}\ncheckprops result -s {area}\n")
                self.assertEqual(convert(path, "DRAWEXE", env)["genera"], [genus])

    def test_reverse_cut_preserves_draw_and_swaps_truck_inputs(self):
        steps, commands, area = parse("""
            dset r sqrt(2)/2
            box a 1 1 1
            box b 0 0 0 2*r r 1
            trotate b 0 0 0 0 0 1 45
            bop a b
            boptuc result
            checkprops result -s 2.5
        """)
        self.assertEqual(commands[-2:], ["bop a b", "boptuc result"])
        self.assertEqual(steps[-1], ["bcut", "result", ["b", "a"], []])
        self.assertAlmostEqual(steps[1][3][3], 2**0.5)
        self.assertEqual(area, 2.5)

    def test_reversed_wire_order_is_preserved(self):
        steps, _, _ = parse("""
            vertex a 0 0 0
            vertex b 1 0 0
            vertex c 0 1 0
            edge x a b
            edge y b c
            edge z c a
            wire w z y x
            mkplane f w
            prism p f 0 0 1
            box q 1 1 1
            bcut result p q
            checkprops result -s empty
        """)
        self.assertEqual(steps[0][3], [0, 0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0])

    def test_refuse_untranslated_or_unchecked_models(self):
        boxes = "box a 1 1 1\nbox b 1 1 1\n"
        operation = "bcommon result a b\n"
        check = "checkprops result -s 6"
        for extra in ("offset c a 1", "dset r unknown(1)", "box [z] 1 2 3", "ttranslate b 0 0 1;"):
            with self.subTest(extra=extra), self.assertRaises((ValueError, SyntaxError)):
                parse(boxes + extra + "\n" + operation + check)
        with self.assertRaises(ValueError):
            parse(boxes + operation)


if __name__ == "__main__":
    unittest.main()
