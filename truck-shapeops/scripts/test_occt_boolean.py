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

    def test_numeric_halfspace_uses_a_point_on_the_kept_side(self):
        steps, commands, _ = parse(
            """
            profile face x 2 y 2 x -2
            set h -2
            halfspace hspace face 0 0 $h
            box b 0 0 -1 1 1 2
            bcommon result b hspace
            checkprops result -s 6
        """
        )
        self.assertEqual(steps[-1][:3], ["clip", "result", ["b"]])
        self.assertIn("halfspace hspace face 0.0 0.0 -2.0", commands)

    def test_oriented_round_profile(self):
        steps, _, _ = parse(
            """
            profile f o 1 2 3 p 0 1 0 1 0 0 d -1 0 c 1 180 x 2 c 1 180 w
            mkplane p f
            prism a p 0 -1 0
            box b 1 1 1
            bfuse result b a
            checkprops result -s 1
        """
        )
        self.assertEqual(steps[0][0], "arcprism")
        self.assertEqual(steps[0][-1][:9], [0, -1, 0, 1, 2, 3, 0, 2, 4])

    def test_blend_selects_the_translated_vertical_edge(self):
        steps, _, _ = parse(
            """
            box b 5 5 3
            ttranslate b 1 2 3
            explode b e
            blend f b 1 b_1
            plane pl 1 2 3 0 0 1 0 -1 0
            pcylinder c pl 1 2
            bfuse result f c
            checkprops result -s 1
        """
        )
        self.assertEqual(steps[2], ["fillet", "f", ["b"], [1, 1, 2, 3, 1, 2, 6]])
        self.assertEqual(steps[3][0], "placed_cylinder")

    def test_cavity_requires_an_explicit_orientation_change(self):
        commands = """
            box b 10 10 10
            box c 2 2 2 4 4 4
            bcut cut b c
            explode cut sh
            orientation cut_2 R
            emptycopy part b
            add cut_2 part
            bcommon result cut part
            checkprops result -s empty
        """
        steps, _, _ = parse(commands)
        self.assertEqual(steps[-2], ["cavity", "part", ["cut"], []])
        with self.assertRaisesRegex(ValueError, "reversed cavity"):
            parse(commands.replace("orientation cut_2 R", ""))

    def test_revolution_on_top_face_keeps_the_arc_midpoint(self):
        steps, _, _ = parse(
            """
            box b 100 100 40
            nexplode b f
            profile f S b_4 F 50 20 Y 50 C 10 180 Y -50 C 10 180
            revol r f 0 0 50 0 1 0 360
            bcut result b r
            checkprops result -s 41187.4
        """
        )
        self.assertEqual(steps[1][0], "arcrevol")
        self.assertEqual(steps[1][-1][13:19], [50, 70, 40, 40, 80, 40])

    def test_refuse_untranslated_or_unchecked_models(self):
        boxes = "box a 1 1 1\nbox b 1 1 1\n"
        operation = "bcommon result a b\n"
        check = "checkprops result -s 6"
        for extra in (
            "offset c a 1",
            "dset r unknown(1)",
            "set h [command]",
            "explode a [cmd]",
            "box [z] 1 2 3",
            "ttranslate b 0 0 1;",
        ):
            with self.subTest(extra=extra), self.assertRaises((ValueError, SyntaxError)):
                parse(boxes + extra + "\n" + operation + check)
        with self.assertRaises(ValueError):
            parse(boxes + operation)


if __name__ == "__main__":
    unittest.main()
