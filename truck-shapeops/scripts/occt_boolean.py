"""Convert supported OCCT DRAW Boolean fixtures to newline-delimited JSON and replay them."""
import argparse
import ast
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import json
import math
import operator
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile


# Rebuild a restricted numeric model. Never source an upstream Tcl script.
def number(text, variables):
    def value(e):
        if isinstance(e, ast.Constant) and type(e.value) in (int, float):
            return float(e.value)
        if isinstance(e, ast.Name) and e.id in variables:
            return variables[e.id]
        if isinstance(e, ast.UnaryOp) and isinstance(e.op, ast.USub):
            return -value(e.operand)
        if isinstance(e, ast.BinOp):
            ops = {ast.Add: operator.add, ast.Sub: operator.sub,
                   ast.Mult: operator.mul, ast.Div: operator.truediv}
            if type(e.op) in ops:
                return ops[type(e.op)](value(e.left), value(e.right))
        if isinstance(e, ast.Call) and isinstance(e.func, ast.Name) and not e.keywords:
            if e.func.id == "sqrt" and len(e.args) == 1:
                return math.sqrt(value(e.args[0]))
            if e.func.id == "atan2" and len(e.args) == 2:
                return math.atan2(*map(value, e.args))
        raise ValueError("unsupported expression")

    if text.startswith("$") and text[1:] in variables:
        return variables[text[1:]]
    x = value(ast.parse(text, mode="eval").body)
    if not math.isfinite(x):
        raise ValueError("non-finite parameter")
    return x


def polygon(args, variables):
    """Map local profile points and optional arc midpoints into the DRAW frame."""
    origin = [0.0, 0.0, 0.0]
    u, v = [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]
    x = y = 0.0
    dx, dy = 1.0, 0.0
    edges, words = [], []

    def point(x, y):
        return [a + b * x + c * y for a, b, c in zip(origin, u, v)]

    while args:
        token = args[0].lower()
        if token == "pl":
            token = "p"
        if token == "w" and len(args) == 1:
            words.append("w")
            break
        size = {"p": 6, "o": 3, "f": 2, "d": 2, "x": 1, "y": 1, "c": 2}.get(token)
        if not size or len(args) <= size:
            raise ValueError("unsupported profile")
        nums = [number(t, variables) for t in args[1 : size + 1]]
        words.extend([token, *map(str, nums)])
        args = args[size + 1 :]
        if token in ("p", "o", "f") and edges:
            raise ValueError("profile frame changed")
        if token == "p":
            n, u = nums[:3], nums[3:]
            v = [n[1] * u[2] - n[2] * u[1], n[2] * u[0] - n[0] * u[2], n[0] * u[1] - n[1] * u[0]]
            if any(not math.isclose(math.hypot(*a), 1) for a in (n, u, v)):
                raise ValueError("nonorthogonal profile frame")
        elif token == "o":
            origin = nums
        elif token == "f":
            x, y = nums
        elif token == "d":
            dx, dy = nums
            if not math.isclose(math.hypot(dx, dy), 1):
                raise ValueError("nonunit direction")
        elif token == "c":
            r, turn = nums
            if not r or turn not in (180, 360):
                raise ValueError("unsupported profile arc")
            for _ in range(int(turn / 180)):
                cx, cy = x - r * dy, y + r * dx
                edges.append((point(x, y), point(cx + abs(r) * dx, cy + abs(r) * dy)))
                x, y, dx, dy = 2 * cx - x, 2 * cy - y, -dx, -dy
        else:
            edges.append((point(x, y), None))
            direction = math.copysign(1.0, nums[0])
            dx, dy = (direction, 0.0) if token == "x" else (0.0, direction)
            x, y = x + abs(nums[0]) * dx, y + abs(nums[0]) * dy
    if not edges:
        raise ValueError("empty profile")
    if point(x, y) != edges[0][0]:
        edges.append((point(x, y), None))
    if not any(mid for _, mid in edges):
        if len(edges) < 3:
            raise ValueError("incomplete profile")
        return [a for a, _ in edges], words
    return [
        a + (mid or [(s + t) / 2 for s, t in zip(a, b)])
        for (a, mid), (b, _) in zip(edges, edges[1:] + edges[:1])
    ], words


def parse(text):
    variables = {"pi": math.pi}
    points, edges, profiles, circles, solids = {}, {}, {}, {}, set()
    planes, halfspaces, cone_bases = {}, {}, {}
    boxes, selected_edges, inner_shells, empty_solids = {}, {}, {}, set()
    sorted_faces = {}
    box_faces, unbounded, open_profiles, closed_shells = {}, {}, {}, set()
    steps, draw = [], []
    area = pair = None
    for line in text.splitlines():
        tokens = line.split()
        if not tokens or tokens[0].startswith("#") or tokens[0] in ("puts", "checkview"):
            continue
        op, *args = tokens
        if op == "checkprops" and len(args) == 3 and args[:2] == ["result", "-s"]:
            if area is not None or "result" not in solids:
                raise ValueError("ambiguous checkprops")
            area = 0.0 if args[2] == "empty" else number(args[2], variables)
            continue
        if area is not None:
            raise ValueError("command after checkprops")
        if op == "normals" and args == ["result"] and "result" in solids:
            continue
        if op in ("dset", "set") and len(args) == 2 and re.fullmatch("[A-Za-z_][A-Za-z0-9_]*", args[0]):
            variables[args[0]] = number(args[1], variables)
            continue
        if op == "nexplode" and len(args) == 2 and args[0] in boxes and args[1].lower() == "f":
            name = args[0]
            origin, size = boxes[name]
            draw.append(f"nexplode {name} f")
            # The fourth face by center on a positive axis-aligned box is its top.
            sorted_faces[name + "_4"] = [*origin[:2], origin[2] + size[2]]
            continue
        if op == "profile" and args and re.fullmatch(r"[a-zA-Z_][a-zA-Z_0-9]*", args[0]):
            if len(args) > 2 and args[1].lower() == "s" and args[2] in sorted_faces:
                points3d, words = polygon(args[3:], variables)
                origin = sorted_faces[args[2]]
                profiles[args[0]] = [[v + origin[i % 3] for i, v in enumerate(p)] for p in points3d]
                words = ["S", args[2], *words]
            else:
                profiles[args[0]], words = polygon(args[1:], variables)
            draw.append(" ".join([op, args[0], *words]))
            continue
        if op == "explode" and len(args) == 2 and args[0] in boxes and args[1].lower() == "f":
            box_faces[args[0] + "_1"] = boxes[args[0]]
            draw.append(f"explode {args[0]} F")
            continue
        if op == "prism" and len(args) == 6 and args[1] in box_faces and args[-1] == "SemiInf":
            if not re.fullmatch("[A-Za-z_][A-Za-z0-9_]*", args[0]) or [
                number(x, variables) for x in args[2:-1]
            ] != [1.0, 0.0, 0.0]:
                raise ValueError("unsupported unbounded prism")
            unbounded[args[0]] = box_faces[args[1]]
            draw.append(f"prism {args[0]} {args[1]} 1 0 0 SemiInf")
            continue
        if op == "add" and len(args) == 2 and args[0] in closed_shells and args[1] in empty_solids:
            steps.append(["copy", args[1], [args[0]], []])
            empty_solids.remove(args[1])
            solids.add(args[1])
            draw.append("add " + " ".join(args))
            continue
        if op == "explode" and len(args) == 2 and args[0] in boxes and args[1].lower() == "e":
            name = args[0]
            origin, extent = boxes[name]
            draw.append(f"explode {name} e")
            selected_edges[name + "_1"] = (name, origin + [*origin[:2], origin[2] + extent[2]])
            continue
        if op == "blend" and len(args) == 4 and args[3] in selected_edges:
            name, stock, radius, edge = args
            parent, ends = selected_edges[edge]
            if stock != parent or not re.fullmatch("[A-Za-z_][A-Za-z0-9_]*", name):
                raise ValueError("invalid blend")
            radius = number(radius, variables)
            draw.append(f"blend {name} {stock} {radius} {edge}")
            steps.append(["fillet", name, [stock], [radius, *ends]])
            solids.add(name)
            continue
        if op == "explode" and len(args) == 2 and args[0] in solids and args[1].lower() == "sh":
            name = args[0]
            draw.append("if {[llength [explode " + name + ' sh]] != 2} {error "expected a cavity"}')
            inner_shells[name + "_2"] = (name, False)
            continue
        if op == "orientation" and len(args) == 2 and args[0] in inner_shells and args[1] == "R":
            inner_shells[args[0]] = (inner_shells[args[0]][0], True)
            draw.append(f"orientation {args[0]} R")
            continue
        if (
            op == "emptycopy"
            and len(args) == 2
            and args[1] in solids
            and re.fullmatch("[A-Za-z_][A-Za-z0-9_]*", args[0])
        ):
            empty_solids.add(args[0])
            draw.append("emptycopy " + " ".join(args))
            continue
        if op == "add" and len(args) == 2 and args[0] in inner_shells and args[1] in empty_solids:
            source, reverse = inner_shells[args[0]]
            if not reverse:
                raise ValueError("expected reversed cavity")
            draw.append("add " + " ".join(args))
            steps.append(["cavity", args[1], [source], []])
            empty_solids.remove(args[1])
            solids.add(args[1])
            continue
        if op == "explode" and len(args) == 2 and args[1] == "so" and args[0] in solids:
            name = args[0]
            draw.append("if {[llength [explode " + name + ' so]] != 1} {error "multiple solids"}')
            steps.append(["single", name + "_1", [name], []])
            solids.add(name + "_1")
            continue
        if op == "explode" and len(args) == 2 and args[1].lower() == "f" and args[0] in cone_bases:
            name = args[0]
            draw.append(f"explode {name} f")
            circles[name + "_2"] = [0.0, 0.0, 0.0, cone_bases[name]]
            continue
        if op in ("psphere", "pcylinder") and len(args) > 1 and args[1] in planes:
            name, key, *nums = args
            if not re.fullmatch("[A-Za-z_][A-Za-z0-9_]*", name):
                raise ValueError("invalid solid name")
            values = [number(t, variables) for t in nums]
            frame = planes[key]
            draw.append(" ".join([op, name, key, *map(str, values)]))
            if op == "psphere" and len(values) == 1:
                steps.append([op, name, [], values])
                steps.append(["ttranslate", name, [name], frame[:3]])
            elif op == "pcylinder" and len(values) == 2 and len(frame) == 9:
                axis, radial = frame[3:6], frame[6:]
                if (
                    not math.hypot(*axis)
                    or not math.hypot(*radial)
                    or abs(sum(a * b for a, b in zip(axis, radial))) > 1e-9
                ):
                    raise ValueError("invalid cylinder frame")
                steps.append(["placed_cylinder", name, [], frame + values])
            else:
                raise ValueError("unsupported placement")
            solids.add(name)
            continue
        pair_op = None
        if op == "bop" and len(args) == 2:
            pair = args
        elif op in ("bopcommon", "bopcut", "boptuc", "bopfuse") and len(args) == 1 and pair:
            pair_op = op
            args += pair[::-1] if op == "boptuc" else pair
            op = "bcut" if op == "boptuc" else "b" + op[3:]
            pair = None
        elif op in ("copy", "tcopy") and len(args) == 2:
            op, args = "copy", args[::-1]
        arities = {"plane": (1,[3,9]), "halfspace": (2,[3]), "vertex": (1, [3]), "edge": (3, [0]), "wire": (len(args), [0]),
                   "mkplane": (2, [0, 1]), "prism": (2, [3]), "revol": (2, [7]),
                   "circle": (1, [4, 7]), "mkedge": (2, [0]), "treverse": (1, [0]),
                   "box": (1, [3, 6]), "pcylinder": (1, [2]), "psphere": (1, [1]),
                   "pcone": (1, [3]), "ptorus": (1, [2]), "trotate": (1, [7]), "ttranslate": (1, [3]),
                   "nurbsconvert": (2, [0]), "copy": (2, [0]), "bop": (2, [0]),
                   "bcommon": (3, [0]), "bcut": (3, [0]), "bfuse": (3, [0])}
        if op not in arities:
            raise ValueError("unsupported " + op)
        count, allowed = arities[op]
        if not count or len(args) - count not in allowed:
            raise ValueError("unsupported arguments to " + op)
        names = args[:count]
        if not all(re.fullmatch(r"[a-zA-Z_][a-zA-Z_0-9]*", s) for s in names):
            raise ValueError("invalid identifier")
        data = [number(t.removesuffix(",") if op == "plane" else t, variables) for t in args[count:]]
        name, *refs = names
        if pair_op:
            draw.append(pair_op + " " + name)
        else:
            draw.append(" ".join([op, *(names[::-1] if op == "copy" else names), *map(str, data)]))
        if op == "bop":
            continue
        if op == "plane":
            planes[name] = data
        elif op == "halfspace":
            profile = profiles[refs[0]]
            if len(profile) < 3 or any(len(p) != 3 for p in profile):
                raise ValueError("unsupported halfspace face")
            halfspaces[name] = sum(profile[:3], []) + data
        elif op == "ttranslate" and name in profiles:
            profiles[name] = [[n + data[i % 3] for i, n in enumerate(pt)] for pt in profiles[name]]
        elif op == "vertex":
            points[name] = data
        elif op == "edge":
            edges[name] = tuple(points[x] for x in refs)
        elif op == "circle":
            circles[name] = data
        elif op == "mkedge":
            circles[name] = circles[refs[0]]
        elif op == "wire":
            if len(refs) == 1 and refs[0] in circles:
                circles[name] = circles[refs[0]]
            else:
                wire = [edges[x] for x in refs]
                if len(wire) >= 3 and wire[0][0] == wire[1][1]:
                    wire = [(b, a) for a, b in wire]
                if len(wire) < 3 or any(a != wire[i - 1][1] for i, (a, _) in enumerate(wire) if i):
                    raise ValueError("unordered wire")
                path = [a for a, _ in wire]
                if path[0] == wire[-1][1]:
                    profiles[name] = path
                else:
                    open_profiles[name] = path + [wire[-1][1]]
        elif op == "mkplane":
            if refs[0] in circles:
                circles[name] = circles[refs[0]]
            else:
                profiles[name] = profiles[refs[0]]
        elif op == "prism" and refs[0] in edges:
            a, b = edges[refs[0]]
            profiles[name] = [a, b] + [[x + y for x, y in zip(p, data)] for p in (b, a)]
        elif op == "treverse" and name in profiles:
            profile = profiles[name]
            profiles[name] = [profile[i][:3] + profile[i - 1][3:] for i in reversed(range(len(profile)))]
        else:
            if op == "ttranslate" and name in boxes:
                origin, size = boxes[name]
                boxes[name] = ([x + dx for x, dx in zip(origin, data)], size)
            else:
                boxes.pop(name, None)
            cone_bases.pop(name, None)
            selected_edges.pop(name + "_1", None)
            if op == "box" and min(data[-3:]) > 0:
                boxes[name] = (data[:-3] or [0.0, 0.0, 0.0], data[-3:])
            if op == "pcone" and data[0] > 0 and data[1] == 0:
                cone_bases[name] = data[0]
            if op in ("bcommon", "bcut") and refs[0] in boxes and refs[1] in unbounded:
                # Clip the infinite tail beyond the farthest face of the operand.
                start, size = boxes[refs[0]]
                origin, widths = unbounded[refs[1]]
                length = max(start[0] + size[0] - origin[0], 0.0) + size[0]
                steps.append(["box", refs[1], [], origin + [length, *widths[1:]]])
                solids.add(refs[1])
            if op == "revol" and refs[0] in open_profiles:
                profile = open_profiles[refs[0]]
                if data != [0, 0, 0, 0, 0, 1, 360] or any(p[:2] != [0, 0] for p in (profile[0], profile[-1])):
                    raise ValueError("unsupported open revolution")
                closed_shells.add(name)
                profiles[refs[0]] = profile
            if op in ("bcommon", "bcut") and refs[1] in halfspaces:
                data = halfspaces[refs[1]] + [int(op == "bcut")]
                op, refs = "clip", refs[:1]
            elif op == "prism" and refs[0] in circles:
                circ = circles[refs[0]]
                axis = circ[3:6] if len(circ) == 7 else [0, 0, 1]
                if (
                    abs(abs(sum(a * b for a, b in zip(data, axis))) - math.hypot(*data) * math.hypot(*axis))
                    > 1e-9
                ):
                    raise ValueError("oblique circle prism")
                op, refs, data = "disk", [], circ[:3] + data + [circ[-1]]
            elif op in ("prism", "revol"):
                profile = profiles[refs[0]]
                if op == "revol":
                    # A complete revolution of an axial rectangle gives a post.
                    if len(profile[0]) == 6:
                        op = "arcrevol"
                    radius = max(p[0] for p in profile)
                    height = max(p[2] for p in profile)
                    if (
                        op == "revol"
                        and data == [0, 0, 0, 0, 0, 1, 360]
                        and len(profile) == 4
                        and set(map(tuple, profile)) == {(x, 0, z) for x in (0, radius) for z in (0, height)}
                    ):
                        op, refs, data = "pcylinder", [], [radius, height]
                    else:
                        refs, data = [], data + sum(profile, [])
                else:
                    if len(profile[0]) == 6:
                        op = "arcprism"
                    refs, data = [], data + [x for p in profile for x in p]
            elif op in ("trotate", "ttranslate"):
                refs = [name]
            elif op == "treverse":
                raise ValueError("reversed solid")
            if not set(refs) <= solids:
                raise ValueError("missing operand")
            solids.add(name)
            steps.append([op, name, refs, data])
    if (area is None or pair or not steps or steps[-1][1] != "result"
            or steps[-1][0] not in ("bcut", "bcommon", "bfuse", "clip")):
        raise ValueError("missing Boolean or area assertion")
    return steps, draw, area


# A trimmed face contributes 2 minus its number of connected boundary
# components. Wires touching at vertices belong to the same component.
# DRAW also counts zero-length pole edges, represented by vertices in Truck.
ORACLE = r"""
proc mass {cmd} {
    global result
    if {![regexp {Mass\s*:\s*(\S+)} [$cmd result 1e-10 -full] -> m]} {error "mass missing"}
    return $m
}
proc boundary_count {face} {
    upvar 1 $face $face
    set groups {}
    foreach wire [explode $face W] {
        set separate {}
        set merged $wire
        set i 0
        foreach group $groups {
            set total [expr {[llength [explode $group V]] + [llength [explode $merged V]]}]
            set pair ${wire}_pair[incr i]
            compound $group $merged $pair
            if {[llength [explode $pair V]] < $total} {
                set merged $pair
            } else {
                lappend separate $group
            }
        }
        set groups [linsert $separate end $merged]
    }
    return [llength $groups]
}
proc measure {} {
    global result
    if {![string match "*seems to be valid*" [checkshape result]]} {error "invalid reference"}
    set genera {}
    foreach shell [explode result Sh] {
        set stats [nbshapes $shell -t]
        foreach key {VERTEX EDGE} {
            if {![regexp [format {%s\s*:\s*(\d+)} $key] $stats -> n($key)]} {error "topology missing"}
        }
        foreach edge [explode $shell E] {
            if {[string match "*degenerated*" [dump $edge]]} {incr n(EDGE) -1}
        }
        set chi [expr {$n(VERTEX)-$n(EDGE)}]
        foreach face [explode $shell F] {
            incr chi [expr {2 - [boundary_count $face]}]
        }
        if {$chi > 2 || $chi % 2} {error "inconsistent Euler characteristic"}
        lappend genera [expr {1-$chi/2}]
    }
    return "[mass vprops] [mass sprops] [join $genera { }]"
}
"""


def draw_environment(executable, scratch):
    env = os.environ.copy()
    # Fedora ships a versioned plugin while DRAW looks for the unversioned name.
    resources = Path("/usr/share/opencascade/resources/DrawResources")
    if shutil.which(executable) == "/usr/bin/DRAWEXE" and resources.is_dir():
        env.setdefault("CSF_DrawPluginDefaults", str(resources))
        versions = {p.resolve() for p in Path("/usr/lib64").glob("libTKTopTest.so.*")}
        if len(versions) == 1 and not Path("/usr/lib64/libTKTopTest.so").exists():
            (Path(scratch) / "libTKTopTest.so").symlink_to(versions.pop())
            env["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, [scratch, env.get("LD_LIBRARY_PATH")]))
    return env


def convert(path, draw_exe, env):
    steps, commands, area = parse(path.read_text())
    script = "pload MODELING\n" + ORACLE + "\nif {[catch {\n" + "\n".join(commands) + """
    puts "OK [measure]"
} msg]} {puts "ERROR $msg"}
exit
"""
    with tempfile.NamedTemporaryFile("w", suffix=".tcl") as stream:
        stream.write(script)
        stream.flush()
        proc = subprocess.run([draw_exe, "-b", "-f", stream.name], capture_output=True,
                              text=True, errors="replace", timeout=15, env=env)
    record = next((s for s in proc.stdout.splitlines() if s.startswith(("OK ", "ERROR "))), "")
    if proc.returncode or not record.startswith("OK "):
        raise ValueError(record or "DRAW failed to load or execute")
    _, volume, measured, *genera = record.split()
    if not math.isclose(float(measured), area, rel_tol=1e-4, abs_tol=1e-7):
        raise ValueError(f"DRAW area {measured} disagrees with upstream area {area}")
    if bool(genera) != (area > 0) or not math.isfinite(float(volume)):
        raise ValueError("unexpected reference topology")
    return dict(id="/".join(path.parts[-2:]), steps=steps, area=area,
                volume=float(volume), genera=list(map(int, genera)))


def run_case(path, args):
    try:
        case = convert(path, args.draw, args.env)
    except (KeyError, SyntaxError, ValueError, ArithmeticError, subprocess.TimeoutExpired) as e:
        return "unsupported", f"{path}: {e}", None
    line = json.dumps(case, allow_nan=False, separators=(",", ":"))
    if not args.replay:
        return "converted", "", line
    try:
        proc = subprocess.run([args.replay], text=True, input=line, capture_output=True,
                              timeout=args.timeout, env={**os.environ, "RAYON_NUM_THREADS": "1"})
    except subprocess.TimeoutExpired:
        return "timeout", case["id"], line
    if proc.returncode:
        return "failed", case["id"] + " " + " ".join(proc.stderr.splitlines()[:5]).removeprefix("FAILED " + case["id"] + " ")[:500], line
    return "passed", "", line


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path, help="DRAW fixture files or grid directories")
    parser.add_argument("--draw", default="DRAWEXE")
    parser.add_argument("--replay", help="path to the compiled replay_occt_boolean example")
    parser.add_argument("--timeout", type=float, default=15, help="seconds per Truck case")
    parser.add_argument("-j", type=int, default=4)
    args = parser.parse_args()
    if not shutil.which(args.draw):
        parser.error("DRAWEXE not found, set --draw to a working executable")
    if args.replay and not shutil.which(args.replay):
        parser.error("--replay must point to the compiled replay_occt_boolean executable")
    for path in args.paths:
        if not path.exists():
            parser.error(f"no such path: {path}")
    files = [p for root in args.paths for p in (sorted(root.iterdir()) if root.is_dir() else [root])
             if p.is_file() and (root.is_file() or re.fullmatch(r"[A-Z]+[0-9]+", p.name))]
    counts = Counter()
    with tempfile.TemporaryDirectory() as scratch, ThreadPoolExecutor(max_workers=args.j) as pool:
        args.env = draw_environment(args.draw, scratch)
        for status, message, line in pool.map(lambda p: run_case(p, args), files):
            counts[status] += 1
            if line:
                print(line, flush=True)
            if message:
                print(status, message, file=sys.stderr, flush=True)
    print(dict(counts), file=sys.stderr)
    return int(not counts or any(counts[k] for k in ("failed", "timeout", "unsupported")))


if __name__ == "__main__":
    sys.exit(main())
