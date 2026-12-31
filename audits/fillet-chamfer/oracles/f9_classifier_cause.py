#!/usr/bin/env python3
"""Cause of the F9 classifier failures; run from any directory.

BRepClass3d_SolidClassifier classifies a ray's hit against the face trim with 1e-7 in raw
UV, whatever the chart's speed. The archived parabola moves about 2700 per unit of u, so
1e-7 there spans about 2.7e-4 and every inward witness reads as on the trim. A hit on the
trim makes the classifier try another ray. When all rays fail it sets Rejected(), and
State() returns OUT for that error.

This runs f9_classifier.py unchanged and checks that chain on its rows. Exit 0 means the
explanation holds. It does not mean the classifier passes: only f9_classifier.py decides that.

Needs g++ and OCCT 7.9 with its headers (Fedora: opencascade-devel). --sdk is the prefix that
holds include/opencascade and lib64; the default is the local copy the other oracles use.
"""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

IN, OUT, ON = 0, 1, 2


def main():
    directory = Path(__file__).resolve().parent
    root = directory.parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sdk", type=Path, default=root / "target/occt-sdk/usr")
    parser.add_argument("--out", type=Path, default=root / "target/f9-classifier-cause")
    args = parser.parse_args()
    sdk, out = args.sdk.resolve(), args.out.resolve()
    if not (sdk / "include/opencascade/Standard_Version.hxx").is_file():
        parser.error(f"no OCCT headers in {sdk}; pass --sdk")
    # The oracle writes this last. It also exits 1 on a crash, which must not reuse an old run.
    results = out / "results.json"
    results.unlink(missing_ok=True)
    oracle = subprocess.run([sys.executable, str(directory / "f9_classifier.py"),
                             "--sdk", str(sdk), "--out", str(out)], stdout=subprocess.PIPE, text=True)
    if oracle.returncode not in (0, 1) or not results.is_file():
        raise RuntimeError(f"f9_classifier.py exited {oracle.returncode}")
    rows = [json.loads(line) for line in (out / "classification.jsonl").read_text().splitlines()]
    rows = [row for row in rows if "station" in row]
    command = json.loads(results.read_text())["compile_command"]
    binary = out / "f9_classifier_cause"
    command = [str(directory / "f9_classifier_cause.cpp") if part.endswith("f9_classifier.cpp") else part
               for part in command[:-1]] + [str(binary)]
    subprocess.run(command, check=True)
    env = dict(os.environ, LD_LIBRARY_PATH=str(sdk / "lib64") + ":" + os.environ.get("LD_LIBRARY_PATH", ""))
    inputs = {"original": directory / "fixtures/f9-classification/truck.step", "chart10": out / "chart10.step"}
    summary, holds = {"oracle_exit_code": oracle.returncode}, True
    for name, step in inputs.items():
        queries = [row for row in rows if row["representation"] == name]
        text = "".join(" ".join(map(repr, [row["expected"], *row["xyz"]])) + "\n" for row in queries)
        result = subprocess.run([str(binary), str(step)], input=text, env=env, text=True,
                                capture_output=True, check=True, timeout=45)
        (out / f"cause-{name}.jsonl").write_text(result.stdout)
        found = [json.loads(line) for line in result.stdout.splitlines() if line.startswith("{")]
        if [row["solid"] for row in found] != [row["actual"] for row in queries]:
            raise RuntimeError(f"{name}: states differ from f9_classifier.py")
        wrong = [row for row in found if row["solid"] != row["expected"]]
        inward = [row for row in found if row["expected"] == IN]
        summary[name] = {
            "wrong": len(wrong),
            "wrong_but_not_rejected": sum(not row["rejected"] for row in wrong),
            "rejected_inward": sum(row["rejected"] for row in inward),
            "rejected_outward_counted_as_correct":
                sum(row["rejected"] and row["solid"] == row["expected"] for row in found),
            "inward_feet": len(inward),
            "inward_feet_on_trim_at_raw_1e-7": sum(row["foot_raw"] == ON for row in inward),
            "inward_feet_inside_at_metric_1e-7": sum(row["foot_metric"] == IN for row in inward),
            "min_inward_distance_to_trim": min(row["trim_space"] for row in inward),
            "raw_1e-7_in_space": 1e-7 * max(row["u_speed"] for row in inward),
        }
        s = summary[name]
        holds &= (s["wrong_but_not_rejected"] == 0
                  and s["inward_feet_inside_at_metric_1e-7"] == s["inward_feet"]
                  and s["min_inward_distance_to_trim"] > 100 * 1e-7
                  and (s["wrong"] == 0 or s["inward_feet_on_trim_at_raw_1e-7"] == s["inward_feet"]))
    holds &= summary["chart10"]["inward_feet_on_trim_at_raw_1e-7"] == 0
    summary["explanation_holds"] = holds
    (out / "cause.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return 0 if holds else 1


if __name__ == "__main__":
    raise SystemExit(main())
