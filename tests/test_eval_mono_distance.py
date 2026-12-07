# Run: python3 tests/test_eval_mono_distance.py   (numpy + Pillow, no GPU: the depth model is replaced by a function)
import csv
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_helpers import ROOT, person, record, run_tests, write_walk   # noqa: E402
import mono_distance as md                                                 # noqa: E402


def function_source(path, name):
    lines = open(path).read().split("\n")
    i = lines.index(next(s for s in lines if s.startswith("def %s(" % name)))
    j = next(k for k in range(i + 1, len(lines)) if lines[k] and not lines[k].startswith(" "))
    return "\n".join(lines[i:j]).rstrip()


def test_person_distance_is_the_same_code_as_on_the_nano():
    nano, here = os.path.join(ROOT, "nano_kinect_people.py"), os.path.join(ROOT, "eval", "mono_distance.py")
    assert function_source(nano, "person_distance") == function_source(here, "person_distance")
    for const in ("MIN_D, MAX_D =", "BIN =", "CLUSTER_FRAC =", "MIN_VALID =", "MIN_VALID_FRAC ="):
        a, b = [[s.split("#")[0].strip() for s in open(p) if s.startswith(const)] for p in (nano, here)]
        assert len(a) == 1 and a == b, const


def test_shrunken_box_is_the_region_person_distance_uses():
    box = [100, 50, 300, 450]
    u0, v0, u1, v1 = md.shrunken_box(box, (480, 640))
    depth = np.zeros((480, 640), np.uint16)
    depth[v0:v1, u0:u1] = 2000
    d, uv = md.person_distance(depth, box)
    assert d == 2000 and abs(uv[0] - (u0 + u1 - 1) / 2) <= 0.5 and abs(uv[1] - (v0 + v1 - 1) / 2) <= 0.5
    depth[:] = 2000
    depth[v0:v1, u0:u1] = 0
    assert md.person_distance(depth, box) == (None, None)


def test_box_height_distance_of_a_170_cm_person():
    # 1.70 m at 3 m with fx 525 is 297.5 px tall
    assert abs(md.box_height_distance([0, 50, 100, 347.5], 525.0) - 3.0) < 1e-9


def test_predicted_distance_ignores_background_outside_the_shrunken_box():
    depth = np.full((480, 640), 5.0, np.float32)
    u0, v0, u1, v1 = md.shrunken_box([200, 100, 300, 400], depth.shape)
    depth[v0:v1, u0:u1] = 2.5
    z, uv = md.predicted_distance(depth, [200, 100, 300, 400])
    assert z == 2.5 and uv == ((u0 + u1 - 1) / 2.0, (v0 + v1 - 1) / 2.0)


def test_boxes_touching_the_image_edge_are_flagged():
    assert md.touched_edges([100, 50, 300, 400], 640, 480) == ""
    assert md.touched_edges([0, 50, 300, 479], 640, 480) == "LB"
    assert md.touched_edges([100, 0, 639, 400], 640, 480) == "TR"


def test_csv_and_bin_table_of_a_small_walk():
    people = [person([100, 50, 200, 347.5], 2.5),       # fully in view: box method says 3.0, model says 2.0
              person([0, 50, 100, 479], 3.5),           # cut off
              person([300, 50, 400, 347.5], None)]      # no Kinect distance
    with tempfile.TemporaryDirectory() as d:
        walk, out = os.path.join(d, "walk"), os.path.join(d, "out")
        write_walk(walk, [record(1, "waiting", people), record(2, "tracking", people)])
        rows, table, md_text = md.run(walk, out, lambda rgb: np.full(rgb.shape[:2], 2.0, np.float32))
        saved = list(csv.DictReader(open(os.path.join(out, "boxes.csv"))))
        assert all(os.path.exists(os.path.join(out, n)) for n in ("bins.csv", "bins.md", "run_info.json"))
    assert len(rows) == len(saved) == 3 and {r["file"] for r in saved} == {"2"}
    assert [r["edge"] for r in saved] == ["", "LB", ""]
    assert float(saved[0]["box_err_m"]) == 0.5 and float(saved[0]["depth_err_m"]) == -0.5
    assert saved[2]["kinect_m"] == "" and saved[2]["depth_err_m"] == "" and float(saved[2]["depth_m"]) == 2.0
    cell = {(r["boxes"], r["method"], r["kinect_range_m"]): r for r in table}
    assert cell["all", "depth", "total"]["n"] == 2 and cell["no_edge", "depth", "total"]["n"] == 1
    assert ("no_edge", "box", "3-4") not in cell and cell["all", "box", "3-4"]["n"] == 1
    r = cell["no_edge", "box", "2-3"]
    assert abs(r["mean_err_m"] - 0.5) < 1e-9 and abs(r["mean_abs_err_pct"] - 20) < 1e-9
    assert "3 person boxes in 1 tracking frames, 1 without a Kinect distance, 1 touching" in md_text


if __name__ == "__main__":
    run_tests(globals())
