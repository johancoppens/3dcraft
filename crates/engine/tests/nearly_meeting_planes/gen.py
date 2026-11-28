#!/usr/bin/env python3
"""Generate 3DCraft command scripts and plain data files for synthetic roof shapes.

A shape is a simple polygon outline extruded to a height, trimmed by planes. Each plane is
applied as a slab: a datum plane through three points, a sketch on it, a large rectangle,
an extrusion to the side the solid keeps, and a boolean. Wings (planes that fall away from
each other along a ridge) are intersected, wings are united, and the result is intersected
with the outline prism.

Usage: gen.py OUTDIR [--case NAME --seed N --tolerance T]   (no options: the default set)
"""
import json
import math
import os
import random
import sys

EAVE = 3.0          # eave height, m
PITCH = math.radians(35.0)
PRISM_H = 10.0      # outline extruded to this height, m
SLAB_HALF = 40.0    # half size of the rectangle on each plane, m
SLAB_DEPTH = 40.0   # extrusion depth of each slab, m
# Wing B of the L uses another depth, so that the far faces of two slabs on (nearly) the same
# plane are not themselves nearly coplanar: what is refused is then the roof faces.
SLAB_DEPTH_B = 37.0
SIGMA_H = 0.02      # plane height noise, m
SIGMA_SLOPE = 0.002 # pitch angle noise, rad (0.11 degree)


def edge_plane(a, b, outward):
    """Roof plane through the eave line a-b (at EAVE) rising inward at PITCH.

    outward: horizontal unit vector pointing out of the building across that edge.
    Returns (point, normal, along) with the normal pointing out of the solid (up/outward).
    """
    mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, EAVE)
    return {"point": mid, "outward": outward}


def realise(spec, dh, dslope):
    hx, hy = spec["outward"]
    th = PITCH + dslope
    n = (hx * math.sin(th), hy * math.sin(th), math.cos(th))
    p = (spec["point"][0], spec["point"][1], spec["point"][2] + dh)
    return p, n


# --- shapes -----------------------------------------------------------------------------

L_OUTLINE = [[0, 0], [10, 0], [10, 6], [6, 6], [6, 12], [0, 12]]
L_PLANES = {
    # wing A: the arm along x, footprint [0,10] x [0,6]
    "A_south": edge_plane((0, 0), (10, 0), (0, -1)),
    "A_north": edge_plane((0, 6), (10, 6), (0, 1)),
    "A_east": edge_plane((10, 0), (10, 6), (1, 0)),
    "A_west": edge_plane((0, 0), (0, 6), (-1, 0)),
    # wing B: the arm along y, footprint [0,6] x [0,12]
    "B_west": edge_plane((0, 0), (0, 12), (-1, 0)),
    "B_east": edge_plane((6, 0), (6, 12), (1, 0)),
    "B_north": edge_plane((0, 12), (6, 12), (0, 1)),
    "B_south": edge_plane((0, 0), (6, 0), (0, -1)),
}
# prism ∩ (wingA ∪ wingB)
L_TREE = ["intersect", "PRISM",
          ["union",
           ["intersect", "A_south", "A_north", "A_east", "A_west"],
           ["intersect", "B_west", "B_east", "B_north", "B_south"]]]

T_OUTLINE = [[0, 0], [12, 0], [12, 6], [9, 6], [9, 12], [3, 12], [3, 6], [0, 6]]
T_PLANES = {
    "S": edge_plane((0, 0), (12, 0), (0, -1)),
    "N": edge_plane((0, 6), (12, 6), (0, 1)),
    "E": edge_plane((9, 6), (9, 12), (1, 0)),
    "W": edge_plane((3, 6), (3, 12), (-1, 0)),
}
# prism ∩ (S ∩ (N ∪ (E ∩ W)))
T_TREE = ["intersect", "PRISM", ["intersect", "S", ["union", "N", ["intersect", "E", "W"]]]]

SHAPES = {
    "l_hip": (L_OUTLINE, L_PLANES, L_TREE),
    "t_cross_gable": (T_OUTLINE, T_PLANES, T_TREE),
}


def planes_for(shape, seed):
    _, specs, _ = SHAPES[shape]
    rng = random.Random(seed) if seed is not None else None
    out = {}
    for name, spec in specs.items():  # fixed order: dict insertion order
        dh = rng.gauss(0, SIGMA_H) if rng else 0.0
        ds = rng.gauss(0, SIGMA_SLOPE) if rng else 0.0
        out[name] = realise(spec, dh, ds)
    return out


# --- script writer -------------------------------------------------------------------------

def m(v):
    return f"{v:.9f} m"


def build_script(outline, planes, tree, tolerance, stl_name):
    steps = [["file.new", {"units": "m", "tolerance": tolerance}]]
    steps.append(["sketch.create", {"name": "Outline", "plane": "xy"}])
    steps.append(["sketch.polyline", {"sketch": "Outline", "closed": True,
                                      "points": [[m(x), m(y)] for x, y in outline]}])
    steps.append(["feature.extrude", {"sketch": "Outline", "distance": m(PRISM_H), "name": "PRISM"}])
    for name, (p, n) in planes.items():
        # u: horizontal, in the plane; v = n x u; then u x v = n (three points counter-clockwise
        # round the normal, so the datum normal is n, pointing out of the solid).
        hn = math.hypot(n[0], n[1])
        u = (-n[1] / hn, n[0] / hn, 0.0)
        v = (n[1] * u[2] - n[2] * u[1], n[2] * u[0] - n[0] * u[2], n[0] * u[1] - n[1] * u[0])
        p1 = tuple(p[i] + u[i] for i in range(3))
        p2 = tuple(p[i] + v[i] for i in range(3))
        steps.append(["datum.plane", {"name": f"{name}_plane",
                                      "through": [[m(c) for c in p], [m(c) for c in p1],
                                                  [m(c) for c in p2]]}])
        steps.append(["sketch.create", {"name": f"{name}_sketch", "plane": f"{name}_plane"}])
        steps.append(["sketch.rect", {"sketch": f"{name}_sketch",
                                      "from": [m(-SLAB_HALF), m(-SLAB_HALF)],
                                      "to": [m(SLAB_HALF), m(SLAB_HALF)]}])
        steps.append(["feature.extrude", {"sketch": f"{name}_sketch", "distance": m(SLAB_DEPTH_B if name.startswith("B_") else SLAB_DEPTH),
                                          "reversed": True, "name": name}])
    counter = [0]

    def emit(node):
        if isinstance(node, str):
            return node
        op, *args = node
        acc = emit(args[0])
        for arg in args[1:]:
            tool = emit(arg)
            counter[0] += 1
            name = f"{op}_{counter[0]}"
            steps.append(["feature.boolean", {"op": op, "target": acc, "tool": tool, "name": name}])
            acc = name
        return acc

    final = emit(tree)
    steps.append(["feature.rename", {"feature": final, "name": "Result"}])
    steps.append(["document.measure", {"feature": "Result", "inertia": False}])
    steps.append(["file.export", {"path": stl_name, "bodies": ["Result"]}])
    return steps


def data_file(case, shape, seed, tolerance, outline, planes):
    rows = []
    for name, (p, n) in planes.items():
        d = -(n[0] * p[0] + n[1] * p[1] + n[2] * p[2])
        rows.append({"name": name, "point": [round(c, 9) for c in p],
                     "normal": [round(c, 12) for c in n],
                     "abcd": [round(n[0], 12), round(n[1], 12), round(n[2], 12), round(d, 12)],
                     "slab_depth": SLAB_DEPTH_B if name.startswith("B_") else SLAB_DEPTH})
    return {
        "case": case,
        "shape": shape,
        "units": "m",
        "tolerance": tolerance,
        "seed": seed,
        "noise": None if seed is None else {"height_sigma_m": SIGMA_H, "pitch_sigma_rad": SIGMA_SLOPE,
                                            "rng": "Python random.Random(seed).gauss, per plane in order: height then pitch"},
        "outline": outline,
        "height": PRISM_H,
        "eave_height": EAVE,
        "pitch_deg": round(math.degrees(PITCH), 9),
        "planes": rows,
        "plane_convention": "a x + b y + c z + d = 0, (a, b, c) the unit normal pointing out of the solid; the solid keeps a x + b y + c z + d <= 0",
        "combination": SHAPES[shape][2],
    }


def write_case(outdir, case, shape, seed, tolerance):
    outline, _, tree = SHAPES[shape]
    planes = planes_for(shape, seed)
    script = build_script(outline, planes, tree, tolerance, f"{case}.stl")
    with open(os.path.join(outdir, f"{case}.json"), "w") as f:
        f.write("[\n" + ",\n".join(" " + json.dumps(s) for s in script) + "\n]\n")
    with open(os.path.join(outdir, f"{case}.data.json"), "w") as f:
        json.dump(data_file(case, shape, seed, tolerance, outline, planes), f, indent=1)
        f.write("\n")


# The default set; seeds chosen by scan.py (see README).
CASES = [
    ("l_hip_exact", "l_hip", None, 1e-6),
    ("l_hip_noisy_split", "l_hip", 13, 1e-6),
    ("l_hip_noisy_refused_1cm_a", "l_hip", 10, 0.01),
    ("l_hip_noisy_refused_1cm_b", "l_hip", 1, 0.01),
    ("l_hip_noisy_refused_1cm_c", "l_hip", 4, 0.01),
    ("t_cross_gable_exact", "t_cross_gable", None, 1e-6),
]


def main():
    outdir = sys.argv[1]
    os.makedirs(outdir, exist_ok=True)
    args = sys.argv[2:]
    if args:
        opts = dict(zip(args[::2], args[1::2]))
        case = opts["--case"]
        seed = int(opts["--seed"]) if opts.get("--seed", "none") != "none" else None
        write_case(outdir, case, opts.get("--shape", "l_hip"), seed, float(opts.get("--tolerance", 1e-6)))
        return
    for case, shape, seed, tol in CASES:
        write_case(outdir, case, shape, seed, tol)


if __name__ == "__main__":
    main()
