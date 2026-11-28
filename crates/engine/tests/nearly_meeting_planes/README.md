# Planes that nearly meet: an outside user's roofs

Test material from outside the project, run by [`../nearly_meeting_planes.rs`](../nearly_meeting_planes.rs).
Synthetic roofs given as numbers, in metres: a polygon outline extruded 10 m and trimmed by roof planes
that rise at 35° from eaves at 3 m, each plane a slab (a datum plane through three points, a sketch, a
rectangle, an extrusion, a boolean), the slabs combined by a tree of booleans.

## Author, source and licence

The six scripts, their six data files and the generator in the table below were written by **maarteNNNN**
(GitHub) and given in [issue 3](https://github.com/johancoppens/3dcraft/issues/3) of the public repository
as the gist <https://gist.github.com/maarteNNNN/e5aacdcb26d64edf1e16dfb6c4efc643>. They are copied
unchanged, byte for byte, from the gist at its only revision, `b514df53e860d3f4a35ace1e007f8c74434bcd9e`,
of 2026-11-20. On 2026-11-21 they wrote in the issue: "Yes: the six scripts, their data files
and the generator may go into 3DCraft's repository as test material under the project's MIT licence, with
me named as their author." So these files are under the MIT licence of this repository (the terms of
[`LICENSE`](../../../../LICENSE) at its root), with maarteNNNN as their author. The gist's own `README.md`
(how the cases are built, the noise, what they observed on 0.2.1) is not copied, as the permission does not
name it: read it in the gist.

| File | What it is |
|---|---|
| `l_hip_exact.json` | An L-shaped hipped roof over two arms 6 m wide, `PRISM ∩ (wingA ∪ wingB)`, each wing the intersection of its four slabs; exact planes, so four of them meet in single points (tolerance 1e-6 m) |
| `l_hip_noisy_split.json` | The same with every plane's height and pitch perturbed (seed 13, tolerance 1e-6 m): the points where four planes meet split into short edges |
| `l_hip_noisy_refused_1cm_a.json`, `_b.json`, `_c.json` | The same at seeds 10, 1 and 4 and a tolerance of 1 cm: refused at the union of the wings (`union_7`) |
| `t_cross_gable_exact.json` | Crossing gables over a T, `PRISM ∩ (S ∩ (N ∪ (E ∩ W)))`; exact planes (tolerance 1e-6 m) |
| `*.data.json` | Each script's input as plain numbers: the outline, and each plane as a point and a normal and as `a x + b y + c z + d = 0` |
| `gen.py` | The generator of the scripts and the data files, with fixed seeds (`python3 gen.py OUTDIR`) |

Each of these six scripts runs as it is, `craft3d-cli run --script l_hip_exact.json`, and ends with
`document.measure` and a `file.export` of the result to an STL file in the working folder.

## 3DCraft's own

`l_hip_planecut.json` and this README are 3DCraft's (MIT, the project's). The script is `l_hip_exact`
rebuilt with `feature.planeCut`: each wing a block cut by its own four planes, the wings united, the outline
prism intersected once at the end, 8 history entries instead of 34. It was given back in the same issue on
2026-11-28 with 3DCraft 0.3.0, one step per line as there. It ends with the last boolean: the test adds
the `document.measure` and the `file.export` that the six scripts end with.
