# WattChebyshevLab — Straight-Line Approximation Linkage Comparator CAD Kit

WattChebyshevLab is a zero-dependency, local-only CAD and kinematics workspace for comparing three approximate straight-line mechanisms:

1. **Watt's midpoint linkage** — classic symmetric rocking linkage with the tracer at the coupler midpoint.
2. **Chebyshev's lambda linkage** — canonical continuous-crank **1:2:2.5:2.5** four-bar with a collinear coupler extension.
3. **Hoekens' linkage** — a distinct velocity-oriented four-bar teaching variant using the published 2.3:1.1:2.8:2.8 proportions and `rp = 5.65` units, scaled by 10 mm.

The repository contains a parametric Python binary-STL generator, an OpenSCAD reference model, a self-contained HTML5/Canvas comparison studio, deterministic tests, and generated STL artifacts.

## Evidence boundary

**This is a CAD-render-only project snapshot.** It contains no photographs of a physical build and makes **no claim** that any part has been printed, assembled, measured, or validated on a physical printer. The generated geometry and mathematics are reproducibly audited; print fit, material strength, safety, surface finish, and real-world repeatability remain builder responsibilities.

No private personal information, network service, deployment step, registration step, or submission step is part of this repository. The studio's social-preview metadata intentionally names the existing public portfolio project address `https://aariv.xyz/watt-chebyshev-lab/`. That public portfolio address is metadata only, is never fetched during offline use, and does not disclose contact details, location, school, schedule, or a personal image.

## Quick start

Requirements: Python 3.9+ and a modern local browser. There are no package dependencies and nothing to install.

```sh
# Regenerate all binary STLs and cad/dimensions.json
python3 cad/generate_watt_chebyshev.py

# Run the complete deterministic verification suite
python3 -m unittest

# Open the offline kinematics studio in a browser
open index.html        # macOS example; double-clicking the file also works
```

The HTML studio is a single file. It does not use a CDN, external font, analytics, network request, external JavaScript, or external CSS.

## Exact kinematic models

All lengths below are millimetres. Four-bar closure is computed by direct circle-circle intersection, not iterative optimization. Straight-line deviation is measured normal to the line through the endpoints of the explicitly disclosed audit window. Velocity uniformity is the geometric ratio `ds/dθ` in mm per radian of input angle, so it is independent of motor or hand speed. The comparison table uses 1,441 endpoint-inclusive input samples for every mechanism, matching the studio, `cad/dimensions.json`, and the deterministic test suite.

| Mechanism | Defining dimensions | Disclosed straight-window | Max deviation | Stroke | Velocity variation |
| --- | --- | ---: | ---: | ---: | ---: |
| Watt | half-coupler `a=10`, equal outer bars `b=30`, tracer at midpoint | input rocker `-20°…+20°` | `0.037289 mm` | `20.543942 mm` | `13.0091%` |
| Chebyshev lambda | crank `10`, ground `20`, coupler `25`, rocker `25`, tracer radius `AP=50` | crank `90°…270°` | `0.097537 mm` | `40.000000 mm` | `26.2223%` |
| Hoekens variant | crank `11`, ground `23`, coupler `28`, rocker `28`, tracer radius `AP=56.5` | crank `90°…270°` | `0.487416 mm` | `43.409165 mm` | `29.0511%` |

These are **approximate** straight-line mechanisms, not exact straight-line generators. Watt's result is lower over a shorter rocker stroke; the table intentionally keeps stroke and velocity visible so the comparison cannot be reduced to a cherry-picked single number.

The Hoekens and classic lambda straight-line four-bars are closely related historically. This kit uses a distinct velocity-oriented Hoekens teaching proportion rather than pretending that two identical cognate constructions are independent designs.

## Printable CAD architecture

The print artifacts are flat plates; moving links are not print-in-place. Assembly previews are inspection-only STL files with links suspended in their intended horizontal z tiers.

### Indexed base plate

- Nominal plate: **150 × 110 × 4 mm**, rounded corners.
- Ten precision through-bores, ideal diameter **5.64 mm** for a nominal 5.00 mm pin shaft and **0.32 mm radial clearance**: six fixed-pivot holes and four fixture datum holes.
- Bore polygons use 64 sides with circumradius compensation so polygon flats are tangent to the ideal bore circle.
- Recessed, not raised, 0.35 mm-deep x/y index ticks at 10 mm spacing.
- The bottom face is one flat z=0 surface. Fixed-pivot pins are separate top-inserted parts used only at the two holes required by the active build; unused holes remain empty, and no pin flange protrudes below the base.

Pivot-hole coordinate table, plate-local mm:

| ID | Use | x | y |
| --- | --- | ---: | ---: |
| `H1_input` | Hoekens fixed input pivot | 42 | 47 |
| `H2_output` | Hoekens fixed output pivot | 65 | 47 |
| `C1_input` | Chebyshev fixed input pivot | 42 | 60 |
| `C2_output` | Chebyshev fixed output pivot | 62 | 60 |
| `W1_input` | Watt fixed input pivot | 40 | 70 |
| `W2_output` | Watt fixed output pivot | 100 | 90 |
| `D1_datum` … `D4_datum` | fixture/datums | (12,12), (138,12), (12,98), (138,98) | — |

### Multi-tier z-offset arms

| Body | z bottom | z top | role |
| --- | ---: | ---: | --- |
| base top | — | 4.00 mm | fixed reference |
| input link, tier 0 | 5.60 mm | 8.60 mm | crank or left Watt rocker |
| coupler, tier 1 | 11.20 mm | 14.20 mm | coupler/tracer extension |
| output link, tier 2 | 17.00 mm | 20.00 mm | rocker or right Watt rocker |

Input-to-coupler air gap: **2.60 mm**. Coupler-to-output air gap: **2.80 mm**. Both exceed the required **0.30 mm** minimum FDM clearance target. Base-to-tier-0 vertical offset: **1.60 mm**, leaving a 0.40 mm air gap below the joint-A moving-pin flange. The fixed-input pin ends at z=10.80 mm (0.40 mm below the coupler), and the joint-A moving-pin tip ends at z=16.40 mm (0.60 mm below the output link). The fixed-output pin is a slender 5 mm shaft through the lower tiers, then widens only above the coupler into a printable conical support shoulder that carries the output link at z=17.00 mm. The deterministic hardware-level audit models every moving link as a conservative capsule of radius 6.5 mm all the way to its physical tracer end, plus the fixed-pin profiles, moving-pin flanges, snap heads, spacers, and the base plate. It reports **zero rigid-body collision violations** over:

- Watt input `-31°…+68°` (991 samples; broader than the straight-line claim window),
- Chebyshev crank `0°…360°` (1441 samples),
- Hoekens crank `0°…360°` (1441 samples).

The audit records intentional horizontal overlaps at coaxial pivots and conservative unconnected crossings; they are separated vertically by the tier system. It also sweeps the slender 5 mm fixed-output shaft against unconnected input/coupler capsules and checks the moving pin hardware against the fixed pins and unconnected links. Exact tracer points are the coupler bore centers; no protruding tracer pin is part of the swept assembly. See `cad/dimensions.json` for exact counters.

Per-joint bill of materials for any one build: one fixed-input pin at the active input hole, one fixed-output pin at the active output hole, one moving-joint pin plus one 2.60 mm spacer at joint A, and one moving-joint pin plus one 2.80 mm spacer at joint B. The print plate includes spares.

`cad/dimensions.json` is canonicalized for byte reproducibility across supported Python versions. Finite floating-point values are rounded to ten decimal places, and absolute numerical noise below `1e-12` is written as zero; STL bytes are separately verified by hash.

## Generated STL artifacts

| File | Role | Triangles | Bytes | Positive signed volume | XY footprint |
| --- | --- | ---: | ---: | ---: | ---: |
| `cad/wattchebyshev_indexed_baseplate.stl` | printable base plate | 3,092 | 154,684 | 64795.491621 mm³ | 150.0 × 110.0 mm |
| `cad/wattchebyshev_link_arm_print_plate.stl` | printable loose-arm plate | 7,800 | 390,084 | 12162.310607 mm³ | 141.5 × 85.0 mm |
| `cad/wattchebyshev_snap_pin_print_plate.stl` | printable pins/spacers plate | 13,632 | 681,684 | 2566.071813 mm³ | 91.85 × 26.1 mm |
| `cad/wattchebyshev_watt_z_tier_assembly_preview.stl` | inspection-only preview | 5,692 | 284,684 | 68583.095157 mm³ | 150.0 × 110.0 mm |
| `cad/wattchebyshev_chebyshev_lambda_z_tier_assembly_preview.stl` | inspection-only preview | 5,692 | 284,684 | 68778.095157 mm³ | 150.0 × 110.0 mm |
| `cad/wattchebyshev_hoekens_z_tier_assembly_preview.stl` | inspection-only preview | 5,692 | 284,684 | 69187.595157 mm³ | 150.0 × 110.0 mm |

Every STL is binary, byte-length consistent, oriented, edge-manifold, watertight by the shared-edge audit, positive-volume, and within the 180 × 180 mm bed envelope. Each printable plate has exactly one connected shell per physical part, a planar z=0 bed face, and zero measured unsupported overhang steeper than 45 degrees. The assembly previews are marked **do not print as one piece** because the moving links are suspended in air for z-tier inspection.

## Interactive studio features

Open `index.html` locally to access:

- exact coupler curves for all three mechanisms;
- live link poses and tracer motion;
- max signed straight-line deviation in mm;
- geometric velocity-uniformity plots in mm/rad;
- side-by-side numerical comparison;
- a 30 second judge demo with cancel and replay controls;
- local SVG export of the current mechanism view;
- offline operation with `connect-src 'none'` in the Content Security Policy.

## OpenSCAD reference

`cad/watt_chebyshev_reference.scad` is a dependency-free parametric reference. Set the `part` variable to `baseplate`, `links`, `pins`, `assembly_watt`, `assembly_chebyshev`, or `assembly_hoekens`. The Python generator remains authoritative for the exact embedded triangulation and shipped binary STL artifacts.

## License and third-party notice

Project text and original geometry code are offered under the MIT License in `LICENSE`. The planar triangulation section in `cad/mesh_core.py` is a Python adaptation of the ISC-licensed Mapbox earcut algorithm; the required copyright and license text are reproduced in `THIRD_PARTY_NOTICES.md`.

## Repository layout

```text
cad/generate_watt_chebyshev.py       deterministic standard-library STL generator
cad/linkage_math.py                  exact kinematics and collision audit library
cad/mesh_core.py                     embedded triangulation/extrusion/STL kernel
cad/watt_chebyshev_reference.scad    parametric OpenSCAD reference
cad/dimensions.json                  generated machine-readable audit metadata
cad/wattchebyshev_*.stl              generated binary STL artifacts
index.html                           standalone offline HTML5/Canvas studio
tests/                               deterministic unittest suite
```

## Verification philosophy

The tests independently recompute linkage closure, straight-line deviation, velocity ratios, z-tier spacing, collision counters, binary STL topology, layout spacing, deterministic file hashes, offline-browser hygiene, OpenSCAD reference metadata, and documentation honesty. They do not access the network and they never deploy, register, publish, or submit anything.
