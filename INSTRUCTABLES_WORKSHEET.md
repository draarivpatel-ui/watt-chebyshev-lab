# Instructables “Made with Math” Worksheet — WattChebyshevLab

**Contest deadline noted for planning:** January 25, 2027  
**Worksheet status:** local planning draft only; **not submitted, not registered, not published**  
**Evidence status:** CAD-render-only; no physical print claim

## 1. Working title

**WattChebyshevLab — Straight-Line Approximation Linkage Comparator CAD Kit**

## 2. One-sentence project concept

A desktop teaching-bench CAD kit, currently supported by render/math evidence rather than physical print evidence, that uses interchangeable snap-pivot arms to compare how Watt's linkage, Chebyshev's lambda linkage, and Hoekens' linkage approximate straight-line motion, paired with an offline exact-kinematics canvas studio.

## 3. Why this belongs in “Made with Math”

The project is explicitly driven by mathematical geometry rather than decorative use of a mechanism:

- four-bar closure comes from exact circle-circle intersections;
- Chebyshev lambda uses the canonical ratio `1:2:2.5:2.5` with a collinear tracer extension;
- Watt uses the classical midpoint construction with equal outer bars;
- Hoekens uses a distinct velocity-oriented ratio set;
- straightness is quantified as maximum normal deviation from an endpoint reference line in millimetres;
- velocity uniformity is quantified as variation in `ds/dθ`, not by visual impression;
- rigid-body clearance is audited as a sampled geometric inequality over the operational sweep.

## 4. Current honest evidence inventory

### Present

- Parametric standard-library Python generator: `cad/generate_watt_chebyshev.py`
- OpenSCAD reference: `cad/watt_chebyshev_reference.scad`
- Offline single-file HTML5/Canvas studio: `index.html`
- Machine-readable audit metadata: `cad/dimensions.json`
- Six generated binary STL files under `cad/`
- Deterministic local unittest suite under `tests/`

### Absent by design

- no physical print photographs;
- no claim of successful printing;
- no claim of measured physical straightness;
- no claim about PLA/PETG/ABS strength or fit;
- no private personal identifying information, contact details, location, school, schedule, or personal image;
- no hardcoded local machine paths;
- no submission or publication step.

The studio's social-preview metadata intentionally names the existing public portfolio project address `https://aariv.xyz/watt-chebyshev-lab/`. That public portfolio address is metadata only, is never fetched during offline use, and does not disclose contact details, location, school, schedule, or a personal image.

## 5. Mathematical core to explain in the future article

### Watt linkage

Use half-coupler length `a = 10 mm` and equal outer bars `b = 30 mm`. At the centered pose the fixed pivots are `(-b,-a)` and `(+b,+a)`, the outer bars point inward horizontally, and the coupler midpoint is the tracer. The disclosed straightness window is only the input-rocker range `-20°…+20°`.

### Chebyshev lambda linkage

Scale `a = 10 mm`:

- crank `1a = 10 mm`
- ground `2a = 20 mm`
- coupler `2.5a = 25 mm`
- rocker `2.5a = 25 mm`
- collinear tracer extension from the rocker joint: another `2.5a`, so `AP = 5a = 50 mm`

The continuous crank is sampled over a full rotation, while the straightness table uses the disclosed crank half-cycle `90°…270°`.

### Hoekens variant

Use the velocity-oriented teaching ratio set scaled by 10 mm:

- ground `23 mm`
- crank `11 mm`
- coupler `28 mm`
- rocker `28 mm`
- tracer radius `AP = 56.5 mm`

The same `90°…270°` crank audit window is used. The article should explain that this is a Hoekens variant and that classic lambda/Hoekens mechanisms are historically related; it should not present them as magically unrelated.

## 6. Current computed comparison numbers

These are the 1,441 endpoint-inclusive input-sample finite-difference audit figures used by the README, the studio, `cad/dimensions.json`, and the deterministic test suite.

| Mechanism | Window | Max deviation | Stroke | Velocity variation |
| --- | --- | ---: | ---: | ---: |
| Watt | input `-20°…+20°` | `0.037289 mm` | `20.543942 mm` | `13.0091%` |
| Chebyshev lambda | crank `90°…270°` | `0.097537 mm` | `40.000000 mm` | `26.2223%` |
| Hoekens | crank `90°…270°` | `0.487416 mm` | `43.409165 mm` | `29.0511%` |

Interpretation to preserve in the article: Watt is straightest over the shortest disclosed stroke in this particular dimension set; the continuous-crank lambda produces a longer approximate straight segment; the selected Hoekens variant is included for comparison and velocity discussion, not as a fabricated universal winner.

## 7. CAD design notes

- Flat print plates separate the base, loose arms, fixed pins, moving snap pins, and spacers.
- Three moving z tiers prevent accidental rigid-body collisions.
- Input-to-coupler air gap is 2.60 mm and coupler-to-output air gap is 2.80 mm, both above the 0.30 mm design minimum.
- Pin shafts are nominally 5.00 mm in diameter.
- Ideal pivot bores are 5.64 mm in diameter, a 0.32 mm radial clearance.
- Fixed-pivot pins insert from the top only at the two holes used by the active build. Their bottom ends are nominally flush with the flat z=0 base bottom, so no flange holds the plate off the table.
- The fixed-output pin is slender through the lower tiers and uses a printable conical shoulder above the coupler tier to support the output link at z=17.00 mm.
- Assembly previews are suspended inspection models and are not print-in-place parts.
- The custom tier heights leave 0.40 mm/0.60 mm pin-tip air gaps before unconnected coupler/output tiers.
- Exact tracer points are bore centers; no un-audited protruding tracer pin is required.
- The hardware-level sweep models the base, fixed-pin profiles, moving-pin flanges and snap heads, spacers, and link capsules, with zero collision violations.
- The base plate contains precision indexed holes and shallow recessed 10 mm index ticks.

## 8. Proposed future Instructable structure

1. **Introduction** — why exact straight-line motion was historically difficult.
2. **The math** — circle intersections, coupler curves, endpoint-line deviation, velocity ratio.
3. **Mechanism comparison** — Watt vs Chebyshev lambda vs Hoekens with the honest table above.
4. **CAD design** — indexed plate, z-tier arms, fixed pins, moving snap pins, spacer stacks, tracer bores.
5. **Offline simulator** — screenshots/screen recording of `index.html` if created later.
6. **Printing step** — to be written only after real printing; include printer, material, settings, failures, and measurements honestly.
7. **Assembly step** — to be written only after real assembly; include actual fit corrections.
8. **Physical validation** — compare measured tracer motion with the computed envelopes; disclose error sources.
9. **Remix guide** — parametric dimensions and OpenSCAD reference.
10. **Limitations** — friction, pin compliance, layer orientation, backlash, and FDM tolerances.

Steps 6–8 are placeholders only and must not be filled with fabricated results.

## 9. Required physical validation before any print claim

- Print all three flat print plates on one documented printer/material combination.
- Record nozzle size, layer height, material, temperatures, orientation, and slicer arithmetic.
- Measure bore and pin diameters with a calibrated tool whose resolution is stated.
- Document whether the 0.32 mm radial clearance is free-running or requires rework.
- Measure tracer deviation using a stated method; do not infer physical accuracy from CAD alone.
- Photograph failures as well as successes.
- Update the worksheet and README with a clear separation between CAD predictions and measured results.

## 10. Safety and scope notes

- Small pins and spacers are choking hazards.
- Snap features may crack if forced; do not use the kit as a load-bearing machine element.
- The bench is an educational demonstrator, not a precision metrology instrument.
- Eye protection and printer manufacturer safety guidance are the builder's responsibility during any future physical work.

## 11. Contest-preparation checklist

- [x] Local mathematical model implemented.
- [x] Local STL generator implemented.
- [x] Offline interactive comparison implemented.
- [x] Deterministic tests written.
- [x] CAD-render-only evidence boundary stated.
- [ ] Physical print completed and honestly documented.
- [ ] Physical fit and straightness measured.
- [ ] Original photographs/renders selected with accurate captions.
- [ ] Final article text reviewed for exaggerated claims.
- [ ] User manually decides whether to create an account and submit.

## 12. Submission boundary

This repository does not create an Instructables account, does not publish a draft, does not enter the contest, and does not contact any external service. Any future publication or submission is a separate manual user decision.
