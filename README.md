# Car Aero Optimization

AI-assisted aerodynamic shape optimization of a simplified 3D vehicle body. OpenEvolve varied nine geometry parameters of a parametric car body using a hand-written aerodynamic surrogate inspired by Ahmed-body rear-slant behavior, and the result was validated in SimScale CFD. Drag force dropped from 537 N to 295 N at 30 m/s, reducing Cd from 0.340 to 0.187 — a CFD-validated drag reduction of about 45% at fixed frontal area.

This project is the predecessor of [aero-surrogate](https://github.com/muhammadaimran-cloud/aero-surrogate), which replaces the hand-written surrogate used here with a machine-learned model trained on 120 CFD runs.

<p align="center">
  <img src="figures/baseline.png" width="380" alt="Baseline geometry">
  <img src="figures/optimized.png" width="380" alt="Optimized geometry">
</p>
<p align="center"><em>Baseline crossover body (left) and optimized body after 200 OpenEvolve iterations (right).</em></p>

## How it works

The baseline is a boxy crossover shape with a drag-prone 28° rear backlight angle, generated purely in Python. Nine parameters control the shape: body length, ride height, nose roundness, windshield angle, roof fraction, backlight angle, and boat-tail taper, with width and height pinned so every candidate shares the same 2.8675 m² frontal area (drag cannot be reduced by shrinking the car).

OpenEvolve evolves only the nine numbers in `initial_program.py`. The evaluator rebuilds the body from those numbers and scores it with a fast hand-written surrogate that models the main drag mechanisms, including the Ahmed-body drag peak near 30° backlight angle. Infeasible geometries are penalized. Running CFD inside the loop would have taken weeks; the surrogate made 200 iterations cheap, and CFD was reserved for validating the final design.

## Results

| Parameter | Baseline | Optimized |
|---|---|---|
| Body length | 4.20 m | 5.50 m |
| Ride height | 0.20 m | 0.08 m |
| Nose roundness | 0.30 | 1.00 |
| Windshield angle | 50.0° | 25.0° |
| Roof fraction | 0.35 | 0.20 |
| Backlight angle | 28.0° | 8.0° |
| Boat-tail taper | 0.05 | 0.45 |
| Frontal area | 2.8675 m² | 2.8675 m² (pinned) |

The optimizer rounded the nose, raked the windshield, moved the backlight angle well away from the ~30° Ahmed drag peak, and added strong boat-tailing — a longer, smoother, more tapered body at the same frontal area.

**CFD validation (SimScale, incompressible k-omega SST, 30 m/s):**

| Metric | Baseline | Optimized | Change |
|---|---|---|---|
| Total drag force | 537.0 N | 295.0 N | −45.1% |
| Pressure force (x) | 512.7 N | 257.7 N | −49.7% |
| Viscous force (x) | 24.3 N | 37.3 N | +53.6% |
| Cd | 0.340 | 0.187 | −45.1% |

Most of the reduction came from pressure drag, consistent with a smaller wake. Viscous drag increased because the optimized body is longer with more wetted area — the expected trade.

<p align="center">
  <img src="figures/baseline_velocity.png" width="420" alt="Baseline velocity contour">
  <img src="figures/optimized_velocity.png" width="420" alt="Optimized velocity contour">
</p>
<p align="center"><em>Velocity magnitude contours: the baseline (left) shows a much larger low-speed wake than the optimized body (right).</em></p>

## Repository guide

| File | Role |
|---|---|
| `initial_program.py` | the nine design parameters (the only thing OpenEvolve edits) |
| `evaluator.py` | rebuilds the body from the parameters and scores it with the hand-written aero surrogate |
| `config.yaml` | OpenEvolve configuration |
| `openevolve_output/best/` | winning design (iteration 88) and its metrics |
| `baseline_car.stl`, `*_coarse.step`, `*_dense.stl` | baseline and optimized geometry exports used for CFD |
| `figures/` | renders, meshes, and velocity contours from the report |
| `report/` | full project report (PDF) |

## Reproducing it

```bash
pip install openevolve numpy
export OPENAI_API_KEY=<your Gemini API key>
python3 -m openevolve.cli initial_program.py evaluator.py --config config.yaml --iterations 200
```

CFD validation was run manually in SimScale (incompressible, k-omega SST, velocity inlet 30 m/s, slip enclosure walls, no-slip body; ~1.0–1.5 M cells).

---

*Muhammad Abdullah Imran, Mechanical Engineering, CSULB. Successor project: [aero-surrogate](https://github.com/muhammadaimran-cloud/aero-surrogate).*
