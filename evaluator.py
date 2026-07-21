import importlib.util
import math
import os
import sys
import json

# Simplified 3D car-body aerodynamic surrogate (reconciled merge).
# CFD is never called here. This evaluator ranks candidate shapes cheaply and
# can also export the watertight STL for the baseline and the optimized winner.
# Parameter order:
# [body_length, max_width, max_height, ride_height, nose_roundness,
#  windshield_angle, roof_fraction, backlight_angle, boat_tail_taper]
#
# Conventions (MUST match config.yaml and the seed):
#   windshield_angle : degrees from horizontal; LOWER = more raked = lower drag.
#   backlight_angle  : degrees from horizontal; ~30 is the Ahmed drag peak (avoid 25-30).
#   boat_tail_taper  : FRACTION of width removed at the tail, 0.0 to 0.55 (not degrees).

AIR_DENSITY = 1.225
REFERENCE_SPEED = 30.0          # m/s (~108 km/h); match this in SimScale
N_RING = 40
FRONTAL_AREA_REF = 1.80 * 1.30  # reference car frontal area for nondimensionalising
MIN_CABIN_VOLUME = 0.70         # m^3 occupant-space floor; stops the "shrink the car" exploit
PIN_WIDTH = 1.85                # frontal size pinned: optimizer evolves SHAPE, not size
PIN_HEIGHT = 1.55               # both bodies share this frontal area for a fair CFD comparison

NAMES = [
    "body_length", "max_width", "max_height", "ride_height", "nose_roundness",
    "windshield_angle", "roof_fraction", "backlight_angle", "boat_tail_taper",
]

BOUNDS = {
    "body_length": (3.0, 5.5),
    "max_width": (1.5, 2.2),
    "max_height": (1.2, 1.8),
    "ride_height": (0.08, 0.30),
    "nose_roundness": (0.0, 1.0),
    "windshield_angle": (25.0, 60.0),
    "roof_fraction": (0.15, 0.45),
    "backlight_angle": (8.0, 50.0),
    "boat_tail_taper": (0.0, 0.55),
}

# Ahmed-body-inspired Cd-vs-rear-slant table; deliberate peak at 30 deg.
AHMED_BACKLIGHT_TABLE = [
    (8.0, 0.265), (12.5, 0.285), (20.0, 0.330), (25.0, 0.390),
    (30.0, 0.460), (32.0, 0.350), (35.0, 0.330), (40.0, 0.320),
    (45.0, 0.315), (50.0, 0.315),
]


def _fail(message):
    return {"combined_score": 0.0, "feasible": 0.0, "error": str(message)}


def _load_program(program_path):
    module_name = "candidate_" + str(abs(hash(os.path.abspath(program_path))))
    spec = importlib.util.spec_from_file_location(module_name, program_path)
    if spec is None or spec.loader is None:
        raise RuntimeError("Could not load candidate module")
    module = importlib.util.module_from_spec(spec)
    sys.modules[module_name] = module
    spec.loader.exec_module(module)
    return module


def _clamp(x, lo, hi):
    if x < lo:
        return lo, 1
    if x > hi:
        return hi, 1
    return x, 0


def _interp_table(x, table):
    if x <= table[0][0]:
        return table[0][1]
    if x >= table[-1][0]:
        return table[-1][1]
    for i in range(len(table) - 1):
        x0, y0 = table[i]
        x1, y1 = table[i + 1]
        if x0 <= x <= x1:
            t = (x - x0) / (x1 - x0)
            return y0 + t * (y1 - y0)
    return table[-1][1]


def _signed_power(value, power):
    if value >= 0.0:
        return abs(value) ** power
    return -((abs(value)) ** power)


def _superellipse_ring(x, half_width, half_height, center_z, exponent, n=N_RING):
    pts = []
    hw = max(half_width, 1e-6)
    hh = max(half_height, 1e-6)
    p = max(exponent, 2.0)
    for i in range(n):
        theta = 2.0 * math.pi * i / n
        c = math.cos(theta)
        s = math.sin(theta)
        y = hw * _signed_power(c, 2.0 / p)
        z = center_z + hh * _signed_power(s, 2.0 / p)
        pts.append((x, y, z))
    return pts


def _cross_section_schedule(params):
    L, W, H, ride, nose, wind, roof_frac, backlight, boat = params

    nose_len = L * (0.10 + 0.10 * nose)
    hood_end = L * (0.30 + 0.04 * (1.0 - nose))

    wind_rad = math.radians(wind)
    cabin_rise = 0.35 * H
    windshield_run = cabin_rise / max(math.tan(wind_rad), 0.25)
    windshield_run = min(max(windshield_run, 0.25), 0.85)

    roof_start = min(max(hood_end + windshield_run, 0.40 * L), 0.58 * L)
    roof_len = roof_frac * L
    roof_end = min(roof_start + roof_len, 0.82 * L)

    back_rad = math.radians(backlight)
    rear_drop = 0.42 * H
    backlight_run = rear_drop / max(math.tan(back_rad), 0.12)
    backlight_run = min(max(backlight_run, 0.25), 1.20)

    rear_start = min(roof_end + backlight_run, 0.90 * L)
    tail_x = L

    # boat is a FRACTION (0..0.55): bigger -> narrower, lower tail.
    boat = min(max(boat, 0.0), 0.55)
    tail_width_frac = min(max(0.85 - 0.70 * boat, 0.42), 0.90)
    tail_height_frac = min(max(0.62 - 0.30 * boat, 0.35), 0.70)

    # Hood is tied to nose/windshield/roof; no separate hood design variable.
    sections = [
        (0.0,        0.06 * W, 0.10 * H, ride + 0.11 * H),
        (nose_len,   0.72 * W, 0.38 * H, ride + 0.24 * H),
        (hood_end,   0.96 * W, 0.56 * H, ride + 0.33 * H),
        (roof_start, 1.00 * W, 1.00 * H, ride + 0.50 * H),
        (roof_end,   0.98 * W, 1.00 * H, ride + 0.50 * H),
        (rear_start, 0.92 * W, 0.75 * H, ride + 0.42 * H),
        (tail_x,     tail_width_frac * W, tail_height_frac * H, ride + 0.35 * H),
    ]

    cleaned = []
    last_x = -1e9
    for x, w, h, cz in sections:
        x = min(max(x, 0.0), L)
        if x <= last_x + 1e-4:
            x = last_x + 1e-4
        x = min(x, L)
        cleaned.append((x, max(w, 0.02), max(h, 0.02), max(cz, ride + 0.02)))
        last_x = x
    cleaned[-1] = (L, cleaned[-1][1], cleaned[-1][2], cleaned[-1][3])
    return cleaned


def build_car_mesh(params):
    L, W, H, ride, nose, wind, roof_frac, backlight, boat = params
    sections = _cross_section_schedule(params)
    exponent = 2.2 + 1.3 * nose
    rings = [_superellipse_ring(x, w * 0.5, h * 0.5, cz, exponent, N_RING)
             for (x, w, h, cz) in sections]

    vertices = []
    for ring in rings:
        vertices.extend(ring)
    faces = []
    nsec = len(rings)
    n = N_RING
    for i in range(nsec - 1):
        base0 = i * n
        base1 = (i + 1) * n
        for j in range(n):
            a = base0 + j
            b = base0 + ((j + 1) % n)
            c = base1 + ((j + 1) % n)
            d = base1 + j
            faces.append((a, b, c))
            faces.append((a, c, d))
    front_center = len(vertices)
    vertices.append((rings[0][0][0], sum(p[1] for p in rings[0]) / n, sum(p[2] for p in rings[0]) / n))
    rear_center = len(vertices)
    vertices.append((rings[-1][0][0], sum(p[1] for p in rings[-1]) / n, sum(p[2] for p in rings[-1]) / n))
    for j in range(n):
        faces.append((front_center, (j + 1) % n, j))
    rear_base = (nsec - 1) * n
    for j in range(n):
        faces.append((rear_center, rear_base + j, rear_base + ((j + 1) % n)))
    return vertices, faces


def _triangle_normal(a, b, c):
    ux, uy, uz = b[0]-a[0], b[1]-a[1], b[2]-a[2]
    vx, vy, vz = c[0]-a[0], c[1]-a[1], c[2]-a[2]
    nx, ny, nz = uy*vz-uz*vy, uz*vx-ux*vz, ux*vy-uy*vx
    mag = math.sqrt(nx*nx + ny*ny + nz*nz)
    if mag <= 1e-12:
        return (0.0, 0.0, 0.0)
    return (nx/mag, ny/mag, nz/mag)


def write_ascii_stl(path, vertices, faces, name="parametric_car"):
    with open(path, "w", encoding="utf-8") as f:
        f.write("solid " + name + "\n")
        for ia, ib, ic in faces:
            a, b, c = vertices[ia], vertices[ib], vertices[ic]
            nx, ny, nz = _triangle_normal(a, b, c)
            f.write(f"  facet normal {nx:.8e} {ny:.8e} {nz:.8e}\n")
            f.write("    outer loop\n")
            for v in (a, b, c):
                f.write(f"      vertex {v[0]:.8e} {v[1]:.8e} {v[2]:.8e}\n")
            f.write("    endloop\n  endfacet\n")
        f.write("endsolid " + name + "\n")


def _surface_area(vertices, faces):
    area = 0.0
    for ia, ib, ic in faces:
        a, b, c = vertices[ia], vertices[ib], vertices[ic]
        ux, uy, uz = b[0]-a[0], b[1]-a[1], b[2]-a[2]
        vx, vy, vz = c[0]-a[0], c[1]-a[1], c[2]-a[2]
        nx, ny, nz = uy*vz-uz*vy, uz*vx-ux*vz, ux*vy-uy*vx
        area += 0.5 * math.sqrt(nx*nx + ny*ny + nz*nz)
    return area


def _score(params, clamped_count):
    L, W, H, ride, nose, wind, roof_frac, backlight, boat = params
    vertices, faces = build_car_mesh(params)
    wetted_area = _surface_area(vertices, faces)
    frontal_area = W * H

    cd_slant = _interp_table(backlight, AHMED_BACKLIGHT_TABLE)
    nose_reward = 0.030 * nose
    taper_reward = 0.120 * boat                                   # fraction-based now
    windshield_penalty = 0.0015 * (wind - 25.0)                   # monotonic: lower = better
    ride_penalty = 0.020 if ride < 0.10 else 0.0
    excessive_taper_penalty = 0.06 * max(0.0, (boat - 0.45) / 0.10) ** 2
    roof_penalty = 0.015 * max(0.0, abs(roof_frac - 0.30) - 0.10) / 0.10
    clamp_penalty = 0.10 * clamped_count

    estimated_cd = (cd_slant - nose_reward - taper_reward + windshield_penalty
                    + ride_penalty + excessive_taper_penalty + roof_penalty + clamp_penalty)
    estimated_cd = max(0.16, estimated_cd)

    # Objective = drag area, nondimensionalised ONCE by reference (no area^2 double-count).
    drag_area = estimated_cd * frontal_area
    wetted_penalty = 0.018 * max(0.0, (wetted_area / (L * W + 1e-9)) - 2.5)
    drag_objective = (drag_area / FRONTAL_AREA_REF) * (1.0 + wetted_penalty)

    # Cabin-volume floor: keep it a real car instead of shrinking to nothing.
    cabin_volume = roof_frac * L * (0.45 * H) * W * 0.60
    feasible = 1.0
    geom_penalty = 0.0
    if cabin_volume < MIN_CABIN_VOLUME:
        feasible = 0.0
        geom_penalty += 0.5 + 0.6 * (MIN_CABIN_VOLUME - cabin_volume) / MIN_CABIN_VOLUME
    if L / W < 1.9 or L / W > 3.3:
        feasible = 0.0
        geom_penalty += 0.20
    if H / W < 0.55 or H / W > 0.95:
        feasible = 0.0
        geom_penalty += 0.15

    combined_score = 1.0 / (1.0 + 2.0 * drag_objective + geom_penalty)
    # Hard cap: any infeasible design is forced below every feasible one, no matter how
    # low its drag estimate looks. FEASIBLE_CAP < the worst plausible feasible score.
    FEASIBLE_CAP = 0.30
    if feasible < 0.5:
        combined_score = min(combined_score, FEASIBLE_CAP) * 0.5
    drag_force = 0.5 * AIR_DENSITY * REFERENCE_SPEED ** 2 * estimated_cd * frontal_area

    return {
        "combined_score": float(combined_score),
        "estimated_Cd": float(estimated_cd),
        "drag_force_N": float(drag_force),
        "estimated_drag_area_m2": float(drag_area),
        "frontal_area_m2": float(frontal_area),
        "wetted_area_m2": float(wetted_area),
        "cabin_volume_m3": float(cabin_volume),
        "body_length_m": float(L), "max_width_m": float(W), "max_height_m": float(H),
        "ride_height_m": float(ride), "nose_roundness": float(nose),
        "windshield_angle_deg": float(wind), "roof_fraction": float(roof_frac),
        "backlight_angle_deg": float(backlight), "boat_tail_taper_frac": float(boat),
        "ahmed_slant_Cd_component": float(cd_slant),
        "clamped_params": float(clamped_count), "feasible": float(feasible),
        "triangle_count": float(len(faces)), "vertex_count": float(len(vertices)),
    }


def evaluate(program_path):
    try:
        module = _load_program(program_path)
        if not hasattr(module, "design_car"):
            return _fail("Missing design_car()")
        raw = module.design_car()
        if not isinstance(raw, (list, tuple)):
            return _fail("design_car() must return a list or tuple")
        if len(raw) != 9:
            return _fail("design_car() must return exactly 9 numbers")
        values = []
        for value in raw:
            if not isinstance(value, (int, float)):
                return _fail("All design variables must be numeric")
            value = float(value)
            if not math.isfinite(value):
                return _fail("Non-finite design variable")
            values.append(value)
        clamped = 0
        params = []
        for name, value in zip(NAMES, values):
            lo, hi = BOUNDS[name]
            nv, dc = _clamp(value, lo, hi)
            params.append(nv)
            clamped += dc
        # Pin frontal size so the optimizer evolves SHAPE, not size. The LLM may still
        # return width/height, but they are overridden here (clamps NOT counted, since
        # the LLM is not being penalised for a variable it cannot usefully change).
        params[1] = PIN_WIDTH
        params[2] = PIN_HEIGHT
        return _score(params, clamped)
    except Exception as exc:
        return _fail(exc)


def export_geometry(program_path, stl_path="candidate_car.stl"):
    module = _load_program(program_path)
    raw = module.design_car()
    params = []
    for name, value in zip(NAMES, raw):
        lo, hi = BOUNDS[name]
        nv, _ = _clamp(float(value), lo, hi)
        params.append(nv)
    params[1] = PIN_WIDTH
    params[2] = PIN_HEIGHT
    vertices, faces = build_car_mesh(params)
    write_ascii_stl(stl_path, vertices, faces)
    return stl_path


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(json.dumps(_fail("Usage: python evaluator.py initial_program.py [output.stl]"), indent=2))
        sys.exit(1)
    program = sys.argv[1]
    metrics = evaluate(program)
    print(json.dumps(metrics, indent=2, sort_keys=True))
    if len(sys.argv) >= 3:
        out = sys.argv[2]
        export_geometry(program, out)
        print("Wrote STL:", out)
