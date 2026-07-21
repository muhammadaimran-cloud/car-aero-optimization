def design_car():
    # EVOLVE-BLOCK-START
    # body_length: nose-to-tail length (m) - Maximized for smoother aerodynamic profiles, a key factor in drag reduction.
    body_length = 5.5
    # max_width: widest body width (m) -- PINNED by evaluator; changing it has no effect.
    max_width = 1.85
    # max_height: roof height above ground (m) -- PINNED by evaluator; changing it has no effect.
    max_height = 1.55
    # ride_height: ground-to-underbody gap (m) - Minimized to reduce underbody drag, as lower values are beneficial.
    ride_height = 0.08
    # nose_roundness: 0.0 = blunt, 1.0 = highly rounded - Maximized to 1.0 for optimal front stagnation drag reduction.
    nose_roundness = 1.0
    # windshield_angle: rake from horizontal (deg); lower = more raked = lower drag - Set to the lowest allowed value (25.0) which is stated as "best near 25".
    windshield_angle = 25.0
    # roof_fraction: roof length as a fraction of body_length - Further reduced to 0.20 to allow for an even longer, gentler backlight slope, enhancing the fastback effect with the shallow backlight angle and potentially further reducing drag.
    roof_fraction = 0.20
    # backlight_angle: rear-window slant from horizontal (deg); ~30 is the Ahmed drag peak - Set to the lowest allowed value (8.0) to be firmly in the low-drag regime (below ~20), avoiding the problematic 25-32 degree range.
    backlight_angle = 8.0
    # boat_tail_taper: fraction of width removed at the tail (0.0 = blunt, 0.55 = max) - Set to 0.45, which is at the upper end of the optimal range (0.40-0.45) for maximum wake reduction without penalty.
    boat_tail_taper = 0.45
    # EVOLVE-BLOCK-END
    return [body_length, max_width, max_height, ride_height, nose_roundness,
            windshield_angle, roof_fraction, backlight_angle, boat_tail_taper]