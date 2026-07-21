# Initial simplified car body: boxy crossover baseline with a drag-prone rear slant.
# The evaluator rebuilds the body from these nine numbers and derives the hood internally.
# All lengths in meters. Angles in degrees from horizontal. Only the numbers may change.
# EVOLVE-BLOCK-START
def design_car():
    # body_length: nose-to-tail length (m)
    body_length = 4.2
    # max_width: widest body width (m) -- PINNED by evaluator; changing it has no effect
    max_width = 1.85
    # max_height: roof height above ground (m) -- PINNED by evaluator; changing it has no effect
    max_height = 1.55
    # ride_height: ground-to-underbody gap (m)
    ride_height = 0.2
    # nose_roundness: 0.0 = blunt, 1.0 = highly rounded
    nose_roundness = 0.3
    # windshield_angle: rake from horizontal (deg); lower = more raked = lower drag
    windshield_angle = 50.0
    # roof_fraction: roof length as a fraction of body_length
    roof_fraction = 0.35
    # backlight_angle: rear-window slant from horizontal (deg); ~30 is the Ahmed drag peak
    backlight_angle = 28.0
    # boat_tail_taper: fraction of width removed at the tail (0.0 = blunt, 0.55 = max)
    boat_tail_taper = 0.05
    return [body_length, max_width, max_height, ride_height, nose_roundness,
            windshield_angle, roof_fraction, backlight_angle, boat_tail_taper]
# EVOLVE-BLOCK-END
