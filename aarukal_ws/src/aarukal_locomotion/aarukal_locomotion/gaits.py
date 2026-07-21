"""Gait phase tables: leg -> phase offset in [0, 1) within one stride cycle."""

# Classic hexapod tripod: {rf, lm, rr} and {lf, rm, lr} alternate.
TRIPOD = {
    "rf": 0.0, "lm": 0.0, "rr": 0.0,
    "lf": 0.5, "rm": 0.5, "lr": 0.5,
}

GAITS = {
    "tripod": TRIPOD,
}
