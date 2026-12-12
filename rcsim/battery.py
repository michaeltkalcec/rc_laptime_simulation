"""2S LiPo: open-circuit voltage vs. state of charge, internal resistance and mass model."""
import numpy as np

SOC_PTS = np.array([0.0, 0.05, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00])
OCV_CELL = np.array([3.30, 3.55, 3.68, 3.74, 3.78, 3.81, 3.84, 3.87, 3.92, 3.98, 4.07, 4.20])

DEFAULTS = dict(capacity_mAh=6300, cells=2, R_int_ohm_at_6300=0.006, base_mass_g=25.0, mass_per_Ah_g=46.0)


def ocv(soc, cells=2):
    return cells * np.interp(soc, SOC_PTS, OCV_CELL)


def r_int(capacity_mAh, r_at_6300=0.006):
    return r_at_6300 * 6300.0 / capacity_mAh


def mass_kg(capacity_mAh, base_g=25.0, per_Ah_g=46.0):
    return (base_g + per_Ah_g * capacity_mAh / 1000.0) / 1000.0
