"""
Brushless motor + ESC + drivetrain (same physics as the original motor.py).

The original model used R_total = R_motor + 0.45 Ohm to match measured motor data. That lump is
split here into named parts; 'R_fit_ohm' is the remaining calibration term (it most likely also
covers effects that are not modelled explicitly, e.g. drivetrain/tire losses).

Throttle limit ('duty') = ESC PWM duty limit: the motor sees duty * V_bat.
"""
import numpy as np

DEFAULTS = dict(Kv=2600.0, R_motor_ohm=0.0551, R_esc_ohm=0.03, R_wiring_ohm=0.02, R_fit_ohm=0.40,
                I_max_A=50.0, gear_ratio=4.5, eta_drivetrain=0.85, CdA_m2=0.01, rho=1.2,
                crr=0.03, brake_backemf_factor=0.5)


class Powertrain:
    def __init__(self, params, tire_radius_mm, V_bat, duty=1.0, R_battery_ohm=0.0):
        p = dict(DEFAULTS)
        p.update(params or {})
        self.p = p
        self.r = tire_radius_mm / 1000.0
        self.V = float(V_bat)
        self.duty = float(duty)
        self.Kv_rad = p["Kv"] * 2 * np.pi / 60
        self.Kt = 1 / self.Kv_rad
        self.R = p["R_motor_ohm"] + p["R_esc_ohm"] + p["R_wiring_ohm"] + p["R_fit_ohm"] + R_battery_ohm

    def rpm(self, v):
        return np.asarray(v) * self.p["gear_ratio"] / (2 * np.pi * self.r) * 60

    def back_emf(self, v):
        return self.rpm(v) / self.p["Kv"]

    def drive_force(self, v):
        i = np.clip((self.duty * self.V - self.back_emf(v)) / self.R, 0.0, self.p["I_max_A"])
        return i * self.Kt * self.p["gear_ratio"] / self.r * self.p["eta_drivetrain"]

    def brake_force(self, v):
        # empirical brake model from the original code
        i = np.minimum((self.V + self.p["brake_backemf_factor"] * self.back_emf(v)) / self.R, self.p["I_max_A"])
        return i * self.Kt * self.p["gear_ratio"] / self.r

    def resistance(self, v, mass):
        p = self.p
        return 0.5 * p["rho"] * p["CdA_m2"] * np.asarray(v) ** 2 + p["crr"] * mass * 9.81

    def battery_power(self, F_wheel, v):
        """Electrical battery power [W] for a required wheel force (>=0) at speed v."""
        F = np.maximum(F_wheel, 0.0)
        i_mot = F * self.r / self.p["gear_ratio"] / self.Kt / self.p["eta_drivetrain"]
        return (self.back_emf(v) + i_mot * self.R) * i_mot

    def top_speed(self):
        return self.duty * self.V * self.p["Kv"] / 60 * 2 * np.pi * self.r / self.p["gear_ratio"]
