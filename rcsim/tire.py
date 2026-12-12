"""
Abstracted Magic-Formula tire for RC slicks.

Peak friction (the parameter set meant to be fitted later):
    mu_y(Fz, lean) = mu0 * scale * (1 + p_load * dfz) * (1 - camber_sens * (lean - camber_opt)^2)
    dfz = (Fz - Fz0) / Fz0
  p_load < 0  degressive (classic full-size behaviour: load transfer costs axle grip)
  p_load = 0  linear     (Persson low-pressure regime, default until measured)
  p_load > 0  progressive

  lean = inclination of the wheel top TOWARDS THE TURN CENTRE [deg] (positive = favourable).

Lateral curve (pure slip):
    Fy = D sin(C atan(B a - E (B a - atan(B a)))),  D = mu_y Fz,  B = Ky / (C D)
    Ky = c_alpha * Fz * (1 + p_ky * dfz)     (cornering stiffness, N/rad)
Longitudinal peak: mu_x = mu_x_ratio * mu_y. Combined slip: friction ellipse.
"""
import numpy as np

DEFAULTS = dict(mu0=1.6, Fz0_N=3.5, p_load=0.0, camber_opt_deg=1.0, camber_sens_per_deg2=0.01,
                mu_x_ratio=0.95, c_alpha_per_rad=25.0, p_ky=0.0, C_shape=1.5, E_curv=0.3)


class Tire:
    def __init__(self, params=None, scale=1.0):
        p = dict(DEFAULTS)
        p.update(params or {})
        self.p = p
        self.scale = scale

    def mu_y(self, Fz, lean_deg=0.0):
        p = self.p
        dfz = (np.asarray(Fz, float) - p["Fz0_N"]) / p["Fz0_N"]
        cam = 1 - p["camber_sens_per_deg2"] * (np.asarray(lean_deg, float) - p["camber_opt_deg"]) ** 2
        return np.maximum(p["mu0"] * self.scale * (1 + p["p_load"] * dfz) * np.maximum(cam, 0.2), 0.05)

    def mu_x(self, Fz, lean_deg=0.0):
        return self.p["mu_x_ratio"] * self.mu_y(Fz, lean_deg)

    def fy(self, alpha_rad, Fz, lean_deg=0.0):
        p = self.p
        Fz = np.maximum(np.asarray(Fz, float), 0.0)
        D = self.mu_y(Fz, lean_deg) * Fz
        dfz = (Fz - p["Fz0_N"]) / p["Fz0_N"]
        Ky = p["c_alpha_per_rad"] * Fz * np.maximum(1 + p["p_ky"] * dfz, 0.1)
        C, E = p["C_shape"], p["E_curv"]
        B = np.where(D > 1e-9, Ky / (C * np.maximum(D, 1e-9)), 0.0)
        Ba = B * alpha_rad
        return D * np.sin(C * np.arctan(Ba - E * (Ba - np.arctan(Ba))))

    def alpha_peak_deg(self, Fz, lean_deg=0.0):
        a = np.radians(np.linspace(0, 30, 601))
        return float(np.degrees(a[np.argmax(self.fy(a, Fz, lean_deg))]))
