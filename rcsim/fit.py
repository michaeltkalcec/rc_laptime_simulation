"""
Tire parameter fitting from simple tests (to be extended with next season's data).

1) Drag test (Schlepptest): one wheel/tire loaded with weights is pulled sideways on the real
   surface with a spring scale / load cell. CSV columns:
       Fz_N, F_N[, lean_deg]
   -> mu(Fz) = F/Fz  ->  linear fit  mu = mu_ref * (1 + p_load * (Fz - Fz0)/Fz0)
   With several lean (camber) angles also the camber optimum and sensitivity are fitted.

    python -m rcsim.fit messungen.csv [Fz0_N]

Note: a static drag test measures (close to) sliding friction, i.e. the peak-to-sliding ratio is
not captured. The absolute level mu0 is therefore still calibrated on lap time / circle tests;
the fitted p_load and camber terms are what transfers to the model.
"""
import sys
import numpy as np


def fit_drag_test(Fz, F, lean=None, Fz0=3.5):
    Fz, F = np.asarray(Fz, float), np.asarray(F, float)
    mu = F / Fz
    dfz = (Fz - Fz0) / Fz0
    if lean is None or np.ptp(lean) < 1e-9:
        A = np.vstack([np.ones_like(dfz), dfz]).T
        (a, b), *_ = np.linalg.lstsq(A, mu, rcond=None)
        res = dict(mu_ref=a, p_load=b / a)
    else:
        lean = np.asarray(lean, float)
        # mu = c0 + c1*dfz + c2*lean + c3*lean^2  (small-term linearisation of the model)
        A = np.vstack([np.ones_like(dfz), dfz, lean, lean ** 2]).T
        c, *_ = np.linalg.lstsq(A, mu, rcond=None)
        opt = -c[2] / (2 * c[3]) if c[3] < 0 else np.nan
        mu_opt = c[0] + c[2] * opt + c[3] * opt ** 2 if np.isfinite(opt) else c[0]
        res = dict(mu_ref=mu_opt, p_load=c[1] / mu_opt, camber_opt_deg=opt,
                   camber_sens_per_deg2=-c[3] / mu_opt)
    pred = res["mu_ref"] * (1 + res["p_load"] * dfz)
    res["rms_mu"] = float(np.sqrt(np.mean((pred - mu) ** 2))) if lean is None else np.nan
    return res


if __name__ == "__main__":
    data = np.genfromtxt(sys.argv[1], delimiter=",", names=True)
    Fz0 = float(sys.argv[2]) if len(sys.argv) > 2 else 3.5
    lean = data["lean_deg"] if "lean_deg" in data.dtype.names else None
    for k, v in fit_drag_test(data["Fz_N"], data["F_N"], lean, Fz0).items():
        print(f"{k:>22}: {v:.4f}")
