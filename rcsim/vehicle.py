"""
Quasi-steady-state 4-wheel vehicle model.

For a given (ax, ay) the model computes
  - longitudinal load transfer and pitch heave (no anti-geometry yet)
  - roll centre heights from the kinematics at the current heave
  - roll angles front/rear with a torsionally compliant chassis (two-mass-free roll model:
    front and rear chassis halves connected by the chassis torsion spring)
  - lateral load transfer per axle = elastic part (via roll stiffness) + geometric part (via RC)
  - wheel travel, camber relative to ground and toe of every wheel from the kinematic tables
and from that the tire forces available per axle.

Limit cornering: yaw-moment equilibrium (no tire Mz), i.e. front axle must deliver m*ay*lr/L and
rear axle m*ay*lf/L. ay_max is reached when the first axle saturates -> limiting axle = balance.
Traction/braking: 4 wheels, friction ellipse per wheel (ideal drive/brake split assumed).
"""
import numpy as np
from scipy.optimize import brentq
from .kinematics import CornerModel, SHIM_MAP
from .tire import Tire

G = 9.81
ALPHA_DEG = np.linspace(0.0, 25.0, 251)
ALPHA = np.radians(ALPHA_DEG)


class Vehicle:
    def __init__(self, setup, hardpoints, corner_cache=None):
        v, s, t = setup["vehicle"], setup["suspension"], setup["tire"]
        self.m = float(v["mass_kg"])
        self.L = v["wheelbase_mm"] / 1000.0
        self.wf = float(v["weight_front"])
        self.lr = self.L * self.wf          # CG -> rear axle
        self.lf = self.L - self.lr          # CG -> front axle
        self.h = v["cg_height_mm"] / 1000.0
        self.Kc = v["chassis_torsion_Nmm_per_deg"] * 180 / np.pi / 1000.0  # N m / rad
        self.tire_radius_mm = float(t["radius_mm"])
        self.ax = {}
        for name in ("front", "rear"):
            sp = s[name]
            shims = {k: float(sp.get(k, 0.0)) for k in SHIM_MAP}
            key = (name, self.tire_radius_mm, sp["ride_height_mm"], sp["camber_deg"], sp["toe_deg"],
                   tuple(sorted(shims.items())), repr(hardpoints[name]))
            if corner_cache is not None and key in corner_cache:
                cm = corner_cache[key]
            else:
                cm = CornerModel(hardpoints[name], self.tire_radius_mm, hardpoints["design_ride_height_mm"],
                                 sp["ride_height_mm"], sp["camber_deg"], sp["toe_deg"], shims)
                if corner_cache is not None:
                    corner_cache[key] = cm
            st = cm.static
            track = 2 * st["cp_y"] / 1000.0
            mr = st.get("motion_ratio", 1.0)
            k_w = sp["spring_N_per_mm"] * mr ** 2 * 1000.0
            k_arb = sp["arb_N_per_mm"] * 1000.0
            tp = {k: val for k, val in t.items() if k not in ("radius_mm", "front_mu_scale", "rear_mu_scale")}
            self.ax[name] = dict(cm=cm, t=track, mr=mr, k_w=k_w, k_arb=k_arb,
                                 K=(k_w + k_arb) * track ** 2 / 2,
                                 tire=Tire(tp, scale=float(t.get(f"{name}_mu_scale", 1.0))))
        self.Fz_static = {"front": self.m * G * self.wf / 2, "rear": self.m * G * (1 - self.wf) / 2}

    # ---------------------------------------------------------------- state
    def state(self, ax, ay):
        m, L, h = self.m, self.L, self.h
        F, R = self.ax["front"], self.ax["rear"]
        dFx = m * ax * h / L                                    # >0: rear gains
        s_f = -dFx / 2 / F["k_w"] * 1000.0                      # heave travel [mm]
        s_r = dFx / 2 / R["k_w"] * 1000.0
        hf = F["cm"].at("rc_height", s_f) / 1000.0
        hr = R["cm"].at("rc_height", s_r) / 1000.0
        h_ra = hf + (hr - hf) * self.lf / L
        Mroll = m * ay * (h - h_ra)
        MF, MR = Mroll * self.lr / L, Mroll * self.lf / L
        A = np.array([[F["K"] + self.Kc, -self.Kc], [-self.Kc, R["K"] + self.Kc]])
        phi_f, phi_r = np.linalg.solve(A, [MF, MR])
        Fyf_req, Fyr_req = m * ay * self.lr / L, m * ay * self.lf / L
        dFyf = (F["K"] * phi_f + Fyf_req * hf) / F["t"]
        dFyr = (R["K"] * phi_r + Fyr_req * hr) / R["t"]
        out = dict(ax=ax, ay=ay, phi_f=np.degrees(phi_f), phi_r=np.degrees(phi_r), rc_f=hf, rc_r=hr,
                   dFz_lat_f=dFyf, dFz_lat_r=dFyr, dFz_long=dFx, Fy_req={"front": Fyf_req, "rear": Fyr_req})
        wheels = {}
        for name, A_, s_h, phi, dFy, sgn in (("front", F, s_f, phi_f, dFyf, -1), ("rear", R, s_r, phi_r, dFyr, 1)):
            base = self.Fz_static[name] + sgn * dFx / 2
            ds = A_["t"] / 2 * phi * 1000.0
            for side, sd in (("o", 1), ("i", -1)):
                trav = s_h + sd * ds
                cam = A_["cm"].at("camber", trav) + sd * np.degrees(phi)
                wheels[name + "_" + side] = dict(
                    Fz=max(base + sd * dFy, 0.0), travel=trav, camber=cam,
                    lean=-cam if sd == 1 else cam, toe=A_["cm"].at("toe", trav))
        out["wheels"] = wheels
        return out

    def axle_curve(self, st, name):
        """Axle lateral force vs. common axle slip angle (ALPHA)."""
        tire = self.ax[name]["tire"]
        wo, wi = st["wheels"][name + "_o"], st["wheels"][name + "_i"]
        fo = tire.fy(ALPHA + np.radians(wo["toe"]), wo["Fz"], wo["lean"])
        fi = tire.fy(ALPHA - np.radians(wi["toe"]), wi["Fz"], wi["lean"])
        return fo, fi

    def axle_capacity(self, st, name):
        fo, fi = self.axle_curve(st, name)
        tot = fo + fi
        k = int(np.argmax(tot))
        return tot[k], k

    # ---------------------------------------------------------------- limits
    def ay_max(self):
        def g(ay):
            st = self.state(0.0, ay)
            return min(self.axle_capacity(st, "front")[0] - st["Fy_req"]["front"],
                       self.axle_capacity(st, "rear")[0] - st["Fy_req"]["rear"])
        ay = brentq(g, 0.5, 80.0, xtol=1e-4)
        st = self.state(0.0, ay)
        rf = self.axle_capacity(st, "front")[0] / st["Fy_req"]["front"]
        rr = self.axle_capacity(st, "rear")[0] / st["Fy_req"]["rear"]
        return ay, ("vorne" if rf < rr else "hinten"), st

    def _ax_limit(self, ay, sign):
        ax = 0.0
        for _ in range(12):
            st = self.state(ax, ay)
            tot = 0.0
            for name in ("front", "rear"):
                cap = self.axle_capacity(st, name)[0]
                u = min(st["Fy_req"][name] / max(cap, 1e-9), 1.0)
                for sd in ("o", "i"):
                    w = st["wheels"][name + "_" + sd]
                    tot += self.ax[name]["tire"].mu_x(w["Fz"], w["lean"]) * w["Fz"] * np.sqrt(1 - u * u)
            new = sign * tot / self.m
            if abs(new - ax) < 1e-4:
                break
            ax = 0.5 * ax + 0.5 * new
        return abs(ax)

    def handling(self, st):
        """Required axle slip angles [deg] and induced drag [N] for the state's ay."""
        res = {}
        drag = 0.0
        for name in ("front", "rear"):
            fo, fi = self.axle_curve(st, name)
            tot = fo + fi
            k = int(np.argmax(tot))
            req = st["Fy_req"][name]
            a = np.interp(req, tot[:k + 1], ALPHA[:k + 1]) if req < tot[k] else ALPHA[k]
            res[name] = np.degrees(a)
            wo, wi = st["wheels"][name + "_o"], st["wheels"][name + "_i"]
            ao, ai = a + np.radians(wo["toe"]), a - np.radians(wi["toe"])
            tire = self.ax[name]["tire"]
            drag += tire.fy(ao, wo["Fz"], wo["lean"]) * np.sin(ao) + tire.fy(ai, wi["Fz"], wi["lean"]) * np.sin(ai)
        return res["front"], res["rear"], drag

    def gg(self, n=41):
        ay_max, limiting, st_lim = self.ay_max()
        ays = np.linspace(0.0, ay_max, n)
        acc = np.array([self._ax_limit(a, 1) for a in ays])
        brk = np.array([self._ax_limit(a, -1) for a in ays])
        acc[-1] = brk[-1] = 0.0
        rows = []
        for a in ays:
            st = self.state(0.0, a)
            af, ar, drag = self.handling(st)
            w = st["wheels"]
            rows.append(dict(alpha_f=af, alpha_r=ar, drag=drag, phi_f=st["phi_f"], phi_r=st["phi_r"],
                             **{f"Fz_{k}": w[k]["Fz"] for k in w}, **{f"camber_{k}": w[k]["camber"] for k in w}))
        tab = {k: np.array([r[k] for r in rows]) for k in rows[0]}
        # lateral load transfer distribution & roll gradient at 1 g (linear range)
        st1 = self.state(0.0, G)
        lt_f = st1["dFz_lat_f"] * self.ax["front"]["t"]
        lt_r = st1["dFz_lat_r"] * self.ax["rear"]["t"]
        rf = self.axle_capacity(st_lim, "front")[0] / st_lim["Fy_req"]["front"]
        rr = self.axle_capacity(st_lim, "rear")[0] / st_lim["Fy_req"]["rear"]
        return dict(ay=ays, ax_acc=acc, ax_brk=brk, ay_max=ay_max, limiting=limiting,
                    reserve_front=rf - 1, reserve_rear=rr - 1, lltd_front=lt_f / (lt_f + lt_r),
                    roll_grad_f=st1["phi_f"], roll_grad_r=st1["phi_r"], **tab)

    def summary(self):
        F, R = self.ax["front"], self.ax["rear"]
        return dict(rc_front_mm=F["cm"].static["rc_height"], rc_rear_mm=R["cm"].static["rc_height"],
                    track_front_mm=F["t"] * 1000, track_rear_mm=R["t"] * 1000,
                    mr_front=F["mr"], mr_rear=R["mr"],
                    wheelrate_front=F["k_w"] / 1000, wheelrate_rear=R["k_w"] / 1000,
                    K_roll_front=F["K"] * np.pi / 180 * 1000, K_roll_rear=R["K"] * np.pi / 180 * 1000)
