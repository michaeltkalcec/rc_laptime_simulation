"""
3D suspension kinematics for one (left) corner.

Supported layouts (chosen by which hardpoints exist):
  lower:  'LOF'+'LOR'  outer hinge pin (RC style C-hub / hub carrier)   -> 4 constraints
          'LO'         ball joint (classic wishbone)                    -> 2 constraints
  upper:  'UI'         single camber link                              -> 1 constraint
          'UFI'+'URI'  upper wishbone                                   -> 2 constraints
  toe:    'KPL'+'KPU'  kingpin in the upright, knuckle with 'TO' steered by tie rod (2nd stage)
          'TO' without kingpin: tie rod / toe link acts directly on the upright -> 1 constraint
  The upright must end up with 5 link constraints + 1 wheel-travel constraint = 6.

Coordinates in mm: x forward (relative to axle), y left (0 = car centre), z up (0 = ground at
design ride height). Wheel travel s > 0 = bump (wheel moves up relative to chassis).

Sign conventions:
  camber  < 0  top of the wheel towards the car centre
  toe     > 0  toe-in
"""
import numpy as np
from scipy.optimize import fsolve, brentq


def _skew(k):
    return np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])


def rotmat(rv):
    th = np.linalg.norm(rv)
    if th < 1e-14:
        return np.eye(3) + _skew(rv)
    K = _skew(rv / th)
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def rot_about(points, p0, axis, ang):
    k = axis / np.linalg.norm(axis)
    return (rotmat(k * ang) @ (np.atleast_2d(points) - p0).T).T + p0


def axis_from_camber_toe(camber_deg, toe_deg):
    g, d = np.radians(camber_deg), np.radians(toe_deg)
    return np.array([np.sin(d) * np.cos(g), np.cos(d) * np.cos(g), -np.sin(g)])


def camber_toe_from_axis(a):
    a = a / np.linalg.norm(a)
    return -np.degrees(np.arcsin(a[2])), np.degrees(np.arctan2(a[0], a[1]))


SHIM_MAP = {  # setup shim [mm] -> hardpoints moved in z
    "shim_lower_inner_mm": ["LFI", "LRI"],
    "shim_upper_inner_mm": ["UI", "UFI", "URI"],
    "shim_upper_outer_mm": ["UO"],
    "shim_tierod_mm": ["TRI"],
}
CHASSIS = {"LFI", "LRI", "UI", "UFI", "URI", "TRI", "SHU"}
ARM = {"SHL"}


class Corner:
    def __init__(self, hardpoints, tire_radius_mm, camber_deg=0.0, toe_deg=0.0,
                 shims=None, rack_mm=0.0):
        hp = {k: np.array(v, float) for k, v in hardpoints.items()}
        for key, names in (shims or {}).items():
            for n in SHIM_MAP.get(key, []):
                if n in hp:
                    hp[n] = hp[n] + np.array([0, 0, float(shims[key])])
        self.hp = hp
        self.r = float(tire_radius_mm)
        self.kingpin = "KPL" in hp and "KPU" in hp
        self.pin = "LOF" in hp
        self.wishbone_upper = "UFI" in hp

        links = []
        if self.pin:
            links += [("LOF", "LFI"), ("LOF", "LRI"), ("LOR", "LFI"), ("LOR", "LRI")]
        else:
            links += [("LO", "LFI"), ("LO", "LRI")]
        links += [("UO", "UFI"), ("UO", "URI")] if self.wishbone_upper else [("UO", "UI")]
        if "TO" in hp and not self.kingpin:
            links += [("TO", "TRI")]
        if len(links) != 5:
            raise ValueError(f"Kinematik unterbestimmt/überbestimmt: {len(links)} Lenker statt 5")
        self.links = [(u, c, np.linalg.norm(hp[u] - hp[c])) for u, c in links]
        if self.kingpin:
            self.tie_len = np.linalg.norm(hp["TO"] - hp["TRI"])
        self.o = hp["WC"].copy()
        self.rack0 = rack_mm
        self._x0 = np.zeros(6)
        self._set_axis(camber_deg, toe_deg)

    # ------------------------------------------------------------------ solve
    def _set_axis(self, camber_deg, toe_deg):
        self.hp["WA"] = self.hp["WC"] + 10.0 * axis_from_camber_toe(camber_deg, toe_deg)

    def _body(self, travel):
        hp = self.hp
        last = getattr(self, "_last_travel", 0.0) if np.any(self._x0) else 0.0
        if abs(travel - last) > 1.0:  # continuation in small steps for robust convergence
            for tr in np.linspace(last, travel, int(abs(travel - last) / 0.5) + 2)[1:-1]:
                self._body(tr)
        self._last_travel = travel

        def res(x):
            R, t = rotmat(x[:3]), x[3:]
            P = lambda n: R @ (hp[n] - self.o) + self.o + t
            r = [np.linalg.norm(P(u) - hp[c]) - L for u, c, L in self.links]
            r.append(P("WC")[2] - hp["WC"][2] - travel)
            return r

        x, info, ier, _ = fsolve(res, self._x0, full_output=True, xtol=1e-12)
        if ier != 1 and np.max(np.abs(res(x))) > 1e-6:
            raise RuntimeError(f"Kinematik nicht lösbar bei Federweg {travel:.2f} mm")
        self._x0 = x
        R, t = rotmat(x[:3]), x[3:]
        return lambda n: R @ (hp[n] - self.o) + self.o + t

    def pose(self, travel, rack_mm=None):
        """Solved positions of all moving points at wheel travel [mm]."""
        P = self._body(travel)
        names = [n for n in self.hp if n not in CHASSIS | ARM]
        pts = {n: P(n) for n in names}
        if self.kingpin:
            kpl, kpu = pts["KPL"], pts["KPU"]
            tri = self.hp["TRI"] + np.array([0, (self.rack0 if rack_mm is None else rack_mm), 0])
            kn = np.array([pts["TO"], pts["WC"], pts["WA"]])

            def f(th):
                return np.linalg.norm(rot_about(kn[0], kpl, kpu - kpl, th)[0] - tri) - self.tie_len
            try:
                th = brentq(f, -0.8, 0.8, xtol=1e-12)
            except ValueError:
                th = fsolve(lambda v: f(v[0]), [0.0])[0]
            kn = rot_about(kn, kpl, kpu - kpl, th)
            pts["TO"], pts["WC"], pts["WA"] = kn
            pts["steer_rad"] = th
        # lower arm rotation -> chassis-side moving points (shock lower)
        ref = "LOF" if self.pin else "LO"
        k = self.hp["LRI"] - self.hp["LFI"]
        k = k / np.linalg.norm(k)
        v0 = self.hp[ref] - self.hp["LFI"]; v0 -= v0 @ k * k
        v1 = pts[ref] - self.hp["LFI"]; v1 -= v1 @ k * k
        beta = np.arctan2(k @ np.cross(v0, v1), v0 @ v1)
        if "SHL" in self.hp:
            pts["SHL"] = rot_about(self.hp["SHL"], self.hp["LFI"], k, beta)[0]
        return pts

    # ------------------------------------------------------------- evaluation
    def _contact(self, wc, wa):
        a = (wa - wc) / np.linalg.norm(wa - wc)
        g = np.array([0, 0, -1.0])
        d = g - (g @ a) * a
        return wc + self.r * d / np.linalg.norm(d)

    def _fv_line(self, pts_plane, x):
        """Plane through 3 points (or line through 2) -> line in the front view (y,z) at x."""
        if len(pts_plane) == 2:
            p, q = pts_plane
            return p[1:], q[1:] - p[1:]
        p0, p1, p2 = pts_plane
        n = np.cross(p1 - p0, p2 - p0)
        # points with p_x = x satisfying n.(p-p0)=0  ->  n_y y + n_z z = c
        c = n @ p0 - n[0] * x
        d = np.array([-n[2], n[1]])
        if abs(n[2]) > abs(n[1]):
            pt = np.array([0.0, c / n[2]])
        else:
            pt = np.array([c / n[1], 0.0])
        return pt, d

    def evaluate(self, travel, rack_mm=None):
        pts = self.pose(travel, rack_mm)
        hp = self.hp
        wc, wa = pts["WC"], pts["WA"]
        camber, toe = camber_toe_from_axis(wa - wc)
        cp = self._contact(wc, wa)
        x = wc[0]
        lo = [hp["LFI"], hp["LRI"], pts["LOF" if self.pin else "LO"]]
        up = [hp["UFI"], hp["URI"], pts["UO"]] if self.wishbone_upper else [hp["UI"], pts["UO"]]
        p1, d1 = self._fv_line(lo, x)
        p2, d2 = self._fv_line(up, x)
        A = np.array([d1, -d2]).T
        if abs(np.linalg.det(A)) < 1e-12:
            ic = p1 + 1e6 * d1
        else:
            ab = np.linalg.solve(A, p2 - p1)
            ic = p1 + ab[0] * d1
        cpy, cpz = cp[1], cp[2]
        if abs(ic[0] - cpy) < 1e-9:
            rc = np.nan
        else:
            rc = cpz + (ic[1] - cpz) * (0 - cpy) / (ic[0] - cpy) - cpz
        out = dict(travel=travel, camber=camber, toe=toe, cp_y=cpy, cp_z=cpz, cp_x=cp[0],
                   ic_y=ic[0], ic_z=ic[1] - cpz, rc_height=rc,
                   steer=np.degrees(pts.get("steer_rad", 0.0)))
        if "SHL" in pts:
            out["shock_len"] = np.linalg.norm(pts["SHL"] - hp["SHU"])
        return out

    def sweep(self, travels):
        self._x0 = np.zeros(6)
        i0 = int(np.argmin(np.abs(travels)))
        res = [None] * len(travels)
        for idx in list(range(i0, len(travels))) + list(range(i0 - 1, -1, -1)):
            if idx == i0 - 1:
                self._x0 = np.zeros(6)
            res[idx] = self.evaluate(travels[idx])
        out = {k: np.array([r[k] for r in res]) for k in res[0]}
        if "shock_len" in out:
            out["motion_ratio"] = -np.gradient(out["shock_len"], travels)
        return out


class CornerModel:
    """Corner with camber/toe adjusted at the setup ride height + lookup tables vs. travel."""
    TRAVELS = np.arange(-6.0, 6.01, 0.5)

    def __init__(self, hardpoints, tire_radius_mm, design_rh_mm, ride_height_mm,
                 camber_deg, toe_deg, shims=None):
        self.s0 = design_rh_mm - ride_height_mm  # static travel at setup ride height
        c = Corner(hardpoints, tire_radius_mm, camber_deg, toe_deg, shims)
        for _ in range(3):  # set static camber/toe AT ride height like on the setup board
            e = c.evaluate(self.s0)
            a_now = camber_toe_from_axis(c.hp["WA"] - c.hp["WC"])
            c._set_axis(a_now[0] + camber_deg - e["camber"], a_now[1] + toe_deg - e["toe"])
        self.corner = c
        self.curves = c.sweep(self.TRAVELS + self.s0)
        self.curves["rel_travel"] = self.TRAVELS

    def at(self, key, rel_travel):
        """Interpolated value at travel relative to setup ride height (mm)."""
        return np.interp(rel_travel, self.TRAVELS, self.curves[key])

    @property
    def static(self):
        return {k: float(self.at(k, 0.0)) for k in self.curves if k not in ("travel", "rel_travel")}
