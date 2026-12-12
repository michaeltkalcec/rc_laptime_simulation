"""
Quasi-steady-state lap simulation on the vehicle's g-g envelope.

Forward pass:  acceleration = min(traction limit at current ay, motor force - resistances)
Backward pass: deceleration = min(traction limit at current ay, motor brake + resistances)
The closed lap is started at the slowest apex, so one forward + one backward pass suffice.
"""
import numpy as np

MODES = ["Kurve", "Grip (Beschl.)", "Motor", "Bremsen"]


def simulate(vehicle, powertrain, track, gg):
    m = vehicle.m
    N = len(track.kappa)
    k = np.maximum(np.abs(track.kappa), 1e-6)
    v_lim = np.minimum(np.sqrt(gg["ay_max"] / k), powertrain.top_speed() * 0.999)
    i0 = int(np.argmin(v_lim))
    kr, dsr, vl = np.roll(k, -i0), np.roll(track.ds, -i0), np.roll(v_lim, -i0)
    vl = np.append(vl, vl[0])
    kr_ext = np.append(kr, kr[0])

    ay_g, acc_g, brk_g, drag_g = gg["ay"], gg["ax_acc"], gg["ax_brk"], gg["drag"]

    def ay_of(v, kk):
        return np.minimum(v * v * kk, gg["ay_max"])

    v = vl.copy()
    mode = np.zeros(N + 1, int)
    for i in range(N):
        ay = ay_of(v[i], kr_ext[i])
        a_grip = np.interp(ay, ay_g, acc_g)
        a_mot = (powertrain.drive_force(v[i]) - powertrain.resistance(v[i], m) - np.interp(ay, ay_g, drag_g)) / m
        a = min(a_grip, a_mot)
        vn = np.sqrt(max(v[i] ** 2 + 2 * a * dsr[i], 0.01))
        if vn < vl[i + 1]:
            v[i + 1] = vn
            mode[i + 1] = 1 if a_grip < a_mot else 2
        else:
            v[i + 1] = vl[i + 1]
    for i in range(N - 1, -1, -1):
        ay = ay_of(v[i + 1], kr_ext[i + 1])
        a_grip = np.interp(ay, ay_g, brk_g)
        a_mot = (powertrain.brake_force(v[i + 1]) + powertrain.resistance(v[i + 1], m)
                 + np.interp(ay, ay_g, drag_g)) / m
        vb = np.sqrt(v[i + 1] ** 2 + 2 * min(a_grip, a_mot) * dsr[i])
        if vb < v[i]:
            v[i] = vb
            mode[i] = 3
    v[N] = v[0]

    va = 0.5 * (v[:-1] + v[1:])
    dt = dsr / va
    ay_seg = ay_of(va, kr)
    ax_seg = (v[1:] ** 2 - v[:-1] ** 2) / (2 * dsr)
    F_req = m * ax_seg + powertrain.resistance(va, m) + np.interp(ay_seg, ay_g, drag_g)
    P = powertrain.battery_power(F_req, va)
    energy = float(np.sum(P * dt)) / 3600.0
    charge = float(np.sum(P / powertrain.V * dt)) / 3.6

    back = lambda x: np.roll(x[:N], i0)
    vv = back(v)
    t_cum = np.concatenate([[0.0], np.cumsum(back(dt))[:-1]])
    return dict(s=track.s, x=track.x, y=track.y, v=vv, ax=back(ax_seg), ay=back(ay_seg) * np.sign(track.kappa),
                t=t_cum, mode=back(mode), lap_time=float(dt.sum()), energy_Wh=energy, charge_mAh=charge,
                v_max=float(vv.max()), v_min=float(vv.min()))
