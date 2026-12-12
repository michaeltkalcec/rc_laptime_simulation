"""
Endurance strategy (6h race): battery capacity vs. weight vs. throttle limit.

Uses the full lap simulation. Per stint the battery voltage follows the LiPo OCV curve, lap time
and charge per lap are interpolated from lap simulations on a voltage grid.
Consumption is calibrated so that USABLE_FRAC of 6300 mAh lasts CAL_STINT_MIN at 100 % throttle.

    python -m rcsim.strategy [setup.yaml]
"""
import sys
import numpy as np

from . import sim, battery
from .lapsim import simulate

RACE_TIME_S = 6 * 3600
M_MIN = 1.350                # kg minimum weight
M_OVER_6300 = 0.100          # kg above minimum with the 6300 mAh pack
USABLE_FRAC = 0.90
PIT_LOSS_S = 38.0            # median loss per stop, MCSS 6h 2026, car #3
CAL_STINT_MIN = 27.0
V_GRID = np.linspace(6.6, 8.4, 7)


def car_mass(cap_mAh):
    m = M_MIN + M_OVER_6300 + battery.mass_kg(cap_mAh) - battery.mass_kg(6300)
    return max(m, M_MIN)


class Model:
    def __init__(self, setup):
        self.setup = setup
        self._gg = {}

    def table(self, cap_mAh, duty):
        mass = car_mass(cap_mAh)
        s = sim.with_overrides(self.setup, **{"vehicle.mass_kg": mass, "battery.capacity_mAh": cap_mAh,
                                              "battery.duty": duty})
        if mass not in self._gg:
            veh, _, _ = sim.build(s)
            self._gg[mass] = (veh, veh.gg())
        veh, gg = self._gg[mass]
        rows = []
        for V in V_GRID:
            _, pt, track = sim.build(sim.with_overrides(s, **{"battery.voltage_V": float(V)}))
            lap = simulate(veh, pt, track, gg)
            rows.append((lap["lap_time"], lap["charge_mAh"] / 1000.0))
        return np.array(rows)

    def stint(self, cap_mAh, duty, cal, table=None):
        table = self.table(cap_mAh, duty) if table is None else table
        cap = cap_mAh / 1000.0
        used, t, laps = 0.0, 0.0, 0
        budget = USABLE_FRAC * cap
        while True:
            V = battery.ocv(1 - used / cap)
            lt = np.interp(V, V_GRID, table[:, 0])
            q = np.interp(V, V_GRID, table[:, 1]) * cal
            if used + q > budget:
                frac = (budget - used) / q
                return laps + frac, t + frac * lt, t / max(laps, 1)
            used, t, laps = used + q, t + lt, laps + 1

    def race(self, cap_mAh, duty, cal, pit_loss=PIT_LOSS_S, table=None):
        n_laps, st_t, mean_lap = self.stint(cap_mAh, duty, cal, table)
        cycle = st_t + pit_loss
        n_full = int(RACE_TIME_S // cycle)
        rest = RACE_TIME_S - n_full * cycle
        total = n_full * n_laps + min(rest / st_t, 1.0) * n_laps
        return dict(laps=total, stint_laps=n_laps, stint_min=st_t / 60, lap_s=mean_lap,
                    pits=int(np.ceil(RACE_TIME_S / cycle)) - 1)

    def calibrate(self):
        table = self.table(6300, 1.0)
        lo, hi = 0.2, 10.0
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            if self.stint(6300, 1.0, mid, table)[1] / 60 > CAL_STINT_MIN:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi)


def main(path="baseline.yaml"):
    model = Model(sim.load_setup(path))
    cal = model.calibrate()
    print(f"Verbrauchs-Kalibrierfaktor: {cal:.2f}")
    print(f"{'Akku':>6} {'Limit':>6} {'Gewicht':>8} {'Stint':>7} {'Runde':>7} " +
          " ".join(f"{'Rd@' + str(int(p)) + 's':>9}" for p in (20, 38, 60)))
    for cap in (4200, 5000, 6300):
        for duty in (1.0, 0.9, 0.8):
            tab = model.table(cap, duty)
            r = [model.race(cap, duty, cal, p, tab) for p in (20, 38, 60)]
            print(f"{cap:>6} {duty * 100:>5.0f}% {car_mass(cap) * 1000:>7.0f}g {r[0]['stint_min']:>6.1f}m "
                  f"{r[0]['lap_s']:>6.2f}s " + " ".join(f"{x['laps']:>9.1f}" for x in r))


if __name__ == "__main__":
    main(*sys.argv[1:])
