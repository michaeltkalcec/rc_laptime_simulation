# RC Lap Time Simulation

Quasi-steady-state lap time simulation for 1/10 electric touring cars (currently Mugen MTC3,
21.5T stock), with suspension kinematics, a fittable tire model, a Baseline/Option UI and an
endurance-race strategy module.

![Simulation Results](docs/simulation_results.png)

## Quick start

```bash
pip install -r requirements.txt
streamlit run app.py          # UI: Baseline vs. Option with overlays
python -m pytest              # tests
python -m rcsim.strategy      # 6h strategy: battery size / throttle limit / pit loss
```

## Model overview

| Module | Content |
|---|---|
| `rcsim/kinematics.py` | 3D double wishbone per corner. RC layout (outer hinge pin + camber link + kingpin/knuckle with tie rod) or classic wishbones with ball joints, chosen by the hardpoints present. Camber, toe, track, roll centre, motion ratio vs. wheel travel. Setup shims (RC shim, camber link shims, bump steer) move hardpoints. Static camber/toe are set at the setup ride height like on the setup board. |
| `rcsim/tire.py` | Abstracted Magic Formula. Peak friction `mu0·(1 + p_load·dfz)·(1 − c·(lean − lean_opt)²)`. `p_load` < 0 degressive, 0 linear (default), > 0 progressive. Friction ellipse for combined slip. |
| `rcsim/vehicle.py` | 4-wheel QSS: longitudinal + lateral load transfer (elastic via roll stiffness, geometric via roll centres from the kinematics), chassis torsion as a spring between front and rear, camber/toe of every wheel from roll + heave, yaw-moment equilibrium → `ay_max`, limiting axle, grip reserve, handling diagram, g-g envelope. |
| `rcsim/powertrain.py` | Motor/ESC/drivetrain (same physics as the original `motor.py`; the 0.45 Ω fit is split into named parts). Throttle limit as PWM duty. Battery power for consumption. |
| `rcsim/lapsim.py` | Forward/backward pass on the g-g envelope, started at the slowest apex. Induced tire drag from the slip angles. Energy and charge per lap. |
| `rcsim/strategy.py` | Stint/race model with LiPo OCV curve, battery mass model, pit loss. |
| `rcsim/fit.py` | Fitting helpers for tire tests (drag test → `p_load`, camber optimum). |

Coordinates: x forward, y left, z up. Camber < 0 = top inwards, toe > 0 = toe-in.

## Configuration

* `config/baseline.yaml` – full setup (vehicle, suspension, tire, powertrain, battery, track).
  The UI can save the Option as a new YAML file.
* `config/mtc3_hardpoints_assumed.yaml` – **assumed** MTC3 hardpoints (no public data found).
  Replace with measured points; the file documents the coordinate system and point names.

## Calibration status

* `tire.mu0 = 2.5` is calibrated to ~16.4 s at 8.0 V (MCSS 6h 2026). It also absorbs the
  difference between the clicked centre line and the real racing line.
* `p_load = 0` (linear) until measured. Note: even with a linear tire the model reproduces the
  "inverted" RC behaviour (stiffer front roll → more front grip) via camber; with `p_load < 0`
  the classic full-size tendency appears. Drag tests + steady-state circle tests with ARB
  variations can separate both effects.
* The motor model is more voltage-sensitive than the real car (lap time drop over a pack:
  model ~0.6 s, race data 0.3–0.45 s).

## Tools & data

* `tools/create_track.py <image>` – click the track to create `track_points.txt`.
* `race_data/` – MCSS 6h 2026 timing export and the original lap analysis script.
