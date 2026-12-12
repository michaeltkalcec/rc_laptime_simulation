"""Top level: setup dict -> vehicle, powertrain, track -> lap result."""
import copy
import functools
import json
import pathlib
import yaml

from .vehicle import Vehicle
from .powertrain import Powertrain
from .track import Track
from .lapsim import simulate
from . import battery

ROOT = pathlib.Path(__file__).resolve().parent.parent
CONFIG_DIR = ROOT / "config"
_CORNERS = {}


def load_yaml(path):
    path = pathlib.Path(path)
    if not path.is_absolute():
        path = CONFIG_DIR / path
    with open(path) as f:
        return yaml.safe_load(f)


def load_setup(path):
    return load_yaml(path)


@functools.lru_cache(maxsize=8)
def _track(file, px_per_m, smoothing, n_points):
    return Track(file, px_per_m, smoothing, n_points, base_dir=ROOT)


def get_track(setup):
    t = setup["track"]
    return _track(t["file"], float(t["px_per_m"]), float(t["smoothing"]), int(t["n_points"]))


def build(setup):
    hp = load_yaml(setup["suspension"]["hardpoints_file"])
    veh = Vehicle(setup, hp, corner_cache=_CORNERS)
    b = setup["battery"]
    r_bat = battery.r_int(b["capacity_mAh"], b.get("R_int_ohm_at_6300", 0.006))
    pt = Powertrain(setup["powertrain"], setup["tire"]["radius_mm"], b["voltage_V"], b.get("duty", 1.0), r_bat)
    return veh, pt, get_track(setup)


def run(setup):
    veh, pt, track = build(setup)
    gg = veh.gg()
    lap = simulate(veh, pt, track, gg)
    return dict(lap=lap, gg=gg, summary=veh.summary(), vehicle=veh, powertrain=pt, track=track)


def with_overrides(setup, **paths):
    """with_overrides(setup, **{'vehicle.mass_kg': 1.4})"""
    s = copy.deepcopy(setup)
    for path, val in paths.items():
        d = s
        keys = path.split(".")
        for k in keys[:-1]:
            d = d[k]
        d[keys[-1]] = val
    return s


def setup_key(setup):
    return json.dumps(setup, sort_keys=True)
