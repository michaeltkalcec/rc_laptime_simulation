"""Track centre line from clicked image points -> periodic spline, curvature, distance."""
import pathlib
import numpy as np
from scipy.interpolate import splprep, splev


class Track:
    def __init__(self, file, px_per_m=12.915443745632423, smoothing=6.0, n_points=1000, base_dir=None):
        path = pathlib.Path(file)
        if not path.is_absolute() and base_dir is not None:
            path = pathlib.Path(base_dir) / path
        pts = np.loadtxt(path, delimiter=",")
        x, y = pts[:, 0] / px_per_m, -pts[:, 1] / px_per_m
        x, y = np.append(x, x[0]), np.append(y, y[0])
        tck, _ = splprep([x, y], s=smoothing, per=True)
        u = np.linspace(0, 1, n_points, endpoint=False)
        self.x, self.y = splev(u, tck)
        dx, dy = splev(u, tck, der=1)
        ddx, ddy = splev(u, tck, der=2)
        self.kappa = (dx * ddy - dy * ddx) / (dx ** 2 + dy ** 2) ** 1.5
        xn, yn = np.roll(self.x, -1), np.roll(self.y, -1)
        self.ds = np.hypot(xn - self.x, yn - self.y)          # segment i -> i+1 (closed)
        self.s = np.concatenate([[0.0], np.cumsum(self.ds)[:-1]])
        self.length = float(self.ds.sum())
