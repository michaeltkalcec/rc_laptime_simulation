import pathlib
import sys
import matplotlib.pyplot as plt

# Aufruf: python tools/create_track.py <streckenbild.png>
ROOT = pathlib.Path(__file__).resolve().parent.parent

img = plt.imread(sys.argv[1] if len(sys.argv) > 1 else "mcss.png")
plt.imshow(img)

points = plt.ginput(n=-1, timeout=0)  # klick dich entlang der Strecke
plt.close()

with open(ROOT / "track_points.txt", "w") as f:
    for point in points:
        f.write(f"{point[0]},{point[1]}\n")

# (np.float64(97.39166097060843), np.float64(497.7474367737525)), (np.float64(166.7012987012988), np.float64(312.9217361585782))]
#184.82/14.31