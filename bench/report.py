"""Generate synthetic inflated costmaps and measure actual C++ search output."""
import subprocess
import numpy as np
from scipy.ndimage import distance_transform_edt
import matplotlib.pyplot as plt

resolution = 0.05
radius = 0.25
fig, axes = plt.subplots(2, 1, figsize=(10, 8), layout="constrained")
print("gap_m,weight,length_m,min_margin_m,expanded")
for gap in (14, 18, 22, 26):
    walls = np.zeros((100, 200), dtype=bool)
    walls[[0, -1], :] = True
    walls[:, [0, -1]] = True
    walls[1:60-gap//2, 60:140] = True
    walls[61+gap//2:76, 60:140] = True
    margin = distance_transform_edt(~walls) * resolution - radius
    cost = np.where(margin <= 0, 254, 252*np.exp(-4*margin)).astype(int)
    for weight, ax, color in zip((0, 4), axes, ("#bf472b", "#007466")):
        query = f"200 100 12020 12180 {weight} " + " ".join(map(str, cost.flat))
        output = subprocess.check_output(["./bench/runner"], input=query, text=True)
        expanded, *route = map(int, output.split())
        assert route[0] == 12020 and route[-1] == 12180
        y, x = np.unravel_index(route, cost.shape)
        length = np.hypot(np.diff(x), np.diff(y)).sum()*resolution
        minimum = margin[y, x].min()
        print(f"{(gap+2)*resolution:.2f},{weight},{length:.3f},{minimum:.3f},{expanded}")
        if gap != 14:
            continue
        ax.imshow(cost, origin="lower", cmap="Blues", interpolation="nearest")
        ax.plot(x, y, color=color, lw=3)
        ax.scatter(x[::len(x)-1], y[::len(y)-1], s=80, color=color, edgecolor="white", zorder=3)
        ax.set_title(f"Weight {weight}    /    {length:.2f} m route    /    {minimum:.2f} m minimum margin",
                     color=color, fontweight="bold", loc="left")
        ax.set_axis_off()
fig.savefig("bench/routes.png", dpi=130)
