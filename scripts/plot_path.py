import numpy as np
import matplotlib.pyplot as plt

with open("data/costmap.txt") as f:
    rows, cols = map(int, f.readline().split())
    cost = np.loadtxt(f).reshape(rows, cols)
dem = np.load("data/dem.npy")
path = np.loadtxt("data/path.csv", delimiter=",", ndmin=2)

shown = np.ma.masked_where(cost < 0, cost)   # hide impassable cells
fig, axes = plt.subplots(1, 2, figsize=(14, 6))

axes[0].imshow(dem, cmap="terrain")
axes[0].set_title("Elevation")

im = axes[1].imshow(shown, cmap="viridis")
axes[1].set_facecolor("black")               # impassable cells show as black
axes[1].set_title("Traversal cost (black = impassable)")
fig.colorbar(im, ax=axes[1], fraction=0.046)

for ax in axes:
    ax.plot(path[:, 1], path[:, 0], color="red", linewidth=2, label="A* path")
    ax.plot(path[0, 1], path[0, 0], "go", markersize=10, label="Start")
    ax.plot(path[-1, 1], path[-1, 0], "r*", markersize=14, label="Goal")
    ax.legend(loc="lower right")

plt.tight_layout()
plt.savefig("data/result.png", dpi=150)
print("Saved data/result.png")