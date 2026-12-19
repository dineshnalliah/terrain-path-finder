import numpy as np 
import sys

SIZE = 500          # dimension that map will be cropped to
CELL_METERS = 30    # width of cell
MAX_SLOPE_DEG = 25.0  # cannot traverse if the slope is greater than this angle

def load_dem(path):
    import rasterio
    with rasterio.open(path) as src:
        dem = src.read(1).astype(float)
        if src.nodata is not None:
            dem[dem == src.nodata] = np.nan   # missing data (e.g. ocean edges)
    r0 = (dem.shape[0] - SIZE) // 2
    c0 = (dem.shape[1] - SIZE) // 2
    return dem[r0:r0 + SIZE, c0:c0 + SIZE]   # take the center of the tile

def synthetic_dem():
    rng = np.random.default_rng(42)
    y, x = np.mgrid[0:SIZE, 0:SIZE]
    dem = np.zeros((SIZE, SIZE))
    for _ in range(25):  # pile up random Gaussian "hills"
        cy, cx = rng.uniform(0, SIZE, 2)
        height, width = rng.uniform(50, 400), rng.uniform(15, 60)
        dem += height * np.exp(-((x - cx) ** 2 + (y - cy) ** 2) / (2 * width ** 2))
    return dem

def make_costmap(dem):
    dz_dy, dz_dx = np.gradient(dem, CELL_METERS)          # rise over run
    slope_deg = np.degrees(np.arctan(np.hypot(dz_dx, dz_dy)))

    # Roughness: how much the slope changes between neighbors (bumpy ground).
    roughness = np.abs(slope_deg - np.mean(
        [np.roll(slope_deg, s, axis=a) for a in (0, 1) for s in (-1, 1)], axis=0))

    cost = 1.0 + 0.3 * slope_deg + 0.5 * roughness       # flat ground costs 1.0
    cost[slope_deg > MAX_SLOPE_DEG] = -1.0               # -1 means impassable
    cost[~np.isfinite(cost)] = -1.0                      # missing data = impassable
    return cost, slope_deg

def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    dem = synthetic_dem() if sys.argv[1] == "--synthetic" else load_dem(sys.argv[1])
    cost, slope = make_costmap(dem)
    np.save("data/dem.npy", dem)
    with open("data/costmap.txt", "w") as f:
        f.write(f"{cost.shape[0]} {cost.shape[1]}\n")
        np.savetxt(f, cost, fmt="%.3f")
    blocked = (cost < 0).mean() * 100
    print(f"Saved data/costmap.txt ({cost.shape[0]}x{cost.shape[1]}), "
          f"max slope {slope.max():.1f} deg, {blocked:.1f}% impassable")


if __name__ == "__main__":
    main()