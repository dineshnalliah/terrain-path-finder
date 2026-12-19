# Terrain-Aware Off-Road Path Planner
 
A C++17 A* path planner that finds the cheapest drivable route across real terrain. A Python pipeline turns USGS elevation data into a traversal cost map by scoring each cell for slope and roughness and marking cells that are too steep as impassable. The C++ planner then searches that map for the optimal route, which is plotted over the terrain.
 
![Planned route over elevation and cost map](data/result.png)
 
*Left: elevation (blue = low, white = high). Right: traversal cost (dark purple = easy, yellow = hard, black = impassable). Red line: the planned A\* route.*
 
## How it works
 
### 1. Elevation to cost map (Python, NumPy)
 
`scripts/make_costmap.py` loads a USGS 3DEP 1 arc-second DEM (about 30 m per cell), crops a 500×500 region (about 15 km × 15 km), and computes:
 
- **Slope:** the terrain gradient from `np.gradient`, converted to degrees.
- **Roughness:** how much a cell's slope differs from its four neighbors, so bumpy ground scores higher than a smooth incline.
- **Cost:** `1 + 0.3 × slope + 0.5 × roughness`. Flat, smooth ground costs exactly 1.
- **Impassable:** any cell steeper than 25°, plus any cell with missing data, is set to -1.
 
### 2. A\* search (C++17)
 
`src/planner.cpp` runs A\* on an 8-connected grid:
 
- **Step cost:** step length (1 or √2) times the average cost of the two cells.
- **Heuristic:** straight-line distance to the goal. Because every cell costs at least 1, this never overestimates the remaining cost (it is *admissible*), so A\* returns the optimal path.
- **Open set:** a binary min-heap (`std::priority_queue`) with lazy deletion. Outdated entries are skipped when popped instead of being updated in place.
- **No corner cutting:** diagonal moves are blocked when either adjacent side cell is impassable.
- **Memory layout:** the grid is a single row-major `std::vector<double>` rather than nested vectors, which keeps memory contiguous and cache-friendly.
 
### 3. Visualization (Matplotlib)
 
`scripts/plot_path.py` draws the elevation and cost maps side by side with the planned route.
 
## Results
 
### Benchmarks
 
Corner-to-corner planning on randomly generated grids (costs 1–10, about 10% of cells impassable), measured with Google Benchmark on a 16-thread CPU at about 2.0 GHz:
 
| Grid size | Cells | Time |
|---|---|---|
| 100 × 100 | 10K | 1.89 ms |
| 250 × 250 | 62.5K | 12.4 ms |
| 500 × 500 | 250K | 57.1 ms |
| 1000 × 1000 | 1M | 251 ms |
 
Each 4× increase in cells costs about 4.4–4.6× more time, which matches A\*'s expected O(N log N) behavior from the heap. Random grids are close to a worst case because almost every cell gets explored. Real terrain with clear valleys usually needs fewer expansions.
 
### Tests
 
GoogleTest unit tests in `tests/test_planner.cpp` cover:
 
- Exact path cost on flat ground, both straight and diagonal
- Start equal to goal
- Detouring around an expensive hill instead of climbing it
- Finding the gap in a wall of impassable cells
- Returning "no path" when the goal is enclosed or the start is impassable