#include "../include/planner.hpp"

#include <cmath>
#include <fstream>
#include <limits>
#include <queue>
#include <stdexcept>

CostMap loadCostMap(const std::string& filename) {
    std::ifstream in(filename);
    if (!in) throw std::runtime_error("Could not open " + filename);
    CostMap map;
    in >> map.rows >> map.cols;
    map.cost.resize(static_cast<size_t>(map.rows) * map.cols);
    for (double& v : map.cost) in >> v;
    if (!in) throw std::runtime_error("Costmap file is malformed: " + filename);
    return map;
}

PlanResult planAStar(const CostMap& map, Cell start, Cell goal) {
    PlanResult result;
    if (!map.passable(start.r, start.c) || !map.passable(goal.r, goal.c)) return result;

    const int N = map.rows * map.cols;
    const double INF = std::numeric_limits<double>::infinity();
    std::vector<double> g(N, INF);      // best known cost from start to each cell
    std::vector<int> parent(N, -1);     // where we came from, to rebuild the path
    std::vector<bool> closed(N, false); // cells already finalized

    auto idx = [&](int r, int c) { return r * map.cols + c; };
    // Heuristic: straight-line distance. Every cell costs at least 1, so this
    // never overestimates the true cost -> A* still returns the optimal path.
    auto h = [&](int r, int c) { return std::hypot(r - goal.r, c - goal.c); };

    using Entry = std::pair<double, int>;  // (f = g + h, cell index)
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;

    int s = idx(start.r, start.c);
    g[s] = 0.0;
    open.push({h(start.r, start.c), s});

    const int dr[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
    const int dc[8] = {-1, 0, 1, -1, 1, -1, 0, 1};

    while (!open.empty()) {
        int cur = open.top().second;
        open.pop();
        if (closed[cur]) continue;  // stale duplicate entry
        closed[cur] = true;
        result.nodesExpanded++;

        int r = cur / map.cols, c = cur % map.cols;
        if (r == goal.r && c == goal.c) break;

        for (int k = 0; k < 8; ++k) {
            int nr = r + dr[k], nc = c + dc[k];
            if (!map.passable(nr, nc)) continue;
            // Don't cut diagonally between two blocked cells.
            if (dr[k] != 0 && dc[k] != 0 && (!map.passable(r, nc) || !map.passable(nr, c))) continue;

            int nxt = idx(nr, nc);
            double stepLen = (dr[k] != 0 && dc[k] != 0) ? std::sqrt(2.0) : 1.0;
            double stepCost = stepLen * 0.5 * (map.at(r, c) + map.at(nr, nc));
            double newG = g[cur] + stepCost;
            if (newG < g[nxt]) {
                g[nxt] = newG;
                parent[nxt] = cur;
                open.push({newG + h(nr, nc), nxt});
            }
        }
    }

    int goalIdx = idx(goal.r, goal.c);
    if (g[goalIdx] == INF) return result;

    result.found = true;
    result.totalCost = g[goalIdx];
    for (int at = goalIdx; at != -1; at = parent[at])
        result.path.insert(result.path.begin(), {at / map.cols, at % map.cols});
    return result;
}

void savePath(const std::string& filename, const PlanResult& result) {
    std::ofstream out(filename);
    for (const Cell& cell : result.path) out << cell.r << "," << cell.c << "\n";
}