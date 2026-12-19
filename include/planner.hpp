#pragma once
#include <string>
#include <vector>

// A grid of traversal costs. cost < 0 means "impassable".
struct CostMap {
    int rows = 0;
    int cols = 0;
    std::vector<double> cost;  // row-major: index = r * cols + c

    double at(int r, int c) const { return cost[r * cols + c]; }
    bool inBounds(int r, int c) const { return r >= 0 && r < rows && c >= 0 && c < cols; }
    bool passable(int r, int c) const { return inBounds(r, c) && at(r, c) >= 0.0; }
};

struct Cell {
    int r;
    int c;
    bool operator==(const Cell& o) const { return r == o.r && c == o.c; }
};

struct PlanResult {
    bool found = false;
    std::vector<Cell> path;   // start ... goal
    double totalCost = 0.0;
    int nodesExpanded = 0;
};

CostMap loadCostMap(const std::string& filename);
PlanResult planAStar(const CostMap& map, Cell start, Cell goal);
void savePath(const std::string& filename, const PlanResult& result);