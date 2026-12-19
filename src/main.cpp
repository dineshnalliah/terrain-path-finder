#include <chrono>
#include <iostream>
#include "../include/planner.hpp"

int main(int argc, char** argv) {
    if (argc != 6) {
        std::cerr << "Usage: planner <costmap.txt> <start_row> <start_col> <goal_row> <goal_col>\n";
        return 1;
    }
    CostMap map = loadCostMap(argv[1]);
    Cell start{std::stoi(argv[2]), std::stoi(argv[3])};
    Cell goal{std::stoi(argv[4]), std::stoi(argv[5])};

    auto t0 = std::chrono::steady_clock::now();
    PlanResult res = planAStar(map, start, goal);
    auto t1 = std::chrono::steady_clock::now();
    double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    if (!res.found) {
        std::cout << "No path found.\n";
        return 2;
    }
    savePath("data/path.csv", res);
    std::cout << "Path found: " << res.path.size() << " cells, cost " << res.totalCost
              << ", expanded " << res.nodesExpanded << " nodes in " << ms << " ms\n";
    return 0;
}