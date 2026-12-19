#include <benchmark/benchmark.h>
#include <random>
#include "../include/planner.hpp"

// Random terrain: costs between 1 and 10, about 10% of cells impassable.
static CostMap randomMap(int n) {
    CostMap m;
    m.rows = m.cols = n;
    m.cost.resize(n * n);
    std::mt19937 rng(42);
    std::uniform_real_distribution<double> costDist(1.0, 10.0);
    std::uniform_real_distribution<double> blockDist(0.0, 1.0);
    for (double& v : m.cost) v = blockDist(rng) < 0.1 ? -1.0 : costDist(rng);
    m.cost[0] = 1.0;              // keep start and goal open
    m.cost[n * n - 1] = 1.0;
    return m;
}

static void BM_AStarCornerToCorner(benchmark::State& state) {
    int n = static_cast<int>(state.range(0));
    CostMap m = randomMap(n);
    for (auto _ : state) {
        PlanResult res = planAStar(m, {0, 0}, {n - 1, n - 1});
        benchmark::DoNotOptimize(res);
    }
}
BENCHMARK(BM_AStarCornerToCorner)->Arg(100)->Arg(250)->Arg(500)->Arg(1000)
    ->Unit(benchmark::kMillisecond);

BENCHMARK_MAIN();