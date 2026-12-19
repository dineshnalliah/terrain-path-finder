#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include "../include/planner.hpp"

// Helper: make a rows x cols map where every cell costs `value`.
static CostMap flatMap(int rows, int cols, double value = 1.0) {
    CostMap m;
    m.rows = rows;
    m.cols = cols;
    m.cost.assign(rows * cols, value);
    return m;
}

static void setCost(CostMap& m, int r, int c, double v) { m.cost[r * m.cols + c] = v; }

static bool pathContains(const PlanResult& res, Cell cell) {
    return std::find(res.path.begin(), res.path.end(), cell) != res.path.end();
}

TEST(AStar, StraightLineOnFlatGround) {
    CostMap m = flatMap(5, 5);
    PlanResult res = planAStar(m, {0, 0}, {0, 4});
    ASSERT_TRUE(res.found);
    EXPECT_EQ(res.path.size(), 5u);
    EXPECT_NEAR(res.totalCost, 4.0, 1e-9);
}

TEST(AStar, DiagonalOnFlatGround) {
    CostMap m = flatMap(5, 5);
    PlanResult res = planAStar(m, {0, 0}, {4, 4});
    ASSERT_TRUE(res.found);
    EXPECT_NEAR(res.totalCost, 4.0 * std::sqrt(2.0), 1e-9);
}

TEST(AStar, StartEqualsGoal) {
    CostMap m = flatMap(3, 3);
    PlanResult res = planAStar(m, {1, 1}, {1, 1});
    ASSERT_TRUE(res.found);
    EXPECT_EQ(res.path.size(), 1u);
    EXPECT_NEAR(res.totalCost, 0.0, 1e-9);
}

TEST(AStar, GoesAroundExpensiveHill) {
    CostMap m = flatMap(3, 5);
    setCost(m, 1, 2, 50.0);  // a steep hill right in the middle
    PlanResult res = planAStar(m, {1, 0}, {1, 4});
    ASSERT_TRUE(res.found);
    EXPECT_FALSE(pathContains(res, {1, 2}));  // should detour, not climb
}

TEST(AStar, FindsGapInWall) {
    CostMap m = flatMap(5, 5);
    for (int r = 0; r < 4; ++r) setCost(m, r, 2, -1.0);  // wall with a gap at the bottom
    PlanResult res = planAStar(m, {0, 0}, {0, 4});
    ASSERT_TRUE(res.found);
    EXPECT_TRUE(pathContains(res, {4, 2}));
}

TEST(AStar, NoPathWhenGoalIsSurrounded) {
    CostMap m = flatMap(5, 5);
    for (int r = 1; r <= 3; ++r)
        for (int c = 1; c <= 3; ++c)
            if (!(r == 2 && c == 2)) setCost(m, r, c, -1.0);
    PlanResult res = planAStar(m, {0, 0}, {2, 2});
    EXPECT_FALSE(res.found);
}

TEST(AStar, ImpassableStartReturnsNoPath) {
    CostMap m = flatMap(3, 3);
    setCost(m, 0, 0, -1.0);
    EXPECT_FALSE(planAStar(m, {0, 0}, {2, 2}).found);
}