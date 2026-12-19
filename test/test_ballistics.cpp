#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "diesel_vision_backend/armor/ballistics.hpp"

namespace diesel_vision_backend {
namespace {

constexpr double kGravity = 9.7833;

double predicted_height(const TrajectorySolution& solution, double speed, double distance) {
    const double pitch_up = -solution.pitch_rad; // 物理公式里抬头为正
    const double cos_pitch = std::cos(pitch_up);
    return distance * std::tan(pitch_up) -
           kGravity * distance * distance / (2.0 * speed * speed * cos_pitch * cos_pitch);
}

} // namespace

TEST(Ballistics, SolvesFlatTargetWithShortFlightTime) {
    const auto solution = solve_trajectory(23.0, 3.0, 0.0);
    ASSERT_TRUE(solution.solvable);
    EXPECT_NEAR(solution.pitch_rad, -0.027755178212853195, 1e-9);
    EXPECT_NEAR(solution.flight_time_s, 0.13048503895182798, 1e-9);
}

TEST(Ballistics, PicksTheLowArcSolution) {
    const auto solution = solve_trajectory(10.0, 5.0, 0.0);
    ASSERT_TRUE(solution.solvable);
    EXPECT_NEAR(solution.pitch_rad, -0.2555660684061061, 1e-9);
    EXPECT_NEAR(solution.flight_time_s, 0.5167849944510158, 1e-9);
}

TEST(Ballistics, SolutionSatisfiesParabolaAndFlightTime) {
    for (const auto& [speed, distance, height] :
         std::initializer_list<std::tuple<double, double, double>>{{20.0, 5.0, 0.0},
                                                                   {20.0, 5.0, 1.0},
                                                                   {20.0, 5.0, -1.0},
                                                                   {10.0, 5.0, 1.0},
                                                                   {23.0, 8.0, 0.5}}) {
        const auto solution = solve_trajectory(speed, distance, height);
        ASSERT_TRUE(solution.solvable);
        EXPECT_NEAR(predicted_height(solution, speed, distance), height, 1e-9);
        EXPECT_NEAR(solution.flight_time_s, distance / (speed * std::cos(-solution.pitch_rad)),
                    1e-9);
    }
}

TEST(Ballistics, HigherTargetNeedsMoreElevation) {
    const auto flat = solve_trajectory(20.0, 5.0, 0.0);
    const auto high = solve_trajectory(20.0, 5.0, 1.0);
    ASSERT_TRUE(flat.solvable);
    ASSERT_TRUE(high.solvable);
    EXPECT_LT(high.pitch_rad, flat.pitch_rad);
}

TEST(Ballistics, RejectsUnreachableTarget) {
    EXPECT_FALSE(solve_trajectory(10.0, 100.0, 0.0).solvable);
}

TEST(Ballistics, RejectsInvalidInput) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(solve_trajectory(0.0, 3.0, 0.0).solvable);
    EXPECT_FALSE(solve_trajectory(-1.0, 3.0, 0.0).solvable);
    EXPECT_FALSE(solve_trajectory(nan, 3.0, 0.0).solvable);
    EXPECT_FALSE(solve_trajectory(20.0, 0.0, 0.0).solvable);
    EXPECT_FALSE(solve_trajectory(20.0, -1.0, 0.0).solvable);
    EXPECT_FALSE(solve_trajectory(20.0, 3.0, nan).solvable);
}

} // namespace diesel_vision_backend
