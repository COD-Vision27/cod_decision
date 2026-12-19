#include "cod_behavior/patrol/route.hpp"
#include "cod_behavior/pursuit/attack_pose_planner.hpp"
#include "cod_behavior/referee/state.hpp"

#include <gtest/gtest.h>
#include <chrono>
#include <limits>
#include <sstream>

namespace cod_behavior {
namespace {
using namespace std::chrono_literals;

TEST(Patrol, KeepsEachWaitWithItsPose) {
    std::istringstream csv(
        "id,x,y,z,qx,qy,qz,qw,command,wait_sec\n"
        "0,1,2,3,0,0,0,1,,2.5\n"
        "1,2,3,0,0,0,0,1,,-1\n"
        "2,3,4,0,0,0,0,1,,nan\n"
        "3,invalid,4,0,0,0,0,1,,2\n"
        "4,5,6,0,0,0,0,1\n");
    auto route = readRoute(csv, "field");
    ASSERT_EQ(route.size(), 2u);
    EXPECT_EQ(route[0].pose.header.frame_id, "field");
    EXPECT_DOUBLE_EQ(route[0].wait_sec, 2.5);
    EXPECT_DOUBLE_EQ(route[1].pose.pose.position.x, 5.0);
    EXPECT_DOUBLE_EQ(route[1].wait_sec, 0.0);
}

TEST(Patrol, Nav2IgnoresWaitColumn) {
    std::istringstream csv("header\n0,1,2,3,0,0,0,1,,invalid\n");
    EXPECT_EQ(readRoute(csv, "map", WaypointFormat::PosesOnly).size(), 1u);
}

TEST(Patrol, WrapsOnlyValidIndices) {
    EXPECT_EQ(nextWaypointIndex(0, 2), 1);
    EXPECT_EQ(nextWaypointIndex(1, 2), 0);
    EXPECT_EQ(nextWaypointIndex(0, 1), 0);
    EXPECT_FALSE(nextWaypointIndex(0, 0));
    EXPECT_FALSE(nextWaypointIndex(-1, 2));
    EXPECT_FALSE(nextWaypointIndex(2, 2));
}

TEST(Referee, HandlesExpiryAndReconnection) {
    RefereeState state(1.0);
    const RefereeState::Clock::time_point now{};
    EXPECT_FALSE(state.current(now));
    RefereeState::Data data;
    data.hp = 100;
    state.receive(data, now);
    ASSERT_TRUE(state.current(now + 1s));
    EXPECT_FLOAT_EQ(state.current(now + 1s)->hp, 100.f);
    EXPECT_FALSE(state.current(now + 1001ms));
    data.zone_status = true;
    state.receive(data, now + 2s);
    ASSERT_TRUE(state.current(now + 2s));
    EXPECT_TRUE(state.current(now + 2s)->zone_status);
    EXPECT_THROW(RefereeState(0.0), std::invalid_argument);
}

TEST(Referee, MaintainsRecoveryThresholds) {
    EXPECT_TRUE(needsRecovery(209));
    EXPECT_FALSE(needsRecovery(210));
    EXPECT_FALSE(recovered(349));
    EXPECT_TRUE(recovered(350));
}

class Pursuit : public testing::Test {
protected:
    nav_msgs::msg::OccupancyGrid grid;
    geometry_msgs::msg::Point robot, enemy;
    AttackPoseConfig config;

    void SetUp() override {
        grid.info.width = grid.info.height = 10;
        grid.info.resolution = 1;
        grid.data.assign(100, 0);
        enemy.x = 6;
        enemy.y = robot.y = 3;
    }
};

TEST_F(Pursuit, ChoosesNearestAndFacesTarget) {
    auto plan = calculateAttackPose(enemy, robot, grid, config);
    ASSERT_TRUE(plan.goal);
    EXPECT_EQ(plan.candidates.size(), 36u);
    EXPECT_DOUBLE_EQ(plan.goal->position.x, 5.5);
    EXPECT_DOUBLE_EQ(plan.goal->position.y, 3);
    EXPECT_DOUBLE_EQ(plan.goal->orientation.w, 1);
}

TEST_F(Pursuit, PreservesCandidatesEvenWhenBlocked) {
    grid.data.assign(100, -1);
    grid.data[35] = 51;
    auto plan = calculateAttackPose(enemy, robot, grid, config);
    EXPECT_FALSE(plan.goal);
    EXPECT_EQ(plan.candidates.size(), 36u);
    grid.data[35] = 50;
    plan = calculateAttackPose(enemy, robot, grid, config);
    ASSERT_TRUE(plan.goal);
    EXPECT_DOUBLE_EQ(plan.goal->position.x, 5.5);
}

TEST_F(Pursuit, RejectsOutOfMapAndMalformedInputs) {
    enemy.x = -0.6;
    EXPECT_FALSE(calculateAttackPose(enemy, robot, grid, config).goal);
    enemy.x = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(calculateAttackPose(enemy, robot, grid, config).goal);
    enemy.x = 6;
    grid.data.clear();
    EXPECT_FALSE(calculateAttackPose(enemy, robot, grid, config).goal);
    config.num_sectors = 0;
    EXPECT_THROW(calculateAttackPose(enemy, robot, grid, config), std::invalid_argument);
}
}  // namespace
}  // namespace cod_behavior
