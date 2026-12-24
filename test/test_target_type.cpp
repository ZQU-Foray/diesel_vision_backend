#include "diesel_vision_backend/armor/aim_pipeline.hpp"

#include <gtest/gtest.h>

namespace be = diesel_vision_backend;

TEST(TargetType, PrefersExplicitField) {
    be::Observation o;
    o.target_type = 0;
    o.armor_id = 2; // 板号不再参与类别判断
    EXPECT_EQ(be::resolve_target_type(o), 0);
}

TEST(TargetType, FallsBackToInfantryWhenUnknown) {
    be::Observation o;
    o.target_type = -1;
    o.armor_id = 2;
    EXPECT_EQ(be::resolve_target_type(o), 1);
}

TEST(TargetType, ResolvesHeavyExplicitValue) {
    be::Observation o;
    o.target_type = 2;
    EXPECT_EQ(be::resolve_target_type(o), 2);
}

TEST(TargetType, ClampsInvalidExplicitValue) {
    be::Observation o;
    o.target_type = 7;
    EXPECT_EQ(be::resolve_target_type(o), 1);
}

TEST(TargetType, TrackerReportsUnknownInsteadOfInfantryFallback) {
    be::Tracker tracker(be::runtime_tracker_config(0.2, 0.25));
    be::ArmorTrackObservation observation;
    observation.xyz = Eigen::Vector3d(0.0, 0.0, 5.0);
    observation.yaw = 0.0;
    observation.robot_id = 1; // 关联回退键
    observation.color = be::ArmorColor::Red;
    observation.reported_target_type = -1;

    const be::TrackerResult result = tracker.step({observation}, 1.0);
    EXPECT_EQ(result.target_type, -1);

    observation.reported_target_type = 0; // 后续观测已知，刷新对外类别
    const be::TrackerResult known = tracker.step({observation}, 1.02);
    EXPECT_EQ(known.target_type, 0);
}
