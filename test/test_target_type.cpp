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
