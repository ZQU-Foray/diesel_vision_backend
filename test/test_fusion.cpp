#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "diesel_vision_backend/armor/fusion.hpp"

namespace diesel_vision_backend {
namespace {

Observation make(int armor_id, double x, double z, double stamp, ObservationSource source,
                 TargetClass target_class = TargetClass::Armor, double confidence = 0.8) {
    Observation observation;
    observation.armor_id = armor_id;
    observation.xyz_camera = Eigen::Vector3d(x, 0.0, z);
    observation.stamp_s = stamp;
    observation.source = source;
    observation.target_class = target_class;
    observation.confidence = confidence;
    // pose_valid 默认 false（漏填即不可用）。本 helper 造的是「PnP 已解出」的观测，
    // 显式置 true，否则会被融合层按位置不可用丢弃。
    observation.pose_valid = true;
    return observation;
}

} // namespace

TEST(Fusion, KeepsFreshObservationsAndSortsByArmorId) {
    const FusionConfig config;
    const std::vector<Observation> input{make(2, 0.2, 3.0, 10.0, ObservationSource::OwnCamera),
                                         make(0, -0.2, 3.0, 10.0, ObservationSource::OwnCamera)};
    const FusionResult result = fuse_observations(input, 10.0, config);
    ASSERT_EQ(result.observations.size(), 2U);
    EXPECT_EQ(result.observations[0].armor_id, 0);
    EXPECT_EQ(result.observations[1].armor_id, 2);
    EXPECT_EQ(result.dropped_stale + result.dropped_class + result.dropped_invalid, 0);
}

TEST(Fusion, DropsStaleAndFutureStampsInsteadOfUsingThem) {
    FusionConfig config;
    config.max_age_s = 0.1;
    const std::vector<Observation> input{make(0, 0.0, 3.0, 9.5, ObservationSource::OwnCamera),
                                         make(1, 0.1, 3.0, 10.2, ObservationSource::OwnCamera)};
    const FusionResult result = fuse_observations(input, 10.0, config);
    EXPECT_TRUE(result.observations.empty());
    EXPECT_EQ(result.dropped_stale, 2);
}

TEST(Fusion, NonArmorTargetsAreDroppedWhileOnlyArmorIsImplemented) {
    const FusionConfig config;
    const std::vector<Observation> input{
        make(0, 0.0, 3.0, 10.0, ObservationSource::OwnCamera, TargetClass::EnergyMechanism),
        make(1, 0.1, 3.0, 10.0, ObservationSource::OwnCamera, TargetClass::Armor)};
    const FusionResult result = fuse_observations(input, 10.0, config);
    ASSERT_EQ(result.observations.size(), 1U);
    EXPECT_EQ(result.observations.front().armor_id, 1);
    EXPECT_EQ(result.dropped_class, 1);
}

TEST(Fusion, SameArmorFromBothSourcesKeepsOwnCameraObservation) {
    const FusionConfig config;
    const std::vector<Observation> input{
        make(1, 0.30, 3.0, 10.0, ObservationSource::AllyShared, TargetClass::Armor, 0.95),
        make(1, 0.32, 3.0, 10.0, ObservationSource::OwnCamera, TargetClass::Armor, 0.60)};
    const FusionResult result = fuse_observations(input, 10.0, config);
    ASSERT_EQ(result.observations.size(), 1U);
    EXPECT_EQ(result.observations.front().source, ObservationSource::OwnCamera);
    EXPECT_DOUBLE_EQ(result.observations.front().confidence, 0.60);
    EXPECT_EQ(result.merged, 1);
}

TEST(Fusion, SameArmorIdFarApartIsNotMerged) {
    // 0.3 m 差已超过同板门限：更可能是相邻板编号错了，合并会把误差混进跟踪
    const FusionConfig config;
    const std::vector<Observation> input{make(1, 0.0, 3.0, 10.0, ObservationSource::AllyShared),
                                         make(1, 0.3, 3.0, 10.0, ObservationSource::OwnCamera)};
    const FusionResult result = fuse_observations(input, 10.0, config);
    EXPECT_EQ(result.observations.size(), 2U);
    EXPECT_EQ(result.merged, 0);
}

TEST(Fusion, HigherConfidenceWinsWithinSameSource) {
    const FusionConfig config;
    const std::vector<Observation> input{
        make(0, 0.0, 3.0, 10.0, ObservationSource::OwnCamera, TargetClass::Armor, 0.30),
        make(0, 0.01, 3.0, 10.0, ObservationSource::OwnCamera, TargetClass::Armor, 0.90)};
    const FusionResult result = fuse_observations(input, 10.0, config);
    ASSERT_EQ(result.observations.size(), 1U);
    EXPECT_DOUBLE_EQ(result.observations.front().confidence, 0.90);
}

TEST(Fusion, IllegalIdsGeometryAndNaNsAreRejected) {
    const FusionConfig config;
    std::vector<Observation> input{make(4, 0.0, 3.0, 10.0, ObservationSource::OwnCamera),
                                   make(-2, 0.0, 3.0, 10.0, ObservationSource::OwnCamera),
                                   make(0, 0.0, 0.0, 10.0, ObservationSource::OwnCamera)};
    Observation nan = make(1, 0.0, 3.0, 10.0, ObservationSource::OwnCamera);
    nan.xyz_camera.x() = std::nan("");
    input.push_back(nan);
    const FusionResult result = fuse_observations(input, 10.0, config);
    EXPECT_TRUE(result.observations.empty());
    EXPECT_EQ(result.dropped_invalid, 4);
}

TEST(Fusion, PoseInvalidIsDroppedEvenWhenTranslationLooksFinite) {
    // pose_valid=false 表示位置层就没解出来（PnP 失败/深度<=0）。数值恰好是实数也不能留：
    // 契约认标记，不认"看起来像数"的平移，否则下游会把兜底数值当真值用。
    const FusionConfig config;
    std::vector<Observation> input{make(0, 0.0, 3.0, 10.0, ObservationSource::OwnCamera)};
    input.front().pose_valid = false;
    const FusionResult result = fuse_observations(input, 10.0, config);
    EXPECT_TRUE(result.observations.empty());
    EXPECT_EQ(result.dropped_invalid, 1);
}

TEST(Fusion, PoseValidWithoutNormalKeepsPosition) {
    // 两层口径独立：知道在哪但不知道朝哪 -> 位置这条观测仍然留下，
    // 只是 normal_valid=false，朝向要在下游降级（跟踪器不拿它算法向）。
    const FusionConfig config;
    std::vector<Observation> input{make(1, 0.1, 3.0, 10.0, ObservationSource::OwnCamera)};
    input.front().pose_valid = true;
    input.front().normal_valid = false;
    const FusionResult result = fuse_observations(input, 10.0, config);
    ASSERT_EQ(result.observations.size(), 1U);
    EXPECT_TRUE(result.observations.front().pose_valid);
    EXPECT_FALSE(result.observations.front().normal_valid);
    EXPECT_EQ(result.dropped_invalid, 0);
}

TEST(Fusion, KeepsUnknownPlateIdsSeparateForTrackerAssociation) {
    const FusionConfig config;
    const std::vector<Observation> input{make(-1, 0.0, 3.0, 10.0, ObservationSource::OwnCamera),
                                         make(-1, 0.01, 3.0, 10.0, ObservationSource::OwnCamera)};
    const FusionResult result = fuse_observations(input, 10.0, config);
    ASSERT_EQ(result.observations.size(), 2U);
    EXPECT_EQ(result.merged, 0);
    EXPECT_EQ(result.dropped_invalid, 0);
}

TEST(Fusion, InvalidConfigDropsEverythingInsteadOfGuessing) {
    FusionConfig config;
    config.max_age_s = 0.0; // 非法：没有可接受的年龄窗口
    const std::vector<Observation> input{make(0, 0.0, 3.0, 10.0, ObservationSource::OwnCamera)};
    const FusionResult result = fuse_observations(input, 10.0, config);
    EXPECT_TRUE(result.observations.empty());
    EXPECT_EQ(result.dropped_invalid, 1);
}

TEST(Fusion, RejectsOutOfRangeConfidenceAsInvalid) {
    const FusionConfig config;
    const std::vector<Observation> input{
        make(0, 0.0, 3.0, 10.0, ObservationSource::OwnCamera, TargetClass::Armor, 1.5),
        make(1, 0.1, 3.0, 10.0, ObservationSource::OwnCamera, TargetClass::Armor, -0.1),
        make(2, 0.2, 3.0, 10.0, ObservationSource::OwnCamera, TargetClass::Armor,
             std::numeric_limits<double>::quiet_NaN()),
        make(0, 0.0, 3.0, 10.0, ObservationSource::OwnCamera, TargetClass::Armor, 0.8)};
    const FusionResult result = fuse_observations(input, 10.0, config);
    ASSERT_EQ(result.observations.size(), 1U);
    EXPECT_EQ(result.dropped_invalid, 3);
    EXPECT_NEAR(result.observations.front().confidence, 0.8, 1e-9);
}

} // namespace diesel_vision_backend
