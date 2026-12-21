#include "diesel_vision_backend/armor/aim_pipeline.hpp"
#include <gtest/gtest.h>

#include <stdexcept>

using namespace diesel_vision_backend;
namespace {
HandEyeCalibration handeye() {
    HandEyeCalibration h;
    h.rotation << 0, 0, 1, -1, 0, 0, 0, -1, 0;
    h.translation_m.setZero();
    return h;
}
std::vector<Observation> frame() {
    Observation o;
    o.armor_id = 1;
    o.reprojection_error = .1;
    o.xyz_camera = Eigen::Vector3d(0, 0, 3.83);
    // 前端在相机系给出的板面法向（朝外），已做过多解判定
    o.normal_camera = Eigen::Vector3d(0, 0, -1);
    o.normal_valid = true;
    o.pose_valid = true; // 默认 false（漏填即不可用），此处造的是已解出位置的观测
    return {o};
}
std::vector<AttitudeSample> history(double t,
                                    Eigen::Quaterniond q = Eigen::Quaterniond::Identity()) {
    return {{t - .005, q}, {t + .005, q}};
}
} // namespace

TEST(AimPipeline, InterpolationNoExtrapolationOrLargeGap) {
    auto samples = history(10.);
    EXPECT_TRUE(interpolate_attitude(samples, 10.));
    EXPECT_FALSE(interpolate_attitude(samples, 11.));
    samples[1].host_received_s = 10.1;
    EXPECT_FALSE(interpolate_attitude(samples, 10.));
}
TEST(AimPipeline, FullTrackerEkfSelectionAndWorldDirectAim) {
    AimPipelineConfig c;
    c.tracker = runtime_tracker_config(.17, .25);
    AimPipeline p(handeye(), c);
    AimPipelineResult r;
    for (int i = 0; i < 20; ++i) {
        const double t = 10. + i * .01;
        r = p.process_observations(frame(), t, t + .02, history(t));
    }
    ASSERT_TRUE(r.valid);
    ASSERT_TRUE(r.tracked);
    EXPECT_EQ(r.tracked->state, TrackerState::Tracking);
    EXPECT_NEAR(r.tracked->target->xyz.x(), 4., .01);
    EXPECT_NEAR(r.angles.yaw_rad, 0., 1e-6);
    EXPECT_EQ(r.selected_plate, 0);
    EXPECT_FALSE(p.process_observations(frame(), 10., 11., history(10.)).valid);
}
TEST(AimPipeline, GeometryTransformAppliedExactlyOnce) {
    auto h = handeye();
    h.translation_m = Eigen::Vector3d(.17, 0, 0);
    AimPipelineConfig c;
    c.tracker = runtime_tracker_config(.17, .25);
    c.backend = AimBackend::DirectPnP;
    AimPipeline p(h, c);
    Eigen::Quaterniond q(Eigen::AngleAxisd(M_PI / 2., Eigen::Vector3d::UnitZ()));
    auto r = p.process_observations(frame(), 10., 10.02, history(10., q));
    ASSERT_TRUE(r.valid);
    EXPECT_NEAR(r.angles.yaw_rad, M_PI / 2., 1e-6);
}
TEST(AimPipeline, AmbiguousOrientationRejectedForTrackerButPositionUsableInDirectMode) {
    auto v = frame();
    v[0].normal_valid = false;
    AimPipelineConfig c;
    c.tracker = runtime_tracker_config(.17, .25);
    AimPipeline p(handeye(), c);
    auto r = p.process_observations(v, 10., 10.02, history(10.));
    EXPECT_FALSE(r.valid);
    EXPECT_EQ(r.world_observation_count, 0);
    c.backend = AimBackend::DirectPnP;
    p.configure(c);
    EXPECT_TRUE(p.process_observations(v, 11., 11.02, history(11.)).valid);
}
TEST(AimPipeline, PoseInvalidObservationNeverReachesWorldTransform) {
    // 位置层不可用：即使 xyz_camera 是被填成实数的兜底值，也不得进世界系变换，
    // 因此直瞄模式下没有可用目标。
    auto v = frame();
    v[0].pose_valid = false;
    AimPipelineConfig c;
    c.backend = AimBackend::DirectPnP;
    AimPipeline p(handeye(), c);
    const auto r = p.process_observations(v, 10., 10.02, history(10.));
    EXPECT_FALSE(r.valid);
    EXPECT_EQ(r.fused_count, 0);
    EXPECT_EQ(r.fused_dropped, 1);
}

TEST(AimPipeline, PoseValidWithoutNormalKeepsPositionButSkipsTracker) {
    // pose_valid=true + normal_valid=false：位置能进 direct（直瞄只用平移），
    // 但不能进 tracked_observations（EKF 需要法向求 yaw）。
    auto v = frame();
    v[0].pose_valid = true;
    v[0].normal_valid = false;
    AimPipelineConfig c;
    c.tracker = runtime_tracker_config(.17, .25);
    c.backend = AimBackend::DirectPnP;
    AimPipeline p(handeye(), c);
    const auto direct = p.process_observations(v, 10., 10.02, history(10.));
    EXPECT_TRUE(direct.valid);
    EXPECT_EQ(direct.fused_count, 1);
    EXPECT_EQ(direct.world_observation_count, 0);

    c.backend = AimBackend::TrackerEkf;
    p.configure(c);
    const auto tracked = p.process_observations(v, 11., 11.02, history(11.));
    EXPECT_EQ(tracked.fused_count, 1);
    EXPECT_EQ(tracked.world_observation_count, 0);
    EXPECT_FALSE(tracked.valid);
}

TEST(AimPipeline, RejectsIllegalPlateAndGeometry) {
    auto v = frame();
    const double t = 10.;
    v[0].armor_id = 4; // 4 板合法域 0..3，4 为非法
    AimPipelineConfig c;
    c.backend = AimBackend::DirectPnP;
    AimPipeline p(handeye(), c);
    EXPECT_FALSE(p.process_observations(v, t, t + .02, history(t)).valid);
    v = frame();
    v[0].xyz_camera.z() = -1.;
    EXPECT_FALSE(p.process_observations(v, t + 1., t + 1.02, history(t + 1.)).valid);
    v = frame();
    v[0].reprojection_error = 3.5;
    EXPECT_FALSE(p.process_observations(v, t + 2., t + 2.02, history(t + 2.)).valid);
}

TEST(AimPipeline, AcceptsUnknownPlateIdWithoutInventingOne) {
    auto observations = frame();
    observations.front().armor_id = -1;
    AimPipelineConfig config;
    config.backend = AimBackend::DirectPnP;
    AimPipeline pipeline(handeye(), config);
    const auto result = pipeline.process_observations(observations, 10.0, 10.02, history(10.0));
    EXPECT_EQ(result.fused_count, 1);
    EXPECT_TRUE(result.valid);
}
TEST(AimPipeline, FusesDuplicateSourceObservationsBeforeTracking) {
    AimPipeline p(handeye(), AimPipelineConfig{});
    p.configure([] {
        AimPipelineConfig c;
        c.tracker = runtime_tracker_config(.2, 1.0);
        return c;
    }());
    auto observations = frame();
    // 友军共享的同一块板先到，自车后到且置信度更低：融合后只保留一条，自车优先
    Observation ally = observations.front();
    ally.source = ObservationSource::AllyShared;
    ally.confidence = .95;
    observations.front().confidence = .6;
    std::vector<Observation> input{ally, observations.front()};
    AimPipelineResult r;
    for (double t : {10., 10.02, 10.04}) {
        r = p.process_observations(input, t, t + .02, history(t));
    }
    EXPECT_EQ(r.fused_count, 1);
    EXPECT_EQ(r.fused_merged, 1);
    ASSERT_TRUE(r.tracked);
    EXPECT_EQ(r.tracked->state, TrackerState::Tracking);
}

TEST(AimPipeline, StaleObservationIsDroppedByFusionEvenWhenFrameIsFresh) {
    AimPipeline p(handeye(), AimPipelineConfig{});
    p.configure([] {
        AimPipelineConfig c;
        c.tracker = runtime_tracker_config(.2, 1.0);
        c.fusion.max_age_s = .05;
        return c;
    }());
    std::vector<Observation> input = frame();
    input.front().stamp_s = 9.0; // 比本帧早 1 s，超过融合门限
    const AimPipelineResult r = p.process_observations(input, 10., 10.02, history(10.));
    EXPECT_EQ(r.fused_count, 0);
    EXPECT_EQ(r.fused_dropped, 1);
}

TEST(AimPipeline, SnapshotOnlyCarriesConfirmedTracks) {
    AimPipeline p(handeye(), AimPipelineConfig{});
    p.configure([] {
        AimPipelineConfig c;
        c.tracker = runtime_tracker_config(.2, 1.0);
        return c;
    }());
    // 第一帧不可能已确认：快照不得暴露轨迹，否则决策层会当成真目标
    const AimPipelineResult first = p.process_observations(frame(), 10., 10.02, history(10.));
    EXPECT_FALSE(first.snapshot.valid);
    EXPECT_TRUE(first.snapshot.tracks.empty());

    AimPipelineResult confirmed;
    for (double t : {10.02, 10.04, 10.06}) {
        confirmed = p.process_observations(frame(), t, t + .02, history(t));
    }
    EXPECT_TRUE(confirmed.snapshot.valid);
    ASSERT_EQ(confirmed.snapshot.tracks.size(), 1U);
    EXPECT_EQ(confirmed.snapshot.tracks.front().armor_id, 0);
}

TEST(AimPipeline, BallisticModeUsesGravitySolver) {
    AimPipelineConfig c;
    c.tracker = runtime_tracker_config(.17, .25);
    c.use_ballistic = true;
    c.bullet_speed_m_s = 23.0;
    AimPipeline p(handeye(), c);
    AimPipelineResult r;
    for (int i = 0; i < 20; ++i) {
        const double t = 10. + i * .01;
        r = p.process_observations(frame(), t, t + .02, history(t));
    }
    ASSERT_TRUE(r.valid);
    EXPECT_GT(r.angles.flight_time_s, 0.0);
    EXPECT_LT(r.angles.pitch_rad, 0.0); // 目标与枪口等高时仍须上抬，俯仰向下为正
    EXPECT_GE(r.angles.selected_armor_id, 0);
    EXPECT_EQ(r.selected_plate, r.angles.selected_armor_id);
}

TEST(AimPipeline, BallisticModeRequiresPositiveBulletSpeed) {
    AimPipelineConfig c;
    c.use_ballistic = true;
    c.bullet_speed_m_s = 0.0;
    EXPECT_THROW(AimPipeline p(handeye(), c), std::invalid_argument);
}

TEST(AimPipeline, RateLimitsAndRejectsInvalidValues) {
    WorldAimResult goal{.5, .3, true}, previous{0, 0, true};
    EXPECT_NEAR(advance_world_aim(goal, previous, .01, 30.).yaw_rad, .3 * M_PI / 180., 1e-9);
    EXPECT_FALSE(advance_world_aim(goal, previous, .01, 181.).valid);
}
