#include "diesel_vision_backend/armor/world_snapshot.hpp"

#include <algorithm>

namespace diesel_vision_backend {
namespace {

int missed_frames_of(const TrackerResult& result) {
    // P2-6：用 tracker 真实连续丢帧计数（线性衰减可达）；纯预测帧至少算 1 次未命中，
    // 避免「刚丢一帧的预测」被当成满置信度锁定。
    return std::max(result.missed_frames, result.predicted_only ? 1 : 0);
}

} // namespace

/// 快照置信度口径（body / 头注释 / 实现三处必须一致）：
///   Lost      -> 0.0   丢失，不得作为可开火目标
///   Detecting -> 0.5   帧数不足确认，上限 0.5
///   TempLost  -> 0.2   短时丢帧，保留但强衰减（**不是 0**）
///   Tracking  -> 1.0   当前状态机下 Tracking 恒 missed_frames==0，
///                      故下方按 missed_frames 的衰减分支**实际不可达**；
///                      保留它是为了将来把「短时丢帧仍算 Tracking」做进状态机。
double track_confidence(TrackerState state, int missed_frames, int max_missed_frames) {
    if (state == TrackerState::Lost) {
        return 0.0;
    }
    if (state == TrackerState::Detecting) {
        return 0.5;
    }
    if (state == TrackerState::TempLost) {
        // 暂时丢失：保留但强烈衰减，避免上层把预测当成实测
        return 0.2;
    }
    const int limit = std::max(max_missed_frames, 1);
    const double decay = 1.0 - static_cast<double>(std::max(missed_frames, 0)) / limit;
    return std::clamp(decay, 0.0, 1.0);
}

WorldSnapshotData build_world_snapshot(const TrackerResult& result, double stamp_s,
                                       int max_missed_frames) {
    WorldSnapshotData snapshot;
    snapshot.stamp_s = stamp_s;
    if (!result.target.has_value() || result.state == TrackerState::Lost) {
        return snapshot;
    }
    const TargetState& target = result.target.value();
    SnapshotTrack track;
    track.track_id = result.track_id;
    track.target_type = result.target_type;
    track.armor_id = result.associated_armor_id;
    track.xyz_world = target.xyz;
    track.velocity_world = target.vxyz;
    track.confidence = track_confidence(result.state, missed_frames_of(result), max_missed_frames);
    track.state = static_cast<int>(result.state);
    track.armor_color = result.armor_color;
    snapshot.tracks.push_back(track);
    snapshot.valid = true;
    return snapshot;
}

} // namespace diesel_vision_backend
