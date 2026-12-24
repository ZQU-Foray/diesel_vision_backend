#ifndef DIESEL_VISION_BACKEND_ARMOR_INTENT_POLICY_HPP
#define DIESEL_VISION_BACKEND_ARMOR_INTENT_POLICY_HPP

#include <cmath>

namespace diesel_vision_backend {

/// 高层意图的有效期判据：输入时间戳非法、时钟回退或超过 timeout_s 都按过期处理。
/// 不依赖 ROS 消息，供哨兵薄壳在收到观测时统一判定 last intent 是否仍有效。
inline bool intent_expired(double stamp_s, double now_s, double timeout_s) {
    if (!std::isfinite(stamp_s) || !std::isfinite(now_s) || !std::isfinite(timeout_s) ||
        timeout_s <= 0.0)
        return true;
    if (now_s < stamp_s)
        return true;
    return now_s - stamp_s > timeout_s;
}

} // namespace diesel_vision_backend

#endif // DIESEL_VISION_BACKEND_ARMOR_INTENT_POLICY_HPP
