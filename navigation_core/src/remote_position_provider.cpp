#include "navigation/remote_position_provider.hpp"

#include <algorithm>
#include <cstring>

namespace nav {

bool RemoteClock::toLocal(uint64_t remote_ms, uint64_t now_ms, uint64_t& local_ms) {
    if (started_ && remote_ms <= last_remote_ms_) {
        if (last_remote_ms_ - remote_ms < kRestartMs) {
            return false;
        }
        started_ = false;  // server rebooted: its uptime starts again
    }
    const int64_t offset = static_cast<int64_t>(now_ms) - static_cast<int64_t>(remote_ms);
    if (!started_) {
        started_ = true;
        window_start_ms_ = now_ms;
        previous_min_ = current_min_ = offset;
    } else if (now_ms - window_start_ms_ >= kWindowMs) {
        window_start_ms_ = now_ms;
        previous_min_ = current_min_;
        current_min_ = offset;
    } else {
        current_min_ = std::min(current_min_, offset);
    }
    last_remote_ms_ = remote_ms;
    // best <= offset, so the result can never lie in the local future.
    const int64_t best = std::min({previous_min_, current_min_, offset});
    const int64_t mapped = static_cast<int64_t>(remote_ms) + best;
    local_ms = mapped > 0 ? static_cast<uint64_t>(mapped) : 0u;
    return true;
}

bool applyFrameTransform(const FrameTransform& frame, PositionMeasurement& sample) {
    constexpr float kHalfPi = 1.57079632679f;
    const float x = sample.position.x_m;
    const float y = sample.position.y_m;
    switch (frame.rotation_deg) {
        case 0:
            return true;
        case 90:
            sample.position = Position2D{frame.room_depth_m - y, x};
            break;
        case 180:
            sample.position = Position2D{frame.room_width_m - x, frame.room_depth_m - y};
            break;
        case 270:
            sample.position = Position2D{y, frame.room_width_m - x};
            break;
        default:
            return false;
    }
    sample.heading_rad += kHalfPi * static_cast<float>(frame.rotation_deg / 90);
    return true;
}

RemotePositionProvider::RemotePositionProvider(const char* expected_trolley_id) {
    copyBounded(expected_trolley_id_, sizeof(expected_trolley_id_), expected_trolley_id);
}

bool RemotePositionProvider::feed(const char* text, std::size_t length) {
    if (text == nullptr || length == 0) {
        ++malformed_;
        return false;
    }
    const JsonValue root = jsonParse(text, length);
    PositionMeasurement parsed;
    if (!measurementFromJson(root, parsed)) {
        ++malformed_;
        return false;
    }
    if (parsed.trolley_id[0] != '\0' && !boundedEquals(parsed.trolley_id, expected_trolley_id_)) {
        // Sample addressed to another trolley: drop silently (matching
        // SerialPositionProvider's behaviour), not counted as malformed.
        return false;
    }
    pending_ = parsed;
    has_pending_ = true;
    ++parsed_;
    return true;
}

bool RemotePositionProvider::feed(const char* text) {
    if (text == nullptr) {
        ++malformed_;
        return false;
    }
    return feed(text, std::strlen(text));
}

bool RemotePositionProvider::poll(PositionMeasurement& out, uint64_t now_ms) {
    if (!has_pending_) {
        return false;
    }
    has_pending_ = false;
    // A missing stamp stays 0 and is rejected by validateMeasurement.
    if (pending_.timestamp_ms != 0 &&
        !clock_.toLocal(pending_.timestamp_ms, now_ms, pending_.timestamp_ms)) {
        ++out_of_order_;
        return false;
    }
    if (!applyFrameTransform(frame_, pending_)) {
        return false;
    }
    out = pending_;
    return true;
}

}  // namespace nav
