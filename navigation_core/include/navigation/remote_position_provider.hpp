// A position provider for transports that deliver whole JSON documents.
//
// `SerialPositionProvider` consumes a newline-delimited byte stream (UART).
// HTTP and MQTT deliver one complete JSON document per response/payload, with
// no trailing newline, so they need a slightly different receiver: the
// transport glue calls `feed()` with one complete document and `poll()` then
// hands it back to the navigation loop.  Parsing still goes through the single
// shared `measurementFromJson` parser, so the wire contract is identical
// across every transport.
//
// Clocks: the server stamps `timestamp_ms` with ITS OWN monotonic uptime, which
// has no relation to the trolley's uptime.  `poll()` therefore translates the
// stamp into the local clock before anyone validates it, so server, ESP32 and
// wall clocks never have to agree (see RemoteClock).
#pragma once

#include <cstddef>
#include <cstdint>

#include "navigation/position_provider.hpp"

namespace nav {

/// Maps a remote monotonic clock onto the local one without clock sync.
///
/// Every sample gives `local_arrival - remote_stamp` = clock offset + transport
/// delay.  The smallest value seen recently belongs to the fastest delivery and
/// is used as the offset, so a sample that was queued in a stalled connection
/// still comes out OLD instead of looking fresh.  The minimum is kept over two
/// rolling windows, which follows crystal drift and lasting delay changes.
class RemoteClock {
public:
    static constexpr uint64_t kWindowMs = 30000;
    /// A stamp this far behind the previous one means the server rebooted.
    static constexpr uint64_t kRestartMs = 5000;

    /// Returns false for duplicate or out-of-order stamps.
    bool toLocal(uint64_t remote_ms, uint64_t now_ms, uint64_t& local_ms);
    void reset() { started_ = false; }

private:
    bool started_{false};
    uint64_t last_remote_ms_{0};
    uint64_t window_start_ms_{0};
    int64_t previous_min_{0};
    int64_t current_min_{0};
};

/// Rotation from the UWB room frame to the navigation map frame.  Both frames
/// have their origin in a corner; only multiples of 90 degrees are supported.
struct FrameTransform {
    int rotation_deg{0};       ///< counter-clockwise: 0, 90, 180 or 270
    float room_width_m{0.0f};  ///< UWB room size along its own x axis
    float room_depth_m{0.0f};  ///< UWB room size along its own y axis
};

/// Apply `frame` in place. Returns false for an unsupported rotation.
bool applyFrameTransform(const FrameTransform& frame, PositionMeasurement& sample);

class RemotePositionProvider : public IPositionProvider {
public:
    explicit RemotePositionProvider(const char* expected_trolley_id = kDefaultTrolleyId);

    /// Parse one complete JSON document (HTTP response body / MQTT payload).
    /// Returns false when the document is malformed or addressed to another
    /// trolley.  The parsed sample is queued for the next `poll()`.
    bool feed(const char* text, std::size_t length);

    /// Feed a NUL-terminated document (convenience wrapper).
    bool feed(const char* text);

    /// `now_ms` must be read after the document arrived: it is the arrival time.
    bool poll(PositionMeasurement& out, uint64_t now_ms) override;
    const char* name() const override { return "remote-json"; }

    void setFrameTransform(const FrameTransform& frame) { frame_ = frame; }

    uint32_t parsedCount() const { return parsed_; }
    uint32_t malformedCount() const { return malformed_; }
    uint32_t outOfOrderCount() const { return out_of_order_; }

private:
    char expected_trolley_id_[kIdFieldSize]{};
    PositionMeasurement pending_{};
    bool has_pending_{false};
    RemoteClock clock_{};
    FrameTransform frame_{};
    uint32_t parsed_{0};
    uint32_t malformed_{0};
    uint32_t out_of_order_{0};
};

}  // namespace nav
