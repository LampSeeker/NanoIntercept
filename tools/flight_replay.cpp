#include "guidance_3d_core.hpp"
#include "inekf_core.hpp"
#include "ocsort_core.hpp"
#include "vision_uart_parser.hpp"

#include <array>
#include <cmath>
#include <cstdio>

using namespace guidance::core;

namespace {

constexpr unsigned frames = 481;

// Evaluate the synthetic inputs in double before rounding to Real. Native
// and Emscripten float trig functions can differ by one ULP.
Real replay_sin(Real angle) noexcept {
    return static_cast<Real>(std::sin(static_cast<double>(angle)));
}

Real replay_cos(Real angle) noexcept {
    return static_cast<Real>(std::cos(static_cast<double>(angle)));
}

// One reusable result per module, including room for the JSON envelope.
struct ReplayJson {
    std::array<char, frames * 256 + 256> bytes{};
    std::size_t size = 0;

    template<class... Args>
    bool append(const char* format, Args... args) noexcept {
        const auto available = bytes.size() - size;
        const int written = std::snprintf(bytes.data() + size, available, format, args...);
        if (written < 0 || static_cast<std::size_t>(written) >= available) return false;
        size += static_cast<std::size_t>(written);
        return true;
    }
};

ReplayJson output;

bool run_replay(Real confidence_floor, Real observation_weight, unsigned occlusion_frames) {
    OCSORTCore tracker;
    TargetInEKFCore filter;
    filter.bearing_var /= observation_weight;
    GuidanceController3DCore controller;
    VisionUartParser parser;
    std::array<TrackOutputCore, kMaxTracks> tracks{};
    std::array<std::uint8_t, kVisionMaxPacketBytes> packet{};
    int selected_id = -1;
    constexpr Real dt = 0.05f;

    output.size = 0;
    if (!output.append("%s",
        "{\"version\":1,\"name\":\"Sensor Tracking Bench\","
        "\"source\":\"C++ sensor bench / Synthetic input\",\"frames\":[\n")) return false;

    for (unsigned index = 0; index < frames; ++index) {
        const Real t = index * dt;
        const Vec3r truth(3.8f * replay_sin(t * 0.28f) - 0.6f,
                          -1.2f - 0.7f * replay_sin(t * 0.37f),
                          19.0f + 4.2f * replay_cos(t * 0.26f));
        const Real score = 0.79f + 0.15f * replay_sin(t * 0.82f + 0.2f);
        const bool occluded = (index >= 162 && index < 175)
            || (index >= 326 && index < 326 + occlusion_frames);
        const bool visible = !occluded && score >= confidence_floor;
        const Real width = 270.0f / truth.norm();
        const DetectionWire box{
            320.0f + 600.0f * truth.x() / truth.z() + 0.5f * replay_sin(t * 7.5f),
            240.0f + 600.0f * truth.y() / truth.z() + 0.4f * replay_cos(t * 6.3f),
            width + 0.55f * replay_sin(t * 4.0f), width * 0.73f, score, 0
        };
        const auto bytes = encode_detection_packet(index, index * 50, &box, visible ? 1 : 0,
                                                   packet.data(), packet.size());
        ParsedDetectionFrame frame{};
        bool parsed = false;
        for (std::size_t byte = 0; byte < bytes; ++byte) {
            parsed |= parser.feed_byte(packet[byte], frame);
        }
        if (!parsed || frame.frame_id != index || frame.count != static_cast<unsigned>(visible)) {
            return false;
        }

        const auto count = tracker.update({frame.detections.data(), frame.count}, tracks);
        const TrackOutputCore* selected = nullptr;
        for (std::size_t i = 0; i < count; ++i) {
            if (tracks[i].track_id == selected_id) {
                selected = &tracks[i];
                break;
            }
            if (selected == nullptr || tracks[i].score > selected->score) {
                selected = &tracks[i];
            }
        }
        selected_id = selected ? selected->track_id : -1;

        if (!output.append(
                "%s{\"id\":%u,\"t\":%.5f,\"det\":%u,\"tracks\":%zu,\"lock\":%d,"
                "\"truth\":[%.5f,%.5f,%.5f]",
                index == 0 ? "" : ",\n", static_cast<unsigned>(frame.frame_id), t, unsigned(frame.count), count, selected_id,
                truth.x(), truth.y(), truth.z())) return false;
        if (selected) {
            Vec3r estimate;
            Vec3r velocity;
            filter.update(Vec2r(selected->cx, selected->cy), selected->w, Vec3r::Zero(),
                          Mat3r::Identity(), dt, 0.035f, nullptr, 0.0f, nullptr, estimate, velocity);
            PursuitResult result;
            const auto status = controller.compute_pursuit_accel(
                Vec3r::Zero(), Vec3r(10.0f, 0.0f, 0.0f), estimate, velocity,
                nullptr, GuidanceMode::VectorPNG, result);
            if (!estimate.allFinite() || !result.a_cmd.allFinite()) {
                return false;
            }
            if (!output.append(
                    ",\"estimate\":[%.5f,%.5f,%.5f],\"a\":[%.5f,%.5f,%.5f],\"status\":%u}",
                    estimate.x(), estimate.y(), estimate.z(),
                    result.a_cmd.x(), result.a_cmd.y(), result.a_cmd.z(),
                    static_cast<unsigned>(status))) return false;
        } else if (!output.append("%s", ",\"estimate\":null,\"a\":null,\"status\":null}")) {
            return false;
        }
    }
    if (!output.append("\n],\"crcErrors\":%u,\"lengthErrors\":%u}\n",
                       parser.crc_errors(), parser.length_errors())) return false;
    return parser.crc_errors() == 0 && parser.length_errors() == 0;
}

} // namespace

#ifdef __EMSCRIPTEN__
extern "C" const char* replay_run(float confidence_floor, float observation_weight, unsigned occlusion_frames) {
    if (!std::isfinite(confidence_floor) || confidence_floor < 0.0f || confidence_floor > 1.0f
        || !std::isfinite(observation_weight) || observation_weight < 0.1f || observation_weight > 10.0f
        || occlusion_frames > 120) {
        return nullptr;
    }
    if (!run_replay(confidence_floor, observation_weight, occlusion_frames)) return nullptr;
    return output.bytes.data();
}
#else
int main() {
    if (!run_replay(0.35f, 1.0f, 46)) return 1;
    return std::fwrite(output.bytes.data(), 1, output.size, stdout) == output.size ? 0 : 1;
}
#endif
