#include "guidance_3d_core.hpp"
#include "inekf_core.hpp"
#include "ocsort_core.hpp"
#include "vision_uart_parser.hpp"

#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

using namespace guidance::core;

namespace {

void write_vec(std::ostream& out, const Vec3r& point) {
    out << '[' << point.x() << ',' << point.y() << ',' << point.z() << ']';
}

bool run_replay(std::ostream& out, Real confidence_floor, Real observation_weight, unsigned occlusion_frames) {
    OCSORTCore tracker;
    TargetInEKFCore filter;
    filter.bearing_var /= observation_weight;
    GuidanceController3DCore controller;
    VisionUartParser parser;
    std::array<TrackOutputCore, kMaxTracks> tracks{};
    std::array<std::uint8_t, kVisionMaxPacketBytes> packet{};
    int selected_id = -1;
    constexpr Real dt = 0.05f;
    constexpr unsigned frames = 481;

    out << std::fixed << std::setprecision(5)
        << "{\"version\":1,\"name\":\"Sensor Tracking Bench\","
        << "\"source\":\"C++ sensor bench / Synthetic input\",\"frames\":[\n";

    for (unsigned index = 0; index < frames; ++index) {
        const Real t = index * dt;
        const Vec3r truth(3.8f * std::sin(t * 0.28f) - 0.6f,
                          -1.2f - 0.7f * std::sin(t * 0.37f),
                          19.0f + 4.2f * std::cos(t * 0.26f));
        const Real score = 0.79f + 0.15f * std::sin(t * 0.82f + 0.2f);
        const bool occluded = (index >= 162 && index < 175)
            || (index >= 326 && index < 326 + occlusion_frames);
        const bool visible = !occluded && score >= confidence_floor;
        const Real width = 270.0f / truth.norm();
        const DetectionWire box{
            320.0f + 600.0f * truth.x() / truth.z() + 0.5f * std::sin(t * 7.5f),
            240.0f + 600.0f * truth.y() / truth.z() + 0.4f * std::cos(t * 6.3f),
            width + 0.55f * std::sin(t * 4.0f), width * 0.73f, score, 0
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

        out << (index == 0 ? "" : ",\n") << "{\"id\":" << frame.frame_id
            << ",\"t\":" << t << ",\"det\":" << unsigned(frame.count)
            << ",\"tracks\":" << count << ",\"lock\":" << selected_id << ",\"truth\":";
        write_vec(out, truth);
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
            out << ",\"estimate\":";
            write_vec(out, estimate);
            out << ",\"a\":";
            write_vec(out, result.a_cmd);
            out << ",\"status\":" << static_cast<unsigned>(status);
        } else {
            out << ",\"estimate\":null,\"a\":null,\"status\":null";
        }
        out << '}';
    }
    out << "\n],\"crcErrors\":" << parser.crc_errors()
        << ",\"lengthErrors\":" << parser.length_errors() << "}\n";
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
    static std::string json;
    std::ostringstream stream;
    if (!run_replay(stream, confidence_floor, observation_weight, occlusion_frames)) return nullptr;
    json = std::move(stream).str();
    return json.c_str();
}
#else
int main() {
    return run_replay(std::cout, 0.35f, 1.0f, 46) ? 0 : 1;
}
#endif
