#pragma once

#include "../core/types.hpp"

#include <array>
#include <span>

namespace guidance::core {

struct ObsRingEntry {
    Vec4r z = Vec4r::Zero();
    int frame_idx = -1;
    bool valid = false;
};

struct SnapshotRingEntry {
    Vec8r x = Vec8r::Zero();
    Mat8r P = Mat8r::Zero();
    int frame_idx = -1;
    bool valid = false;
};

void hungarian_assign(
    const Real* cost,
    int rows,
    int cols,
    int* out_row,
    int* out_col,
    int& out_count
) noexcept;

[[nodiscard]] Real xywh_iou(const Vec4r& b1, const Vec4r& b2) noexcept;

class KalmanOCSORTTrackCore {
public:
    void init(int track_id, const Vec4r& init_xywh, int frame_idx, Real score, int class_id) noexcept;
    void apply_gmc(const Mat3r& affine_3x3) noexcept;
    Vec4r predict() noexcept;
    void update_with_oru(int frame_idx, const Vec4r& det_xywh, Real score, int class_id) noexcept;
    [[nodiscard]] bool get_ocm_direction(int delta_t, Vec2r& out_dir) const noexcept;
    [[nodiscard]] bool get_last_obs_uv(Vec2r& out_uv) const noexcept;
    [[nodiscard]] Vec4r get_xywh() const noexcept;

    bool active = false;
    int id = 0;
    Vec8r x = Vec8r::Zero();
    Mat8r P = Mat8r::Zero();

    std::array<ObsRingEntry, kMaxObsHistory> observations{};
    std::array<SnapshotRingEntry, kMaxObsHistory> snapshots{};
    std::size_t obs_head = 0;
    std::size_t obs_count = 0;

    int last_obs_frame = 0;
    int hits = 0;
    int age = 0;
    int time_since_update = 0;
    Real score = Real(1.0);
    int class_id = 0;

private:
    void kalman_update_step(const Vec4r& z_meas) noexcept;
    void push_history(int frame_idx, const Vec4r& z, const Vec8r& state_x, const Mat8r& state_P) noexcept;
    [[nodiscard]] const ObsRingEntry* find_obs(int frame_idx) const noexcept;
    [[nodiscard]] const SnapshotRingEntry* find_snapshot(int frame_idx) const noexcept;
};

class OCSORTCore {
public:
    explicit OCSORTCore(
        Real iou_threshold = Real(0.2),
        Real lambda_ocm = Real(0.2),
        int max_age = 30,
        int min_hits = 1
    ) noexcept;

    void reset() noexcept;

    [[nodiscard]] std::size_t update(
        std::span<const Detection2DCore> detections,
        std::span<TrackOutputCore> out_tracks,
        const Mat3r* affine_3x3 = nullptr
    ) noexcept;

    [[nodiscard]] std::size_t active_track_count() const noexcept;

    std::array<KalmanOCSORTTrackCore, kMaxTracks> tracks{};
    int frame_count = 0;

private:
    Real iou_threshold_;
    Real lambda_ocm_;
    int max_age_;
    int min_hits_;
    int next_id_ = 1;
};

// Keep total static pool footprint compact for XIAO ESP32-S3 SRAM (~48 KB with 16 tracks x 8 snapshots).
static_assert(sizeof(OCSORTCore) <= 50176 || sizeof(Real) > 4, "OCSORTCore float footprint exceeds ~49 KB target");

} // namespace guidance::core
