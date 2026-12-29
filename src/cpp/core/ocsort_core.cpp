#include "eigen_workspace.hpp"
#include "ocsort_core.hpp"

#include <aerokit/tracking/ocsort.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <new>
#include <numbers>

namespace guidance::core {

namespace {
Mat8r default_Q() noexcept {
    Mat8r q = Mat8r::Zero();
    q.diagonal() << Real(1.0), Real(1.0), Real(0.01), Real(1.0),
                    Real(5.0), Real(5.0), Real(0.05), Real(5.0);
    return q;
}

Mat4r default_R() noexcept {
    Mat4r r = Mat4r::Zero();
    r.diagonal() << Real(4.0), Real(4.0), Real(0.1), Real(4.0);
    return r;
}
} // namespace

void hungarian_assign(
    const Real* cost_in,
    int rows,
    int cols,
    int* out_row,
    int* out_col,
    int& out_count
) noexcept {
    out_count = 0;
    if (rows <= 0 || cols <= 0 || cost_in == nullptr) {
        return;
    }

    constexpr int kMaxDim = static_cast<int>(kMaxTracks > kMaxDetections ? kMaxTracks : kMaxDetections);
    if (rows > kMaxDim || cols > kMaxDim) {
        return;
    }

    const bool transposed = rows > cols;
    const int n = transposed ? cols : rows;
    const int m = transposed ? rows : cols;

    std::array<Real, kMaxDim * kMaxDim> cost{};
    if (!transposed) {
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                cost[r * m + c] = cost_in[r * cols + c];
            }
        }
    } else {
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                cost[c * m + r] = cost_in[r * cols + c];
            }
        }
    }

    constexpr Real inf = std::numeric_limits<Real>::infinity();
    std::array<Real, kMaxDim + 1> u{};
    std::array<Real, kMaxDim + 1> v{};
    std::array<int, kMaxDim + 1> p{};
    std::array<int, kMaxDim + 1> way{};

    for (int i = 1; i <= n; ++i) {
        p[0] = i;
        int j0 = 0;
        std::array<Real, kMaxDim + 1> minv{};
        std::array<bool, kMaxDim + 1> used{};
        minv.fill(inf);
        used.fill(false);

        while (true) {
            used[j0] = true;
            const int i0 = p[j0];
            Real delta = inf;
            int j1 = 0;
            for (int j = 1; j <= m; ++j) {
                if (!used[j]) {
                    const Real cur = cost[(i0 - 1) * m + (j - 1)] - u[i0] - v[j];
                    if (cur < minv[j]) {
                        minv[j] = cur;
                        way[j] = j0;
                    }
                    if (minv[j] < delta) {
                        delta = minv[j];
                        j1 = j;
                    }
                }
            }
            if (!std::isfinite(delta)) {
                break;
            }
            for (int j = 0; j <= m; ++j) {
                if (used[j]) {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
            if (p[j0] == 0) {
                break;
            }
        }

        while (j0 != 0) {
            const int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        }
    }

    std::array<int, kMaxDim> row_ind{};
    std::array<int, kMaxDim> col_ind{};
    for (int i = 0; i < n; ++i) {
        row_ind[i] = i;
        col_ind[i] = -1;
    }
    for (int j = 1; j <= m; ++j) {
        if (p[j] > 0) {
            col_ind[p[j] - 1] = j - 1;
        }
    }

    for (int k = 0; k < n; ++k) {
        if (col_ind[k] < 0) {
            continue;
        }
        if (transposed) {
            out_row[out_count] = col_ind[k];
            out_col[out_count] = row_ind[k];
        } else {
            out_row[out_count] = row_ind[k];
            out_col[out_count] = col_ind[k];
        }
        ++out_count;
    }
}

Real xywh_iou(const Vec4r& b1, const Vec4r& b2) noexcept {
    const Real x1_min = b1(0) - b1(2) * Real(0.5);
    const Real y1_min = b1(1) - b1(3) * Real(0.5);
    const Real x1_max = b1(0) + b1(2) * Real(0.5);
    const Real y1_max = b1(1) + b1(3) * Real(0.5);

    const Real x2_min = b2(0) - b2(2) * Real(0.5);
    const Real y2_min = b2(1) - b2(3) * Real(0.5);
    const Real x2_max = b2(0) + b2(2) * Real(0.5);
    const Real y2_max = b2(1) + b2(3) * Real(0.5);

    const Real inter_w = std::max(Real(0.0), std::min(x1_max, x2_max) - std::max(x1_min, x2_min));
    const Real inter_h = std::max(Real(0.0), std::min(y1_max, y2_max) - std::max(y1_min, y2_min));
    const Real inter_area = inter_w * inter_h;
    const Real union_area = b1(2) * b1(3) + b2(2) * b2(3) - inter_area + Real(1e-7);
    return inter_area / union_area;
}

void KalmanOCSORTTrackCore::init(int track_id, const Vec4r& init_xywh, int frame_idx, Real sc, int cls_id) noexcept {
    active = true;
    id = track_id;
    last_obs_frame = frame_idx;
    hits = 1;
    age = 0;
    time_since_update = 0;
    score = sc;
    class_id = cls_id;

    observations = {};
    snapshots = {};
    obs_head = 0;
    obs_count = 0;

    const Real u = init_xywh(0);
    const Real v = init_xywh(1);
    const Real w = init_xywh(2);
    const Real h = init_xywh(3);
    const Real a = w / std::max(h, Real(1e-5));

    x << u, v, a, h, Real(0.0), Real(0.0), Real(0.0), Real(0.0);
    P.setZero();
    P.diagonal() << Real(10.0), Real(10.0), Real(1.0), Real(10.0),
                    Real(100.0), Real(100.0), Real(10.0), Real(100.0);

    push_history(frame_idx, Vec4r(u, v, a, h), x, P);
}

void KalmanOCSORTTrackCore::push_history(int frame_idx, const Vec4r& z, const Vec8r& state_x, const Mat8r& state_P) noexcept {
    observations[obs_head] = {z, frame_idx, true};
    snapshots[obs_head] = {state_x, state_P, frame_idx, true};
    obs_head = (obs_head + 1) % kMaxObsHistory;
    if (obs_count < kMaxObsHistory) {
        ++obs_count;
    }
}

const ObsRingEntry* KalmanOCSORTTrackCore::find_obs(int frame_idx) const noexcept {
    for (std::size_t i = 0; i < kMaxObsHistory; ++i) {
        if (observations[i].valid && observations[i].frame_idx == frame_idx) {
            return &observations[i];
        }
    }
    return nullptr;
}

const SnapshotRingEntry* KalmanOCSORTTrackCore::find_snapshot(int frame_idx) const noexcept {
    for (std::size_t i = 0; i < kMaxObsHistory; ++i) {
        if (snapshots[i].valid && snapshots[i].frame_idx == frame_idx) {
            return &snapshots[i];
        }
    }
    return nullptr;
}

void KalmanOCSORTTrackCore::apply_gmc(const Mat3r& affine_3x3) noexcept {
    const Mat2r r_mat = affine_3x3.block<2, 2>(0, 0);
    const Vec2r t_vec = affine_3x3.block<2, 1>(0, 2);

    x.head<2>() = r_mat * x.head<2>() + t_vec;
    x.segment<2>(4) = r_mat * x.segment<2>(4);

    Mat8r m_tilde = Mat8r::Identity();
    m_tilde.block<2, 2>(0, 0) = r_mat;
    m_tilde.block<2, 2>(4, 4) = r_mat;
    P = m_tilde * P * m_tilde.transpose();
}

Vec4r KalmanOCSORTTrackCore::predict() noexcept {
    Mat8r f_mat = Mat8r::Identity();
    for (int i = 0; i < 4; ++i) {
        f_mat(i, i + 4) = Real(1.0);
    }
    x = f_mat * x;
    P = f_mat * P * f_mat.transpose() + default_Q();
    age += 1;
    time_since_update += 1;
    return get_xywh();
}

void KalmanOCSORTTrackCore::kalman_update_step(const Vec4r& z_meas) noexcept {
    Mat4x8r h_mat = Mat4x8r::Zero();
    for (int i = 0; i < 4; ++i) {
        h_mat(i, i) = Real(1.0);
    }
    const Vec4r y = z_meas - (h_mat * x);
    const Mat4r s_mat = h_mat * P * h_mat.transpose() + default_R();
    const Mat4r s_inv = s_mat.inverse();
    if (!s_inv.allFinite()) {
        return;
    }
    const Mat8x4r k_gain = P * h_mat.transpose() * s_inv;
    x = x + k_gain * y;
    P = (Mat8r::Identity() - k_gain * h_mat) * P;
}

void KalmanOCSORTTrackCore::update_with_oru(int frame_idx, const Vec4r& det_xywh, Real sc, int cls_id) noexcept {
    const Real u = det_xywh(0);
    const Real v = det_xywh(1);
    const Real w = det_xywh(2);
    const Real h = det_xywh(3);
    const Vec4r z_t2(u, v, w / std::max(h, Real(1e-5)), h);
    const int gap = frame_idx - last_obs_frame;

    const SnapshotRingEntry* snap = (gap > 1) ? find_snapshot(last_obs_frame) : nullptr;
    const ObsRingEntry* obs1 = (gap > 1) ? find_obs(last_obs_frame) : nullptr;

    if (gap > 1 && snap != nullptr && obs1 != nullptr && gap <= 60) {
        const Vec4r z_t1 = obs1->z;
        x = snap->x;
        P = snap->P;

        Mat8r f_mat = Mat8r::Identity();
        for (int i = 0; i < 4; ++i) {
            f_mat(i, i + 4) = Real(1.0);
        }

        for (int step = 1; step <= gap; ++step) {
            x = f_mat * x;
            P = f_mat * P * f_mat.transpose() + default_Q();
            const Real alpha = static_cast<Real>(step) / static_cast<Real>(gap);
            const Vec4r z_virtual = z_t1 + alpha * (z_t2 - z_t1);
            kalman_update_step(z_virtual);
        }
    } else {
        kalman_update_step(z_t2);
    }

    push_history(frame_idx, z_t2, x, P);
    last_obs_frame = frame_idx;
    hits += 1;
    time_since_update = 0;
    score = sc;
    class_id = cls_id;
}

bool KalmanOCSORTTrackCore::get_ocm_direction(int delta_t, Vec2r& out_dir) const noexcept {
    if (obs_count < 2) {
        return false;
    }
    const std::size_t idx_end = (obs_head + kMaxObsHistory - 1) % kMaxObsHistory;
    const std::size_t back_steps = std::min<std::size_t>(
        obs_count - 1,
        delta_t > 0 ? static_cast<std::size_t>(delta_t) : 1
    );
    const std::size_t idx_start = (idx_end + kMaxObsHistory - back_steps) % kMaxObsHistory;

    if (!observations[idx_end].valid || !observations[idx_start].valid) {
        return false;
    }
    const Vec2r vec = observations[idx_end].z.head<2>() - observations[idx_start].z.head<2>();
    const Real norm = vec.norm();
    if (norm <= Real(1e-5)) {
        return false;
    }
    out_dir = vec / norm;
    return true;
}

bool KalmanOCSORTTrackCore::get_last_obs_uv(Vec2r& out_uv) const noexcept {
    const ObsRingEntry* last = find_obs(last_obs_frame);
    if (last != nullptr) {
        out_uv = last->z.head<2>();
        return true;
    }
    if (obs_count == 0) {
        return false;
    }
    const std::size_t idx_end = (obs_head + kMaxObsHistory - 1) % kMaxObsHistory;
    if (!observations[idx_end].valid) {
        return false;
    }
    out_uv = observations[idx_end].z.head<2>();
    return true;
}

Vec4r KalmanOCSORTTrackCore::get_xywh() const noexcept {
    const Real u = x(0);
    const Real v = x(1);
    const Real a = x(2);
    const Real h = x(3);
    return {u, v, std::max(a * h, Real(1e-5)), std::max(h, Real(1e-5))};
}

OCSORTCore::OCSORTCore(Real iou_threshold, Real lambda_ocm, int max_age, int min_hits) noexcept
    : iou_threshold_(iou_threshold), lambda_ocm_(lambda_ocm), max_age_(max_age), min_hits_(min_hits) {
    reset();
}

void OCSORTCore::reset() noexcept {
    for (auto& t : tracks) {
        t.active = false;
    }
    next_id_ = 1;
    frame_count = 0;
}

std::size_t OCSORTCore::active_track_count() const noexcept {
    std::size_t count = 0;
    for (const auto& t : tracks) {
        if (t.active) {
            ++count;
        }
    }
    return count;
}

std::size_t OCSORTCore::update(
    std::span<const Detection2DCore> detections,
    std::span<TrackOutputCore> out_tracks,
    const Mat3r* affine_3x3
) noexcept {
    const std::size_t num_dets = std::min(detections.size(), kMaxDetections);
    std::array<Vec4r, kMaxDetections> det_boxes{};
    for (std::size_t j = 0; j < num_dets; ++j) {
        det_boxes[j] = Vec4r(detections[j].cx, detections[j].cy, detections[j].w, detections[j].h);
    }

    if (affine_3x3 != nullptr) {
        for (auto& trk : tracks) {
            if (trk.active) {
                trk.apply_gmc(*affine_3x3);
            }
        }
    }

    std::array<int, kMaxTracks> active_idx{};
    int num_trks = 0;
    for (int i = 0; i < static_cast<int>(kMaxTracks); ++i) {
        if (tracks[i].active) {
            tracks[i].predict();
            active_idx[num_trks++] = i;
        }
    }

    std::array<bool, kMaxTracks> matched_trk{};
    std::array<bool, kMaxDetections> matched_det{};

    if (num_trks > 0 && num_dets > 0) {
        std::array<Real, kMaxTracks * kMaxDetections> cost{};
        constexpr Real kPi = std::numbers::pi_v<Real>;

        for (int i = 0; i < num_trks; ++i) {
            const auto& trk = tracks[active_idx[i]];
            const Vec4r pred_box = trk.get_xywh();
            Vec2r v_obs = Vec2r::Zero();
            const bool has_ocm = trk.get_ocm_direction(3, v_obs);
            Vec2r last_uv = pred_box.head<2>();
            (void)trk.get_last_obs_uv(last_uv);

            for (std::size_t j = 0; j < num_dets; ++j) {
                const Real iou = xywh_iou(pred_box, det_boxes[j]);
                Real ocm_cost = Real(0.0);
                if (has_ocm) {
                    const Vec2r v_cand = det_boxes[j].head<2>() - last_uv;
                    const Real norm = v_cand.norm();
                    if (norm > Real(1e-5)) {
                        const Real cos_sim = std::clamp(v_obs.dot(v_cand / norm), Real(-1.0), Real(1.0));
                        ocm_cost = std::acos(cos_sim) / kPi;
                    }
                }
                cost[i * static_cast<int>(num_dets) + static_cast<int>(j)] = -iou + lambda_ocm_ * ocm_cost;
            }
        }

        std::array<int, kMaxTracks> r1{};
        std::array<int, kMaxTracks> c1{};
        int match_cnt = 0;
        hungarian_assign(cost.data(), num_trks, static_cast<int>(num_dets), r1.data(), c1.data(), match_cnt);

        for (int k = 0; k < match_cnt; ++k) {
            const int i = r1[k];
            const int j = c1[k];
            const int pool_i = active_idx[i];
            if (xywh_iou(tracks[pool_i].get_xywh(), det_boxes[j]) >= iou_threshold_) {
                tracks[pool_i].update_with_oru(frame_count, det_boxes[j], detections[j].score, detections[j].class_id);
                matched_trk[i] = true;
                matched_det[j] = true;
            }
        }

        // Second stage: distance-gated recovery for unmatched tracks and detections.
        std::array<int, kMaxTracks> un_trks{};
        std::array<int, kMaxDetections> un_dets{};
        int n_un_trks = 0;
        int n_un_dets = 0;
        for (int i = 0; i < num_trks; ++i) {
            if (!matched_trk[i]) {
                un_trks[n_un_trks++] = i;
            }
        }
        for (std::size_t j = 0; j < num_dets; ++j) {
            if (!matched_det[j]) {
                un_dets[n_un_dets++] = static_cast<int>(j);
            }
        }

        if (n_un_trks > 0 && n_un_dets > 0) {
            std::array<Real, kMaxTracks * kMaxDetections> dist_cost{};
            dist_cost.fill(Real(1e6));

            for (int ii = 0; ii < n_un_trks; ++ii) {
                const auto& trk = tracks[active_idx[un_trks[ii]]];
                const Vec4r t_box = trk.get_xywh();
                const Real gate_px = std::max(Real(35.0), Real(3.0) * std::max(t_box(2), t_box(3)));
                Vec2r v_obs = Vec2r::Zero();
                const bool has_ocm = trk.get_ocm_direction(3, v_obs);
                Vec2r last_uv = t_box.head<2>();
                (void)trk.get_last_obs_uv(last_uv);

                for (int jj = 0; jj < n_un_dets; ++jj) {
                    const Vec4r& d_box = det_boxes[un_dets[jj]];
                    const Real dist_px = (t_box.head<2>() - d_box.head<2>()).norm();
                    const Real size_ratio = std::max(d_box(2), Real(1.0)) / std::max(t_box(2), Real(1.0));
                    if (dist_px <= gate_px && Real(0.4) <= size_ratio && size_ratio <= Real(2.5)) {
                        Real ocm_pen = Real(0.0);
                        if (has_ocm) {
                            const Vec2r v_cand = d_box.head<2>() - last_uv;
                            const Real n_c = v_cand.norm();
                            if (n_c > Real(1e-5)) {
                                const Real cos_s = std::clamp(v_obs.dot(v_cand / n_c), Real(-1.0), Real(1.0));
                                ocm_pen = std::acos(cos_s) / kPi;
                            }
                        }
                        dist_cost[ii * n_un_dets + jj] = (dist_px / gate_px) + lambda_ocm_ * ocm_pen;
                    }
                }
            }

            std::array<int, kMaxTracks> r2{};
            std::array<int, kMaxTracks> c2{};
            int match_cnt2 = 0;
            hungarian_assign(dist_cost.data(), n_un_trks, n_un_dets, r2.data(), c2.data(), match_cnt2);

            for (int k = 0; k < match_cnt2; ++k) {
                const int ii = r2[k];
                const int jj = c2[k];
                if (dist_cost[ii * n_un_dets + jj] < Real(1e5)) {
                    const int i = un_trks[ii];
                    const int j = un_dets[jj];
                    const int pool_i = active_idx[i];
                    tracks[pool_i].update_with_oru(frame_count, det_boxes[j], detections[j].score, detections[j].class_id);
                    matched_trk[i] = true;
                    matched_det[j] = true;
                }
            }
        }
    }

    // Spawn new tracks from unmatched detections if pool has free slots.
    for (std::size_t j = 0; j < num_dets; ++j) {
        if (!matched_det[j]) {
            for (auto& slot : tracks) {
                if (!slot.active) {
                    slot.init(next_id_++, det_boxes[j], frame_count, detections[j].score, detections[j].class_id);
                    break;
                }
            }
        }
    }

    for (auto& trk : tracks) {
        if (trk.active && trk.time_since_update > max_age_) {
            trk.active = false;
        }
    }
    frame_count += 1;

    std::size_t out_count = 0;
    for (const auto& trk : tracks) {
        if (trk.active && trk.time_since_update == 0 && (trk.hits >= min_hits_ || frame_count <= min_hits_)) {
            if (out_count >= out_tracks.size()) {
                break;
            }
            const Vec4r box = trk.get_xywh();
            out_tracks[out_count++] = {
                box(0), box(1), box(2), box(3),
                trk.id, trk.score, trk.class_id
            };
        }
    }
    return out_count;
}

} // namespace guidance::core

namespace AeroKit::Tracking {

namespace {
using Impl = ::guidance::core::OCSORTCore;

static_assert(sizeof(Impl) <= OCSORTCore::kStorageSize, "OCSORTCore static storage too small");
static_assert(alignof(Impl) <= OCSORTCore::kStorageAlign, "OCSORTCore static storage under-aligned");

inline Impl* as_impl(std::byte* storage) noexcept {
    return std::launder(reinterpret_cast<Impl*>(storage));
}

inline const Impl* as_impl(const std::byte* storage) noexcept {
    return std::launder(reinterpret_cast<const Impl*>(storage));
}
} // namespace

OCSORTCore::OCSORTCore(Core::Real iou_threshold, Core::Real lambda_ocm, int max_age, int min_hits) noexcept {
    ::new (static_cast<void*>(storage_)) Impl(iou_threshold, lambda_ocm, max_age, min_hits);
}

OCSORTCore::~OCSORTCore() noexcept {
    as_impl(storage_)->~Impl();
}

void OCSORTCore::reset() noexcept {
    as_impl(storage_)->reset();
}

std::size_t OCSORTCore::update(
    std::span<const Detection2DCore> detections,
    std::span<TrackOutputCore> out_tracks,
    const Core::Mat3r* affine_3x3
) noexcept {
    return as_impl(storage_)->update(detections, out_tracks, affine_3x3);
}

std::size_t OCSORTCore::active_track_count() const noexcept {
    return as_impl(storage_)->active_track_count();
}

} // namespace AeroKit::Tracking
