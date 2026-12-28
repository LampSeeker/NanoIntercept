#include "module2_ocsort_gmc.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <ranges>
#include <unordered_set>

namespace guidance {

std::pair<std::vector<int>, std::vector<int>> hungarian_linear_sum_assignment(const Eigen::MatrixXd& cost_matrix) {
    if (cost_matrix.size() == 0) {
        return {{}, {}};
    }

    bool transposed = false;
    Eigen::MatrixXd cost = cost_matrix;
    if (cost.rows() > cost.cols()) {
        cost = cost_matrix.transpose();
        transposed = true;
    }

    const int n = static_cast<int>(cost.rows());
    const int m = static_cast<int>(cost.cols());
    constexpr double inf = std::numeric_limits<double>::infinity();

    std::vector<double> u(n + 1, 0.0);
    std::vector<double> v(m + 1, 0.0);
    std::vector<int> p(m + 1, 0);
    std::vector<int> way(m + 1, 0);

    for (int i = 1; i <= n; ++i) {
        p[0] = i;
        int j0 = 0;
        std::vector<double> minv(m + 1, inf);
        std::vector<bool> used(m + 1, false);

        while (true) {
            used[j0] = true;
            const int i0 = p[j0];
            double delta = inf;
            int j1 = 0;
            for (int j = 1; j <= m; ++j) {
                if (!used[j]) {
                    const double cur = cost(i0 - 1, j - 1) - u[i0] - v[j];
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
            for (int j = 0; j <= m; ++j) {
                if (used[j]) {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
            if (p[j0] == 0) break;
        }
        while (true) {
            const int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
            if (j0 == 0) break;
        }
    }

    std::vector<int> row_ind(n);
    std::vector<int> col_ind(n);
    std::iota(row_ind.begin(), row_ind.end(), 0);
    for (int j = 1; j <= m; ++j) {
        if (p[j] > 0) {
            col_ind[p[j] - 1] = j - 1;
        }
    }

    if (transposed) {
        std::vector<int> order(n);
        std::iota(order.begin(), order.end(), 0);
        std::ranges::sort(order, {}, [&](int idx) { return col_ind[idx]; });
        std::vector<int> sorted_r(n), sorted_c(n);
        for (int k = 0; k < n; ++k) {
            sorted_r[k] = col_ind[order[k]];
            sorted_c[k] = row_ind[order[k]];
        }
        return {sorted_r, sorted_c};
    }
    return {row_ind, col_ind};
}

// --- MaskedGMCProcessor ---

MaskedGMCProcessor::MaskedGMCProcessor(int max_corners, double quality_level, double min_distance) noexcept
    : max_corners_(max_corners), quality_level_(quality_level), min_distance_(min_distance) {}

void MaskedGMCProcessor::reset() noexcept {
    prev_gray_.release();
    prev_pts_.clear();
}

cv::Mat MaskedGMCProcessor::create_background_mask(cv::Size size, std::span<const Detection2D> boxes) const {
    cv::Mat mask(size, CV_8UC1, cv::Scalar(255));
    for (const auto& b : boxes) {
        const int x1 = std::max(0, static_cast<int>(b.cx - b.w * 0.6));
        const int y1 = std::max(0, static_cast<int>(b.cy - b.h * 0.6));
        const int x2 = std::min(size.width, static_cast<int>(b.cx + b.w * 0.6));
        const int y2 = std::min(size.height, static_cast<int>(b.cy + b.h * 0.6));
        if (x2 > x1 && y2 > y1) {
            mask(cv::Rect(x1, y1, x2 - x1, y2 - y1)).setTo(0);
        }
    }
    return mask;
}

Eigen::Matrix3d MaskedGMCProcessor::compute_affine(const cv::Mat& frame_bgr, std::span<const Detection2D> exclude_boxes) {
    cv::Mat gray;
    if (frame_bgr.channels() == 3) {
        cv::cvtColor(frame_bgr, gray, cv::COLOR_BGR2GRAY);
    } else {
        gray = frame_bgr;
    }

    const cv::Mat bg_mask = create_background_mask(gray.size(), exclude_boxes);

    if (prev_gray_.empty() || prev_pts_.size() < 10) {
        prev_gray_ = gray.clone();
        cv::goodFeaturesToTrack(gray, prev_pts_, max_corners_, quality_level_, min_distance_, bg_mask);
        return Eigen::Matrix3d::Identity();
    }

    std::vector<cv::Point2f> curr_pts;
    std::vector<uchar> status;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(prev_gray_, gray, prev_pts_, curr_pts, status, err);

    Eigen::Matrix3d affine_3x3 = Eigen::Matrix3d::Identity();
    std::vector<cv::Point2f> valid_prev, valid_curr;
    for (size_t i = 0; i < status.size(); ++i) {
        if (status[i] == 1) {
            valid_prev.push_back(prev_pts_[i]);
            valid_curr.push_back(curr_pts[i]);
        }
    }

    if (valid_prev.size() >= 8) {
        cv::Mat inliers;
        cv::Mat m_2x3 = cv::estimateAffinePartial2D(valid_prev, valid_curr, inliers, cv::RANSAC);
        if (!m_2x3.empty() && !inliers.empty() && cv::countNonZero(inliers) >= 6) {
            const double a00 = m_2x3.at<double>(0, 0);
            const double a01 = m_2x3.at<double>(0, 1);
            const double tx  = m_2x3.at<double>(0, 2);
            const double a10 = m_2x3.at<double>(1, 0);
            const double a11 = m_2x3.at<double>(1, 1);
            const double ty  = m_2x3.at<double>(1, 2);

            const double scale = std::hypot(a00, a10);
            const double max_shift = 0.20 * static_cast<double>(std::max(gray.rows, gray.cols));
            if (0.85 <= scale && scale <= 1.15 && std::abs(tx) <= max_shift && std::abs(ty) <= max_shift) {
                affine_3x3(0, 0) = a00; affine_3x3(0, 1) = a01; affine_3x3(0, 2) = tx;
                affine_3x3(1, 0) = a10; affine_3x3(1, 1) = a11; affine_3x3(1, 2) = ty;
            }
        }
    }

    prev_gray_ = gray.clone();
    cv::goodFeaturesToTrack(gray, prev_pts_, max_corners_, quality_level_, min_distance_, bg_mask);
    return affine_3x3;
}

// --- KalmanOCSORTTrack ---

KalmanOCSORTTrack::KalmanOCSORTTrack(int track_id, const Eigen::Vector4d& init_xywh, int frame_idx, double sc, int cls_id)
    : id(track_id), last_obs_frame(frame_idx), score(sc), class_id(cls_id) {
    const double u = init_xywh(0);
    const double v = init_xywh(1);
    const double w = init_xywh(2);
    const double h = init_xywh(3);
    const double a = w / std::max(h, 1e-5);

    x << u, v, a, h, 0.0, 0.0, 0.0, 0.0;
    P.diagonal() << 10.0, 10.0, 1.0, 10.0, 100.0, 100.0, 10.0, 100.0;
    Q.diagonal() << 1.0, 1.0, 0.01, 1.0, 5.0, 5.0, 0.05, 5.0;
    R.diagonal() << 4.0, 4.0, 0.1, 4.0;

    observations[frame_idx] = Eigen::Vector4d{u, v, a, h};
    snapshots[frame_idx] = {x, P};
}

void KalmanOCSORTTrack::apply_gmc(const Eigen::Matrix3d& affine_3x3) noexcept {
    const Eigen::Matrix2d r_mat = affine_3x3.block<2, 2>(0, 0);
    const Eigen::Vector2d t_vec = affine_3x3.block<2, 1>(0, 2);

    x.head<2>() = r_mat * x.head<2>() + t_vec;
    x.segment<2>(4) = r_mat * x.segment<2>(4);

    Eigen::Matrix<double, 8, 8> m_tilde = Eigen::Matrix<double, 8, 8>::Identity();
    m_tilde.block<2, 2>(0, 0) = r_mat;
    m_tilde.block<2, 2>(4, 4) = r_mat;
    P = m_tilde * P * m_tilde.transpose();
}

Eigen::Vector4d KalmanOCSORTTrack::predict() noexcept {
    Eigen::Matrix<double, 8, 8> f_mat = Eigen::Matrix<double, 8, 8>::Identity();
    for (int i = 0; i < 4; ++i) {
        f_mat(i, i + 4) = 1.0;
    }
    x = f_mat * x;
    P = f_mat * P * f_mat.transpose() + Q;
    age += 1;
    time_since_update += 1;
    return get_xywh();
}

void KalmanOCSORTTrack::kalman_update_step(const Eigen::Vector4d& z_meas) noexcept {
    Eigen::Matrix<double, 4, 8> h_mat = Eigen::Matrix<double, 4, 8>::Zero();
    for (int i = 0; i < 4; ++i) {
        h_mat(i, i) = 1.0;
    }
    const Eigen::Vector4d y = z_meas - (h_mat * x);
    const Eigen::Matrix4d s_mat = h_mat * P * h_mat.transpose() + R;
    const Eigen::Matrix<double, 8, 4> k_gain = P * h_mat.transpose() * s_mat.inverse();
    x = x + k_gain * y;
    P = (Eigen::Matrix<double, 8, 8>::Identity() - k_gain * h_mat) * P;
}

void KalmanOCSORTTrack::update_with_oru(int frame_idx, const Eigen::Vector4d& det_xywh, std::optional<double> sc, std::optional<int> cls_id) {
    const double u = det_xywh(0);
    const double v = det_xywh(1);
    const double w = det_xywh(2);
    const double h = det_xywh(3);
    const Eigen::Vector4d z_t2{u, v, w / std::max(h, 1e-5), h};
    const int gap = frame_idx - last_obs_frame;

    if (gap > 1 && snapshots.contains(last_obs_frame)) {
        const Eigen::Vector4d& z_t1 = observations[last_obs_frame];
        const auto& snap = snapshots[last_obs_frame];
        x = snap.first;
        P = snap.second;

        Eigen::Matrix<double, 8, 8> f_mat = Eigen::Matrix<double, 8, 8>::Identity();
        for (int i = 0; i < 4; ++i) f_mat(i, i + 4) = 1.0;

        for (int step = 1; step <= gap; ++step) {
            x = f_mat * x;
            P = f_mat * P * f_mat.transpose() + Q;
            const Eigen::Vector4d z_virtual = z_t1 + (static_cast<double>(step) / static_cast<double>(gap)) * (z_t2 - z_t1);
            kalman_update_step(z_virtual);
        }
    } else {
        kalman_update_step(z_t2);
    }

    observations[frame_idx] = z_t2;
    snapshots[frame_idx] = {x, P};
    last_obs_frame = frame_idx;
    hits += 1;
    time_since_update = 0;
    if (sc.has_value()) score = sc.value();
    if (cls_id.has_value()) class_id = cls_id.value();
}

std::optional<Eigen::Vector2d> KalmanOCSORTTrack::get_ocm_direction(int delta_t) const {
    if (observations.size() < 2) {
        return std::nullopt;
    }
    auto keys = observations | std::views::keys;
    std::vector<int> frames(keys.begin(), keys.end());

    const int f_end = frames.back();
    const int idx_start = std::max(0, static_cast<int>(frames.size()) - 1 - delta_t);
    const int f_start = frames[idx_start];

    const Eigen::Vector2d vec = observations.at(f_end).head<2>() - observations.at(f_start).head<2>();
    const double norm = vec.norm();
    if (norm > 1e-5) {
        return vec / norm;
    }
    return std::nullopt;
}

Eigen::Vector4d KalmanOCSORTTrack::get_xywh() const noexcept {
    const double u = x(0);
    const double v = x(1);
    const double a = x(2);
    const double h = x(3);
    return {u, v, std::max(a * h, 1e-5), std::max(h, 1e-5)};
}

// --- Cost & Tracker ---

double xywh_iou(const Eigen::Vector4d& b1, const Eigen::Vector4d& b2) noexcept {
    const double x1_min = b1(0) - b1(2) * 0.5, y1_min = b1(1) - b1(3) * 0.5;
    const double x1_max = b1(0) + b1(2) * 0.5, y1_max = b1(1) + b1(3) * 0.5;
    const double x2_min = b2(0) - b2(2) * 0.5, y2_min = b2(1) - b2(3) * 0.5;
    const double x2_max = b2(0) + b2(2) * 0.5, y2_max = b2(1) + b2(3) * 0.5;

    const double inter_w = std::max(0.0, std::min(x1_max, x2_max) - std::max(x1_min, x2_min));
    const double inter_h = std::max(0.0, std::min(y1_max, y2_max) - std::max(y1_min, y2_min));
    const double inter_area = inter_w * inter_h;
    const double union_area = b1(2) * b1(3) + b2(2) * b2(3) - inter_area + 1e-7;
    return inter_area / union_area;
}

Eigen::MatrixXd compute_ocm_iou_cost_matrix(
    std::span<const KalmanOCSORTTrack> tracks,
    std::span<const Eigen::Vector4d> detections_xywh,
    double lambda_ocm
) {
    Eigen::MatrixXd cost_matrix(tracks.size(), detections_xywh.size());

    for (size_t i = 0; i < tracks.size(); ++i) {
        const Eigen::Vector4d pred_box = tracks[i].get_xywh();
        const auto v_obs = tracks[i].get_ocm_direction();
        const Eigen::Vector2d last_uv = tracks[i].observations.at(tracks[i].last_obs_frame).head<2>();

        for (size_t j = 0; j < detections_xywh.size(); ++j) {
            const double iou = xywh_iou(pred_box, detections_xywh[j]);
            double ocm_cost = 0.0;
            if (v_obs.has_value()) {
                const Eigen::Vector2d v_cand = detections_xywh[j].head<2>() - last_uv;
                const double norm = v_cand.norm();
                if (norm > 1e-5) {
                    const double cos_sim = std::clamp(v_obs.value().dot(v_cand / norm), -1.0, 1.0);
                    ocm_cost = std::acos(cos_sim) / std::numbers::pi;
                }
            }
            cost_matrix(i, j) = -iou + lambda_ocm * ocm_cost;
        }
    }
    return cost_matrix;
}

OCSORTTracker::OCSORTTracker(double iou_threshold, double lambda_ocm, int max_age, int min_hits, bool use_gmc)
    : iou_threshold_(iou_threshold), lambda_ocm_(lambda_ocm), max_age_(max_age), min_hits_(min_hits), use_gmc_(use_gmc) {
    if (use_gmc_) {
        gmc_.emplace();
    }
}

void OCSORTTracker::reset() noexcept {
    tracks.clear();
    next_id_ = 1;
    frame_count = 0;
    if (gmc_.has_value()) {
        gmc_->reset();
    }
}

std::vector<TrackOutput> OCSORTTracker::update(std::span<const Detection2D> detections, const cv::Mat& frame_bgr) {
    std::vector<Eigen::Vector4d> boxes_xywh;
    boxes_xywh.reserve(detections.size());
    for (const auto& d : detections) {
        boxes_xywh.emplace_back(d.cx, d.cy, d.w, d.h);
    }

    if (gmc_.has_value() && !frame_bgr.empty()) {
        const Eigen::Matrix3d affine = gmc_->compute_affine(frame_bgr, detections);
        for (auto& trk : tracks) {
            trk.apply_gmc(affine);
        }
    }

    for (auto& trk : tracks) {
        trk.predict();
    }

    std::unordered_set<int> matched_tracks;
    std::unordered_set<int> matched_dets;

    if (!tracks.empty() && !boxes_xywh.empty()) {
        const Eigen::MatrixXd cost_matrix = compute_ocm_iou_cost_matrix(tracks, boxes_xywh, lambda_ocm_);
        const auto [row_ind, col_ind] = hungarian_linear_sum_assignment(cost_matrix);

        for (size_t k = 0; k < row_ind.size(); ++k) {
            const int r = row_ind[k];
            const int c = col_ind[k];
            if (xywh_iou(tracks[r].get_xywh(), boxes_xywh[c]) >= iou_threshold_) {
                tracks[r].update_with_oru(frame_count, boxes_xywh[c], detections[c].score, detections[c].class_id);
                matched_tracks.insert(r);
                matched_dets.insert(c);
            }
        }

        std::vector<int> unmatched_trks, unmatched_dets;
        for (int i = 0; i < static_cast<int>(tracks.size()); ++i) {
            if (!matched_tracks.contains(i)) unmatched_trks.push_back(i);
        }
        for (int j = 0; j < static_cast<int>(boxes_xywh.size()); ++j) {
            if (!matched_dets.contains(j)) unmatched_dets.push_back(j);
        }

        if (!unmatched_trks.empty() && !unmatched_dets.empty()) {
            Eigen::MatrixXd dist_cost = Eigen::MatrixXd::Constant(unmatched_trks.size(), unmatched_dets.size(), 1e6);
            for (size_t ii = 0; ii < unmatched_trks.size(); ++ii) {
                const auto& trk = tracks[unmatched_trks[ii]];
                const Eigen::Vector4d t_box = trk.get_xywh();
                const double gate_px = std::max(35.0, 3.0 * std::max(t_box(2), t_box(3)));
                const auto v_obs = trk.get_ocm_direction();
                const Eigen::Vector2d last_uv = trk.observations.at(trk.last_obs_frame).head<2>();

                for (size_t jj = 0; jj < unmatched_dets.size(); ++jj) {
                    const Eigen::Vector4d& d_box = boxes_xywh[unmatched_dets[jj]];
                    const double dist_px = (t_box.head<2>() - d_box.head<2>()).norm();
                    const double size_ratio = std::max(d_box(2), 1.0) / std::max(t_box(2), 1.0);
                    if (dist_px <= gate_px && 0.4 <= size_ratio && size_ratio <= 2.5) {
                        double ocm_pen = 0.0;
                        if (v_obs.has_value()) {
                            const Eigen::Vector2d v_cand = d_box.head<2>() - last_uv;
                            const double n_c = v_cand.norm();
                            if (n_c > 1e-5) {
                                const double cos_s = std::clamp(v_obs.value().dot(v_cand / n_c), -1.0, 1.0);
                                ocm_pen = std::acos(cos_s) / std::numbers::pi;
                            }
                        }
                        dist_cost(ii, jj) = (dist_px / gate_px) + lambda_ocm_ * ocm_pen;
                    }
                }
            }

            const auto [r2, c2] = hungarian_linear_sum_assignment(dist_cost);
            for (size_t k = 0; k < r2.size(); ++k) {
                const int ii = r2[k];
                const int jj = c2[k];
                if (dist_cost(ii, jj) < 1e5) {
                    const int orig_r = unmatched_trks[ii];
                    const int orig_c = unmatched_dets[jj];
                    tracks[orig_r].update_with_oru(frame_count, boxes_xywh[orig_c], detections[orig_c].score, detections[orig_c].class_id);
                    matched_tracks.insert(orig_r);
                    matched_dets.insert(orig_c);
                }
            }
        }
    }

    for (int j = 0; j < static_cast<int>(boxes_xywh.size()); ++j) {
        if (!matched_dets.contains(j)) {
            tracks.emplace_back(next_id_++, boxes_xywh[j], frame_count, detections[j].score, detections[j].class_id);
        }
    }

    std::erase_if(tracks, [&](const KalmanOCSORTTrack& t) { return t.time_since_update > max_age_; });
    frame_count += 1;

    std::vector<TrackOutput> outputs;
    for (const auto& trk : tracks) {
        if (trk.time_since_update == 0 && (trk.hits >= min_hits_ || frame_count <= min_hits_)) {
            const Eigen::Vector4d box = trk.get_xywh();
            outputs.push_back({
                .cx = box(0), .cy = box(1), .w = box(2), .h = box(3),
                .track_id = trk.id, .score = trk.score, .class_id = trk.class_id
            });
        }
    }
    return outputs;
}

} // namespace guidance
