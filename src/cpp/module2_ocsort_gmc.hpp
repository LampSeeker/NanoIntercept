#pragma once

#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <map>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace guidance {

struct Detection2D {
    double cx = 0.0;
    double cy = 0.0;
    double w = 0.0;
    double h = 0.0;
    double score = 1.0;
    int class_id = 0;
};

struct TrackOutput {
    double cx = 0.0;
    double cy = 0.0;
    double w = 0.0;
    double h = 0.0;
    int track_id = 0;
    double score = 1.0;
    int class_id = 0;
};

[[nodiscard]] std::pair<std::vector<int>, std::vector<int>> hungarian_linear_sum_assignment(const Eigen::MatrixXd& cost_matrix);

class MaskedGMCProcessor {
public:
    explicit MaskedGMCProcessor(int max_corners = 200, double quality_level = 0.01, double min_distance = 15.0) noexcept;

    void reset() noexcept;
    [[nodiscard]] Eigen::Matrix3d compute_affine(const cv::Mat& frame_bgr, std::span<const Detection2D> exclude_boxes = {});

private:
    [[nodiscard]] cv::Mat create_background_mask(cv::Size size, std::span<const Detection2D> boxes) const;

    int max_corners_;
    double quality_level_;
    double min_distance_;
    cv::Mat prev_gray_;
    std::vector<cv::Point2f> prev_pts_;
};

class KalmanOCSORTTrack {
public:
    KalmanOCSORTTrack(int track_id, const Eigen::Vector4d& init_xywh, int frame_idx = 0, double score = 1.0, int class_id = 0);

    void apply_gmc(const Eigen::Matrix3d& affine_3x3) noexcept;
    Eigen::Vector4d predict() noexcept;
    void update_with_oru(int frame_idx, const Eigen::Vector4d& det_xywh, std::optional<double> score = std::nullopt, std::optional<int> class_id = std::nullopt);
    [[nodiscard]] std::optional<Eigen::Vector2d> get_ocm_direction(int delta_t = 3) const;
    [[nodiscard]] Eigen::Vector4d get_xywh() const noexcept;

    int id;
    Eigen::Matrix<double, 8, 1> x = Eigen::Matrix<double, 8, 1>::Zero();
    Eigen::Matrix<double, 8, 8> P = Eigen::Matrix<double, 8, 8>::Zero();
    Eigen::Matrix<double, 8, 8> Q = Eigen::Matrix<double, 8, 8>::Zero();
    Eigen::Matrix4d R = Eigen::Matrix4d::Zero();

    std::map<int, Eigen::Vector4d> observations;
    std::map<int, std::pair<Eigen::Matrix<double, 8, 1>, Eigen::Matrix<double, 8, 8>>> snapshots;
    int last_obs_frame = 0;
    int hits = 1;
    int age = 0;
    int time_since_update = 0;
    double score = 1.0;
    int class_id = 0;

private:
    void kalman_update_step(const Eigen::Vector4d& z_meas) noexcept;
};

[[nodiscard]] double xywh_iou(const Eigen::Vector4d& b1, const Eigen::Vector4d& b2) noexcept;

[[nodiscard]] Eigen::MatrixXd compute_ocm_iou_cost_matrix(
    std::span<const KalmanOCSORTTrack> tracks,
    std::span<const Eigen::Vector4d> detections_xywh,
    double lambda_ocm = 0.2
);

class OCSORTTracker {
public:
    explicit OCSORTTracker(
        double iou_threshold = 0.2,
        double lambda_ocm = 0.2,
        int max_age = 30,
        int min_hits = 1,
        bool use_gmc = true
    );

    void reset() noexcept;
    [[nodiscard]] std::vector<TrackOutput> update(std::span<const Detection2D> detections, const cv::Mat& frame_bgr = cv::Mat());

    std::vector<KalmanOCSORTTrack> tracks;
    int frame_count = 0;

private:
    double iou_threshold_;
    double lambda_ocm_;
    int max_age_;
    int min_hits_;
    bool use_gmc_;
    std::optional<MaskedGMCProcessor> gmc_;
    int next_id_ = 1;
};

} // namespace guidance
