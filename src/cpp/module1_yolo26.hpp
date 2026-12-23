#pragma once

#include "module2_ocsort_gmc.hpp"
#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#ifdef HAS_ONNXRUNTIME
#include <onnxruntime_cxx_api.h>
#endif

namespace guidance {

struct PadInfo {
    int left = 0;
    int top = 0;
    int resized_w = 0;
    int resized_h = 0;
};

[[nodiscard]] std::vector<Detection2D> yolo26_postprocess(
    const Eigen::MatrixXd& raw_output,
    double conf_thres = 0.35,
    int top_k = 300,
    bool apply_sigmoid = false
);

[[nodiscard]] std::vector<Detection2D> yolo26_dual_output_postprocess(
    const Eigen::MatrixXd& logits,
    const Eigen::MatrixXd& pred_boxes,
    cv::Size frame_shape,
    int input_size = 640,
    const std::optional<PadInfo>& pad_info = std::nullopt,
    double conf_thres = 0.35,
    int top_k = 300
);

[[nodiscard]] Eigen::MatrixXd newton_schulz_orthogonalize(const Eigen::MatrixXd& G, int steps = 5);
[[nodiscard]] double compute_progloss(int current_epoch, int total_epochs, double loss_o2m, double loss_o2o) noexcept;

#ifdef HAS_ONNXRUNTIME
class YOLO26ONNXDetector {
public:
    explicit YOLO26ONNXDetector(const std::string& model_path, int input_size = 640);

    [[nodiscard]] std::pair<std::vector<float>, PadInfo> preprocess(const cv::Mat& frame_bgr) const;
    [[nodiscard]] std::vector<Detection2D> detect(const cv::Mat& frame_bgr, double conf_thres = 0.35, int top_k = 300);

private:
    Ort::Env env_;
    Ort::Session session_{nullptr};
    std::string input_name_;
    std::vector<std::string> output_names_;
    int input_size_;
};
#endif

} // namespace guidance
