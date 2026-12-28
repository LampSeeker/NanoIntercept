#include "module1_yolo26.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <ranges>
#include <stdexcept>

namespace guidance {

namespace {
[[nodiscard]] constexpr double scalar_sigmoid(double x) noexcept {
    const double clamped = std::clamp(x, -80.0, 80.0);
    return 1.0 / (1.0 + std::exp(-clamped));
}
} // namespace

std::vector<Detection2D> yolo26_postprocess(
    const Eigen::MatrixXd& raw_output,
    double conf_thres,
    int top_k,
    bool apply_sigmoid
) {
    if (raw_output.rows() < 5) {
        throw std::invalid_argument("Expected at least 5 channels (4 box + >=1 class)");
    }

    const int num_preds = static_cast<int>(raw_output.cols());
    const int num_classes = static_cast<int>(raw_output.rows()) - 4;

    std::vector<double> max_scores(num_preds);
    std::vector<int> class_ids(num_preds);

    for (int i = 0; i < num_preds; ++i) {
        double best_s = -1.0;
        int best_c = 0;
        for (int c = 0; c < num_classes; ++c) {
            double s = raw_output(4 + c, i);
            if (apply_sigmoid) s = scalar_sigmoid(s);
            if (s > best_s) {
                best_s = s;
                best_c = c;
            }
        }
        max_scores[i] = best_s;
        class_ids[i] = best_c;
    }

    std::vector<int> indices(num_preds);
    std::iota(indices.begin(), indices.end(), 0);
    if (num_preds > top_k) {
        std::ranges::nth_element(indices, indices.end() - top_k, {}, [&](int idx) { return max_scores[idx]; });
        indices.erase(indices.begin(), indices.end() - top_k);
    }

    std::vector<Detection2D> results;
    for (int idx : indices) {
        if (max_scores[idx] >= conf_thres) {
            results.push_back({
                .cx = raw_output(0, idx),
                .cy = raw_output(1, idx),
                .w = raw_output(2, idx),
                .h = raw_output(3, idx),
                .score = max_scores[idx],
                .class_id = class_ids[idx]
            });
        }
    }

    std::ranges::sort(results, std::ranges::greater{}, &Detection2D::score);
    return results;
}

std::vector<Detection2D> yolo26_dual_output_postprocess(
    const Eigen::MatrixXd& logits,
    const Eigen::MatrixXd& pred_boxes,
    cv::Size frame_shape,
    int input_size,
    const std::optional<PadInfo>& pad_info,
    double conf_thres,
    int top_k
) {
    const int num_preds = static_cast<int>(logits.rows());
    const int num_classes = static_cast<int>(logits.cols());

    std::vector<double> max_scores(num_preds);
    std::vector<int> class_ids(num_preds);

    for (int i = 0; i < num_preds; ++i) {
        double best_s = -1.0;
        int best_c = 0;
        for (int c = 0; c < num_classes; ++c) {
            const double s = scalar_sigmoid(logits(i, c));
            if (s > best_s) {
                best_s = s;
                best_c = c;
            }
        }
        max_scores[i] = best_s;
        class_ids[i] = best_c;
    }

    std::vector<int> indices(num_preds);
    std::iota(indices.begin(), indices.end(), 0);
    if (num_preds > top_k) {
        std::ranges::nth_element(indices, indices.end() - top_k, {}, [&](int idx) { return max_scores[idx]; });
        indices.erase(indices.begin(), indices.end() - top_k);
    }

    const int frame_w = frame_shape.width;
    const int frame_h = frame_shape.height;
    PadInfo pad;
    if (!pad_info.has_value()) {
        const double scale = static_cast<double>(input_size) / static_cast<double>(std::max(frame_h, frame_w));
        pad = {
            .left = 0,
            .top = 0,
            .resized_w = std::max(1, static_cast<int>(std::llround(frame_w * scale))),
            .resized_h = std::max(1, static_cast<int>(std::llround(frame_h * scale)))
        };
        pad.left = (input_size - pad.resized_w) / 2;
        pad.top = (input_size - pad.resized_h) / 2;
    } else {
        pad = pad_info.value();
    }

    std::vector<Detection2D> results;
    for (int idx : indices) {
        if (max_scores[idx] < conf_thres) continue;

        const double bx = pred_boxes(idx, 0) * input_size;
        const double by = pred_boxes(idx, 1) * input_size;
        const double bw_raw = pred_boxes(idx, 2) * input_size;
        const double bh_raw = pred_boxes(idx, 3) * input_size;

        const double cx = std::clamp((bx - pad.left) * (frame_w / static_cast<double>(pad.resized_w)), 0.0, static_cast<double>(frame_w));
        const double cy = std::clamp((by - pad.top) * (frame_h / static_cast<double>(pad.resized_h)), 0.0, static_cast<double>(frame_h));
        const double bw = std::clamp(bw_raw * (frame_w / static_cast<double>(pad.resized_w)), 0.0, static_cast<double>(frame_w));
        const double bh = std::clamp(bh_raw * (frame_h / static_cast<double>(pad.resized_h)), 0.0, static_cast<double>(frame_h));

        if (bw > 1.0 && bh > 1.0) {
            results.push_back({
                .cx = cx, .cy = cy, .w = bw, .h = bh,
                .score = max_scores[idx], .class_id = class_ids[idx]
            });
        }
    }

    std::ranges::sort(results, std::ranges::greater{}, &Detection2D::score);
    return results;
}

Eigen::MatrixXd newton_schulz_orthogonalize(const Eigen::MatrixXd& G, int steps) {
    constexpr double a = 3.4445;
    constexpr double b = -4.7750;
    constexpr double c = 2.0315;

    Eigen::MatrixXd X = G / (G.norm() + 1e-7);
    const bool transposed = X.rows() > X.cols();
    if (transposed) X.transposeInPlace();

    for (int s = 0; s < steps; ++s) {
        const Eigen::MatrixXd A = X * X.transpose();
        const Eigen::MatrixXd B = b * A + c * (A * A);
        X = a * X + B * X;
    }

    if (transposed) X.transposeInPlace();
    return X;
}

double compute_progloss(int current_epoch, int total_epochs, double loss_o2m, double loss_o2o) noexcept {
    const double progress = std::clamp(static_cast<double>(current_epoch) / std::max(total_epochs, 1), 0.0, 1.0);
    const double lambda_weight = 0.2 + 0.6 * progress;
    return (1.0 - lambda_weight) * loss_o2m + lambda_weight * loss_o2o;
}

#ifdef HAS_ONNXRUNTIME
YOLO26ONNXDetector::YOLO26ONNXDetector(const std::string& model_path, int input_size)
    : env_(ORT_LOGGING_LEVEL_WARNING, "YOLO26ONNX"), input_size_(input_size) {
    Ort::SessionOptions options;
    options.EnableMemPattern();
    options.SetExecutionMode(ExecutionMode::ORT_SEQUENTIAL);

#ifdef _WIN32
    std::wstring wpath(model_path.begin(), model_path.end());
    session_ = Ort::Session(env_, wpath.c_str(), options);
#else
    session_ = Ort::Session(env_, model_path.c_str(), options);
#endif

    Ort::AllocatorWithDefaultOptions allocator;
    input_name_ = session_.GetInputNameAllocated(0, allocator).get();
    const size_t num_outputs = session_.GetOutputCount();
    for (size_t i = 0; i < num_outputs; ++i) {
        output_names_.push_back(session_.GetOutputNameAllocated(i, allocator).get());
    }
}

std::pair<std::vector<float>, PadInfo> YOLO26ONNXDetector::preprocess(const cv::Mat& frame_bgr) const {
    const int frame_h = frame_bgr.rows;
    const int frame_w = frame_bgr.cols;
    const double scale = static_cast<double>(input_size_) / static_cast<double>(std::max(frame_h, frame_w));

    PadInfo pad{
        .left = 0,
        .top = 0,
        .resized_w = std::max(1, static_cast<int>(std::llround(frame_w * scale))),
        .resized_h = std::max(1, static_cast<int>(std::llround(frame_h * scale)))
    };
    pad.left = (input_size_ - pad.resized_w) / 2;
    pad.top = (input_size_ - pad.resized_h) / 2;

    cv::Mat canvas(input_size_, input_size_, CV_8UC3, cv::Scalar(114, 114, 114));
    cv::Mat resized;
    cv::resize(frame_bgr, resized, cv::Size(pad.resized_w, pad.resized_h));
    resized.copyTo(canvas(cv::Rect(pad.left, pad.top, pad.resized_w, pad.resized_h)));

    cv::Mat rgb;
    cv::cvtColor(canvas, rgb, cv::COLOR_BGR2RGB);

    std::vector<float> tensor(3 * input_size_ * input_size_);
    const int area = input_size_ * input_size_;
    for (int y = 0; y < input_size_; ++y) {
        const cv::Vec3b* row_ptr = rgb.ptr<cv::Vec3b>(y);
        for (int x = 0; x < input_size_; ++x) {
            const int idx = y * input_size_ + x;
            tensor[0 * area + idx] = row_ptr[x][0] / 255.0f;
            tensor[1 * area + idx] = row_ptr[x][1] / 255.0f;
            tensor[2 * area + idx] = row_ptr[x][2] / 255.0f;
        }
    }
    return {tensor, pad};
}

std::vector<Detection2D> YOLO26ONNXDetector::detect(const cv::Mat& frame_bgr, double conf_thres, int top_k) {
    auto [tensor, pad_info] = preprocess(frame_bgr);
    const std::array<int64_t, 4> input_shape{1, 3, input_size_, input_size_};
    Ort::MemoryInfo mem_info = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Value input_tensor = Ort::Value::CreateTensor<float>(mem_info, tensor.data(), tensor.size(), input_shape.data(), input_shape.size());

    std::vector<const char*> in_names{input_name_.c_str()};
    std::vector<const char*> out_names;
    for (const auto& name : output_names_) out_names.push_back(name.c_str());

    auto outputs = session_.Run(Ort::RunOptions{nullptr}, in_names.data(), &input_tensor, 1, out_names.data(), out_names.size());

    if (outputs.size() == 2) {
        const auto shape0 = outputs[0].GetTensorTypeAndShapeInfo().GetShape();
        const int N = static_cast<int>(shape0[1]);
        const int C = static_cast<int>(shape0[2]);
        const float* ptr0 = outputs[0].GetTensorData<float>();
        const float* ptr1 = outputs[1].GetTensorData<float>();

        Eigen::MatrixXd logits(N, C);
        Eigen::MatrixXd boxes(N, 4);
        for (int i = 0; i < N; ++i) {
            for (int c = 0; c < C; ++c) logits(i, c) = ptr0[i * C + c];
            for (int b = 0; b < 4; ++b) boxes(i, b) = ptr1[i * 4 + b];
        }
        return yolo26_dual_output_postprocess(logits, boxes, frame_bgr.size(), input_size_, pad_info, conf_thres, top_k);
    }

    const auto shape0 = outputs[0].GetTensorTypeAndShapeInfo().GetShape();
    const int ch = static_cast<int>(shape0[1]);
    const int N = static_cast<int>(shape0[2]);
    const float* ptr0 = outputs[0].GetTensorData<float>();

    Eigen::MatrixXd raw(ch, N);
    for (int r = 0; r < ch; ++r) {
        for (int c = 0; c < N; ++c) {
            raw(r, c) = ptr0[r * N + c];
        }
    }
    return yolo26_postprocess(raw, conf_thres, top_k, false);
}
#endif

} // namespace guidance
