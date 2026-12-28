#include "module1_yolo26.hpp"
#include "simulator_6dof.hpp"
#include <chrono>
#include <filesystem>
#include <iostream>

int main() {
#ifndef HAS_ONNXRUNTIME
    std::cerr << "Build with -DUSE_ONNXRUNTIME=ON!\n";
    return 1;
#else
    using namespace guidance;

    const std::string model_path = "../../tools/models/yolo26n.onnx";
    if (!std::filesystem::exists(model_path)) {
        std::cerr << "Model file not found at: " << model_path << "\n";
        return 1;
    }

    YOLO26ONNXDetector detector(model_path, 640);

    SyntheticWorldRenderer renderer(640, 480);
    auto [frame, gt_dets, _] = renderer.render_and_detect(
        {0.0, 0.0, 15.0}, Eigen::Matrix3d::Identity(), {25.0, 2.0, 16.0}
    );

    // Warmup
    auto warmup = detector.detect(frame, 0.25);

    const auto t0 = std::chrono::steady_clock::now();
    const auto detections = detector.detect(frame, 0.25);
    const auto t1 = std::chrono::steady_clock::now();
    const double infer_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    std::cout << "[C++20 YOLO26 ONNX Inference]\n";
    std::cout << "Inference Time : " << infer_ms << " ms (" << (1000.0 / infer_ms) << " FPS)\n";
    std::cout << "Detections     : " << detections.size() << "\n";
    for (const auto& d : detections) {
        std::cout << "  - class=" << d.class_id << " score=" << d.score
                  << " box=[" << d.cx << ", " << d.cy << ", " << d.w << ", " << d.h << "]\n";
    }
    return 0;
#endif
}
