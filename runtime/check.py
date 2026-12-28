"""Record a short run of the repository's stock bottle-video benchmark."""
from pathlib import Path

import mlflow
import torch
from bench_video_tracking import run_video_bench

assets = Path("/workspace/tools/models")
mlflow.set_experiment("TEST_Guidance")
with mlflow.start_run(run_name="bottles-onnx"):
    mlflow.log_params(dict(video="bottles.mp4", model="yolo26n.onnx",
                           provider="CPUExecutionProvider", torch=torch.__version__))
    result = run_video_bench(video_path=assets / "bottles.mp4",
                             model_path=assets / "yolo26n.onnx",
                             provider="CPUExecutionProvider", conf_thres=0.25,
                             max_frames=30, save_video=False)
    if result.frames_processed != 30:
        raise RuntimeError("Could not read 30 frames")
    mlflow.log_metrics(dict(frames=result.frames_processed, fps=result.avg_fps,
                            detections=result.total_detections))
    print(result)
