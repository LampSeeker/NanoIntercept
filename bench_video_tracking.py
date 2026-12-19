"""End-to-end real-video benchmark: YOLO26 ONNX -> OC-SORT+MaskedGMC -> InEKF -> 3D PNG."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
from time import perf_counter
from typing import Optional, Set

import cv2
import numpy as np

from guidance_pipeline import AutonomousGuidancePipeline, YOLO26ONNXDetector


@dataclass
class VideoBenchSummary:
    frames_processed: int
    avg_fps: float
    total_detections: int
    unique_track_ids: Set[int]
    output_video: Optional[Path]


def run_video_bench(
    video_path: Path,
    model_path: Path,
    provider: str = "CPUExecutionProvider",
    conf_thres: float = 0.25,
    max_frames: Optional[int] = None,
    save_video: bool = True,
    output_path: Optional[Path] = None,
) -> VideoBenchSummary:
    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        raise FileNotFoundError(f"Could not open video: {video_path}")

    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    dt = 1.0 / max(fps, 1.0)
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

    detector = YOLO26ONNXDetector(model_path=model_path, provider=provider)
    pipeline = AutonomousGuidancePipeline(
        fx=float(max(width, height)),
        fy=float(max(width, height)),
        cx=width * 0.5,
        cy=height * 0.5,
        target_real_width=0.10,
        conf_thres=conf_thres,
        use_gmc=True,
    )

    writer = None
    out_video: Optional[Path] = None
    if save_video:
        out_video = output_path or (Path(__file__).resolve().parent / "output" / f"{video_path.stem}_tracked.mp4")
        out_video.parent.mkdir(parents=True, exist_ok=True)
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(str(out_video), fourcc, fps, (width, height))

    frames_processed = 0
    total_detections = 0
    unique_ids: Set[int] = set()
    t0 = perf_counter()

    # Assume stationary observer looking forward (+X) to produce virtual 3D pursuit cues
    self_pos = np.array([0.0, 0.0, 0.0], dtype=np.float64)
    self_vel = np.array([5.0, 0.0, 0.0], dtype=np.float64)
    self_rot = np.eye(3, dtype=np.float64)

    while True:
        if max_frames is not None and frames_processed >= max_frames:
            break
        ok, frame = cap.read()
        if not ok:
            break

        dets = detector.detect(frame, conf_thres=conf_thres)
        total_detections += len(dets)

        out = pipeline.step_from_detections(
            detections=dets,
            self_pos=self_pos,
            self_vel=self_vel,
            self_rot=self_rot,
            frame_bgr=frame,
            dt=dt,
        )

        for trk in out.tracks:
            unique_ids.add(int(trk[4]))

        if writer is not None:
            vis = frame.copy()
            for trk in out.tracks:
                cx, cy, bw, bh, tid, score, _ = trk
                x1, y1 = int(cx - bw * 0.5), int(cy - bh * 0.5)
                x2, y2 = int(cx + bw * 0.5), int(cy + bh * 0.5)
                is_locked = out.target_track_id == int(tid)
                col = (50, 255, 100) if is_locked else (255, 190, 50)
                cv2.rectangle(vis, (x1, y1), (x2, y2), col, 2)
                cv2.putText(vis, f"ID:{int(tid)} {score:.2f}", (x1, max(16, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
            if out.target_future_pos is not None:
                rng_m = float(np.linalg.norm(out.target_future_pos - self_pos))
                cv2.putText(
                    vis,
                    f"Locked ID:{out.target_track_id} | EstRange:{rng_m:.2f}m | T_des:{out.thrust_des:.2f}N",
                    (12, 26),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (50, 255, 100),
                    2,
                )
            writer.write(vis)

        frames_processed += 1

    elapsed = max(perf_counter() - t0, 1e-6)
    cap.release()
    if writer is not None:
        writer.release()

    return VideoBenchSummary(
        frames_processed=frames_processed,
        avg_fps=frames_processed / elapsed,
        total_detections=total_detections,
        unique_track_ids=unique_ids,
        output_video=out_video,
    )


def main() -> None:
    repo_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description="Run YOLO26 ONNX + OC-SORT + InEKF + 3D Guidance on video.")
    parser.add_argument("--video", type=Path, default=repo_root / "tools" / "models" / "bottles.mp4")
    parser.add_argument("--model", type=Path, default=repo_root / "tools" / "models" / "yolo26n.onnx")
    parser.add_argument("--provider", default="CPUExecutionProvider")
    parser.add_argument("--conf", type=float, default=0.25)
    parser.add_argument("--max-frames", type=int, default=None)
    parser.add_argument("--no-video", action="store_true")
    args = parser.parse_args()

    res = run_video_bench(
        video_path=args.video,
        model_path=args.model,
        provider=args.provider,
        conf_thres=args.conf,
        max_frames=args.max_frames,
        save_video=not args.no_video,
    )
    print(
        f"Processed {res.frames_processed} frames at {res.avg_fps:.2f} FPS | "
        f"detections={res.total_detections} | unique_tracks={sorted(res.unique_track_ids)} | "
        f"output={res.output_video}"
    )


if __name__ == "__main__":
    main()
