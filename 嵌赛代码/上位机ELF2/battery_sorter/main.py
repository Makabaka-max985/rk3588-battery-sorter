from __future__ import annotations

import sys
from pathlib import Path

# 允许直接运行本文件：
# python3 main.py
# 或在 VS Code 中直接点击运行 main.py
if __package__ in (None, ""):
    project_root = Path(__file__).resolve().parents[1]
    if str(project_root) not in sys.path:
        sys.path.insert(0, str(project_root))

import argparse
from typing import Any

from battery_sorter.yolo_seg import (
    RknnYoloSegDetector,
    default_labels_path,
    default_model_path,
    draw_detections,
)

DEFAULT_CAMERA_ID = 21


def open_camera(camera_id: int, width: int | None, height: int | None) -> Any:
    """打开摄像头。width/height 为 None 时使用系统默认分辨率。"""
    try:
        import cv2
    except ImportError as exc:
        raise RuntimeError("OpenCV is not installed. Install python3-opencv or opencv-python first.") from exc

    cap = cv2.VideoCapture(camera_id)
    if width is not None:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    if height is not None:
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if not cap.isOpened():
        raise RuntimeError(f"Failed to open camera: {camera_id}")
    return cap


def make_detector(args: argparse.Namespace) -> RknnYoloSegDetector | None:
    if args.no_detect:
        return None
    return RknnYoloSegDetector(
        model_path=args.model,
        labels_path=args.labels,
        conf_threshold=args.conf,
        iou_threshold=args.iou,
        draw_masks=not args.no_mask,
    )


def show_camera(
    camera_id: int,
    width: int | None,
    height: int | None,
    model_path: Path,
    labels_path: Path,
    conf_threshold: float,
    iou_threshold: float,
    detect: bool,
    draw_masks: bool,
) -> int:
    """兼容旧调用入口。新代码优先走 run_camera_loop。"""
    args = argparse.Namespace(
        camera=camera_id,
        width=width,
        height=height,
        model=model_path,
        labels=labels_path,
        conf=conf_threshold,
        iou=iou_threshold,
        no_detect=not detect,
        no_mask=not draw_masks,
    )
    return run_camera_loop(args)


def run_camera_loop(args: argparse.Namespace) -> int:
    """摄像头主循环：采集一帧，推理一帧，显示一帧。按 q 退出。"""
    cap = open_camera(args.camera, args.width, args.height)
    import cv2

    detector = make_detector(args)

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                raise RuntimeError("Failed to read camera frame.")

            display = frame
            if detector is not None:
                detections = detector.detect(frame)
                display = draw_detections(frame, detections)
                cv2.putText(
                    display,
                    f"Battery: {len(detections)}",
                    (12, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (0, 255, 255),
                    2,
                    cv2.LINE_AA,
                )

            cv2.imshow("battery-sorter detection", display)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
    finally:
        if detector is not None:
            detector.close()
        cap.release()
        cv2.destroyAllWindows()
    return 0


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Battery sorter RKNN camera detection")
    parser.add_argument("--opencv", action="store_true", help="Use the old OpenCV preview window instead of Qt UI.")
    parser.add_argument("--camera", type=int, default=DEFAULT_CAMERA_ID, help="Camera index. ELF2 USB camera is usually 21.")
    parser.add_argument("--width", type=int, help="Optional camera width.")
    parser.add_argument("--height", type=int, help="Optional camera height.")
    parser.add_argument("--model", type=Path, default=default_model_path(), help="RKNN model path.")
    parser.add_argument("--labels", type=Path, default=default_labels_path(), help="Class label file path.")
    parser.add_argument("--conf", type=float, default=0.60, help="Confidence threshold.")
    parser.add_argument("--iou", type=float, default=0.45, help="NMS IoU threshold.")
    parser.add_argument("--no-detect", action="store_true", help="Only show camera frames without RKNN inference.")
    parser.add_argument("--mask", action="store_true", help="Draw segmentation masks in Qt UI. Slower on embedded boards.")
    parser.add_argument("--no-mask", action="store_true", help="Draw boxes only, without segmentation masks.")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    if args.opencv:
        return run_camera_loop(args)

    # 默认入口给比赛触摸屏使用：运行 main.py 即进入 Qt 全屏界面。
    from battery_sorter import app_ui

    return app_ui.run(argv)


if __name__ == "__main__":
    raise SystemExit(main())
