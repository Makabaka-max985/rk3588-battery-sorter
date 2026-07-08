from __future__ import annotations

from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np


MODEL_SIZE = 640
MASK_ALPHA = 0.35
MAX_NMS_CANDIDATES = 120
BOX_COLORS = (
    (50, 180, 255),
    (80, 220, 120),
    (255, 130, 80),
    (220, 80, 220),
    (120, 180, 255),
)


@dataclass(frozen=True)
class Detection:
    class_id: int
    label: str
    score: float
    box: tuple[int, int, int, int]
    mask: np.ndarray | None = None


@dataclass(frozen=True)
class DetectionResult:
    frame_id: int
    frame: np.ndarray
    detections: list[Detection]


def default_model_path() -> Path:
    return Path(__file__).resolve().parents[1] / "models" / "11s609.rknn"


def default_labels_path() -> Path:
    return Path(__file__).resolve().parents[1] / "models" / "classes.txt"


def load_labels(path: str | Path) -> list[str]:
    return [
        line.strip()
        for line in Path(path).read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]


def letterbox(
    image: np.ndarray,
    size: int = MODEL_SIZE,
    pad_color: tuple[int, int, int] = (114, 114, 114),
) -> np.ndarray:
    """等比例缩放到模型输入尺寸，空白区域补灰边，避免画面被拉伸。"""
    import cv2

    height, width = image.shape[:2]
    scale = min(size / width, size / height)
    resized_width = int(round(width * scale))
    resized_height = int(round(height * scale))
    resized = cv2.resize(image, (resized_width, resized_height), interpolation=cv2.INTER_LINEAR)

    pad_x = (size - resized_width) / 2
    pad_y = (size - resized_height) / 2
    top = int(round(pad_y - 0.1))
    bottom = int(round(pad_y + 0.1))
    left = int(round(pad_x - 0.1))
    right = int(round(pad_x + 0.1))
    padded = cv2.copyMakeBorder(
        resized,
        top,
        bottom,
        left,
        right,
        cv2.BORDER_CONSTANT,
        value=pad_color,
    )
    return padded


def postprocess_yolo_seg(
    outputs: Sequence[np.ndarray],
    image_shape: tuple[int, int],
    labels: Sequence[str],
    conf_threshold: float = 0.25,
    iou_threshold: float = 0.45,
    input_size: int = MODEL_SIZE,
    draw_masks: bool = True,
    max_candidates: int = MAX_NMS_CANDIDATES,
) -> list[Detection]:
    if not outputs:
        return []

    # RKNN 输出为 (1, 39, 8400)，转成每行一个候选框：(8400, 39)。
    pred = np.asarray(outputs[0])
    if pred.ndim == 3:
        pred = pred[0]
    if pred.shape[0] < pred.shape[1]:
        pred = pred.T

    proto = np.asarray(outputs[1])[0] if len(outputs) > 1 else None
    mask_dim = int(proto.shape[0]) if proto is not None and proto.ndim == 3 else 0
    class_count = pred.shape[1] - 4 - mask_dim
    if class_count <= 0:
        raise ValueError(f"Invalid YOLO-Seg output shape: {pred.shape}")

    # 39 = 4个框参数 + 类别数 + 32个mask系数。类别数由输出维度自动推断。
    boxes_xywh = pred[:, :4]
    class_scores = pred[:, 4 : 4 + class_count]
    mask_coeffs = pred[:, 4 + class_count :] if mask_dim else None

    class_ids = np.argmax(class_scores, axis=1)
    scores = class_scores[np.arange(class_scores.shape[0]), class_ids]
    keep = scores >= conf_threshold
    if not np.any(keep):
        return []

    boxes_xywh = boxes_xywh[keep]
    class_ids = class_ids[keep]
    scores = scores[keep]
    mask_coeffs = mask_coeffs[keep] if mask_coeffs is not None else None

    # 嵌入式板端 NMS 最怕候选框太多。先保留最高分的一小批，检测效果基本不变，速度更稳。
    if scores.size > max_candidates:
        top = np.argpartition(scores, -max_candidates)[-max_candidates:]
        boxes_xywh = boxes_xywh[top]
        class_ids = class_ids[top]
        scores = scores[top]
        mask_coeffs = mask_coeffs[top] if mask_coeffs is not None else None

    image_height, image_width = image_shape
    scale = min(input_size / image_width, input_size / image_height)
    pad_x = (input_size - image_width * scale) / 2
    pad_y = (input_size - image_height * scale) / 2

    boxes = _xywh_to_xyxy(boxes_xywh, image_width, image_height, scale, pad_x, pad_y)
    selected = _nms(boxes, scores, iou_threshold)

    detections: list[Detection] = []
    for index in selected:
        class_id = int(class_ids[index])
        label = labels[class_id] if class_id < len(labels) else f"class_{class_id}"
        mask = (
            _build_mask(
                mask_coeffs[index],
                proto,
                boxes[index],
                image_width,
                image_height,
                scale,
                pad_x,
                pad_y,
                input_size,
            )
            if draw_masks and proto is not None and mask_coeffs is not None
            else None
        )
        detections.append(
            Detection(
                class_id=class_id,
                label=label,
                score=float(scores[index]),
                box=tuple(int(v) for v in boxes[index]),
                mask=mask,
            )
        )
    return detections


def draw_detections(
    image: np.ndarray,
    detections: Sequence[Detection],
    show_masks: bool = True,
) -> np.ndarray:
    import cv2

    result = image.copy()

    for detection in detections:
        color = BOX_COLORS[detection.class_id % len(BOX_COLORS)]
        # 夹取计算需要 mask 数据，但比赛运行时不一定要把整张 mask 叠到画面上。
        # show_masks=False 时仍然保留 bbox 和文字，减少每帧绘制开销。
        if show_masks and detection.mask is not None:
            mask = detection.mask.astype(bool)
            overlay = result.copy()
            overlay[mask] = color
            result = cv2.addWeighted(overlay, MASK_ALPHA, result, 1 - MASK_ALPHA, 0)

        x1, y1, x2, y2 = detection.box
        cv2.rectangle(result, (x1, y1), (x2, y2), color, 2)
        text = f"{detection.label} {detection.score:.2f}"
        text_size, baseline = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
        text_y = max(y1, text_size[1] + baseline + 4)
        cv2.rectangle(
            result,
            (x1, text_y - text_size[1] - baseline - 4),
            (x1 + text_size[0] + 6, text_y + baseline - 2),
            color,
            -1,
        )
        cv2.putText(
            result,
            text,
            (x1 + 3, text_y - 4),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 0, 0),
            2,
            cv2.LINE_AA,
        )
    return result


class RknnYoloSegDetector:
    def __init__(
        self,
        model_path: str | Path,
        labels_path: str | Path,
        conf_threshold: float = 0.25,
        iou_threshold: float = 0.45,
        draw_masks: bool = True,
        core_id: int | None = None,
    ) -> None:
        self.model_path = Path(model_path)
        self.labels = load_labels(labels_path)
        self.conf_threshold = conf_threshold
        self.iou_threshold = iou_threshold
        self.draw_masks = draw_masks
        self.core_id = core_id
        self._rknn = self._load_runtime()

    def detect(self, frame: np.ndarray) -> list[Detection]:
        import cv2

        input_image = letterbox(frame, MODEL_SIZE)
        input_image = cv2.cvtColor(input_image, cv2.COLOR_BGR2RGB)

        # RKNNLite 静态模型需要 NHWC 四维输入：(1, 640, 640, 3)。
        input_image = np.expand_dims(input_image, axis=0)
        outputs = self._rknn.inference(inputs=[input_image])
        return postprocess_yolo_seg(
            outputs,
            image_shape=frame.shape[:2],
            labels=self.labels,
            conf_threshold=self.conf_threshold,
            iou_threshold=self.iou_threshold,
            draw_masks=self.draw_masks,
        )

    def close(self) -> None:
        if self._rknn is not None:
            self._rknn.release()
            self._rknn = None

    def _load_runtime(self):
        try:
            from rknnlite.api import RKNNLite
        except ImportError as exc:
            raise RuntimeError(
                "RKNNLite is not installed. Run this on the RK3588 board with rknn-toolkit-lite2 installed."
            ) from exc

        rknn = RKNNLite()
        ret = rknn.load_rknn(str(self.model_path))
        if ret != 0:
            raise RuntimeError(f"load_rknn failed: {ret}")
        ret = self._init_runtime(rknn, RKNNLite, self.core_id)
        if ret != 0:
            raise RuntimeError(f"init_runtime failed: {ret}")
        return rknn

    @staticmethod
    def _init_runtime(rknn, rknn_lite_cls, core_id: int | None = None) -> int:
        core_mask = RknnYoloSegDetector._core_mask(rknn_lite_cls, core_id)
        if core_mask is None:
            return rknn.init_runtime()

        try:
            return rknn.init_runtime(core_mask=core_mask)
        except TypeError:
            return rknn.init_runtime()

    @staticmethod
    def _core_mask(rknn_lite_cls, core_id: int | None):
        if core_id is None:
            return getattr(rknn_lite_cls, "NPU_CORE_0_1_2", None)
        return getattr(rknn_lite_cls, f"NPU_CORE_{core_id}", None)


class RknnYoloSegPool:
    def __init__(
        self,
        model_path: str | Path,
        labels_path: str | Path,
        conf_threshold: float = 0.25,
        iou_threshold: float = 0.45,
        draw_masks: bool = True,
        workers: int = 3,
    ) -> None:
        self.detectors = [
            RknnYoloSegDetector(
                model_path,
                labels_path,
                conf_threshold,
                iou_threshold,
                draw_masks,
                core_id=i % 3,
            )
            for i in range(workers)
        ]
        self.executor = ThreadPoolExecutor(max_workers=workers)
        self.pending: list[Future[DetectionResult] | None] = [None] * workers

    def submit(self, frame_id: int, frame: np.ndarray) -> bool:
        slot = frame_id % len(self.detectors)
        if self.pending[slot] is not None:
            return False

        self.pending[slot] = self.executor.submit(
            _detect_frame,
            self.detectors[slot],
            frame_id,
            frame.copy(),
        )
        return True

    def collect(self) -> list[DetectionResult]:
        results: list[DetectionResult] = []
        for index, future in enumerate(self.pending):
            if future is not None and future.done():
                self.pending[index] = None
                results.append(future.result())
        return results

    def close(self) -> None:
        self.executor.shutdown(wait=True, cancel_futures=True)
        for detector in self.detectors:
            detector.close()


def _detect_frame(detector: RknnYoloSegDetector, frame_id: int, frame: np.ndarray) -> DetectionResult:
    return DetectionResult(frame_id=frame_id, frame=frame, detections=detector.detect(frame))


def _xywh_to_xyxy(
    boxes_xywh: np.ndarray,
    image_width: int,
    image_height: int,
    scale: float,
    pad_x: float,
    pad_y: float,
) -> np.ndarray:
    boxes = np.empty((boxes_xywh.shape[0], 4), dtype=np.float32)
    boxes[:, 0] = (boxes_xywh[:, 0] - boxes_xywh[:, 2] / 2 - pad_x) / scale
    boxes[:, 1] = (boxes_xywh[:, 1] - boxes_xywh[:, 3] / 2 - pad_y) / scale
    boxes[:, 2] = (boxes_xywh[:, 0] + boxes_xywh[:, 2] / 2 - pad_x) / scale
    boxes[:, 3] = (boxes_xywh[:, 1] + boxes_xywh[:, 3] / 2 - pad_y) / scale
    boxes[:, [0, 2]] = np.clip(boxes[:, [0, 2]], 0, image_width - 1)
    boxes[:, [1, 3]] = np.clip(boxes[:, [1, 3]], 0, image_height - 1)
    return boxes


def _nms(boxes: np.ndarray, scores: np.ndarray, iou_threshold: float) -> list[int]:
    if boxes.size == 0:
        return []

    x1, y1, x2, y2 = boxes.T
    areas = np.maximum(0, x2 - x1) * np.maximum(0, y2 - y1)
    order = scores.argsort()[::-1]
    selected: list[int] = []

    while order.size > 0:
        current = int(order[0])
        selected.append(current)
        if order.size == 1:
            break

        rest = order[1:]
        xx1 = np.maximum(x1[current], x1[rest])
        yy1 = np.maximum(y1[current], y1[rest])
        xx2 = np.minimum(x2[current], x2[rest])
        yy2 = np.minimum(y2[current], y2[rest])
        intersection = np.maximum(0, xx2 - xx1) * np.maximum(0, yy2 - yy1)
        union = areas[current] + areas[rest] - intersection
        iou = intersection / np.maximum(union, 1e-6)
        order = rest[iou <= iou_threshold]
    return selected


def _build_mask(
    coeffs: np.ndarray,
    proto: np.ndarray,
    box: np.ndarray,
    image_width: int,
    image_height: int,
    scale: float,
    pad_x: float,
    pad_y: float,
    input_size: int,
) -> np.ndarray:
    import cv2

    # YOLO-Seg 的 mask = prototype 与每个框的 mask 系数线性组合。
    proto_h, proto_w = proto.shape[1:]
    mask = coeffs @ proto.reshape(proto.shape[0], -1)
    mask = 1 / (1 + np.exp(-mask))
    mask = mask.reshape(proto_h, proto_w)

    x1_box, y1_box, x2_box, y2_box = [int(v) for v in box]
    x1_box = max(0, min(image_width - 1, x1_box))
    y1_box = max(0, min(image_height - 1, y1_box))
    x2_box = max(0, min(image_width, x2_box))
    y2_box = max(0, min(image_height, y2_box))

    crop = np.zeros((image_height, image_width), dtype=bool)
    box_width = x2_box - x1_box
    box_height = y2_box - y1_box
    if box_width <= 0 or box_height <= 0:
        return crop

    proto_scale_x = proto_w / input_size
    proto_scale_y = proto_h / input_size
    px1 = int(np.floor((x1_box * scale + pad_x) * proto_scale_x))
    py1 = int(np.floor((y1_box * scale + pad_y) * proto_scale_y))
    px2 = int(np.ceil((x2_box * scale + pad_x) * proto_scale_x))
    py2 = int(np.ceil((y2_box * scale + pad_y) * proto_scale_y))
    px1 = max(0, min(proto_w - 1, px1))
    py1 = max(0, min(proto_h - 1, py1))
    px2 = max(px1 + 1, min(proto_w, px2))
    py2 = max(py1 + 1, min(proto_h, py2))

    mask_roi = mask[py1:py2, px1:px2]
    mask_roi = cv2.resize(mask_roi, (box_width, box_height), interpolation=cv2.INTER_LINEAR)
    crop[y1_box:y2_box, x1_box:x2_box] = mask_roi > 0.5
    return crop
