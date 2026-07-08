from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np

from battery_sorter.yolo_seg import Detection

MAX_GRIPPER_BLOCKED_PIXELS = 120
MIN_CLEAR_SIDE_COUNT = 1
# 多电池靠太近时，抓取点应沿电池长轴前后移动，不能沿短轴横向偏移。
# 沿短轴偏移会让夹取小框偏到电池边缘甚至离开电池，夹爪下落时不再包住电池。
LONG_AXIS_OFFSET_CANDIDATES_PX = (0, 10, -10, 20, -20, 30, -30)
# 兼容旧变量名，避免其它文件仍引用时出错；实际语义已改为长轴偏移。
SHORT_AXIS_OFFSET_CANDIDATES_PX = LONG_AXIS_OFFSET_CANDIDATES_PX


@dataclass(frozen=True)
class GraspPose:
    x_px: float
    y_px: float
    angle_deg: float
    width_px: float
    rect_points: np.ndarray
    original_x_px: float = 0.0
    original_y_px: float = 0.0
    short_axis_x: float = 1.0
    short_axis_y: float = 0.0
    offset_px: float = 0.0
    clear_side_count: int = 0
    blocked_pixels: int = 0
    grasp_allowed: bool = True


@dataclass(frozen=True)
class StableGrasp:
    pose: GraspPose | None
    is_stable: bool
    valid_count: int
    reason: str


@dataclass(frozen=True)
class GraspCandidate:
    detection: Detection
    pose: GraspPose
    clear_side_count: int
    blocked_pixels: int
    center_distance_norm: float
    score: float
    grasp_allowed: bool
    reason: str


def normalize_battery_yaw_for_stm32(angle_deg: float) -> float:
    """将电池短轴方向规整到 STM32 使用的 [0, 180) 度范围。

    compute_grasp_pose() 的角度定义已经满足：竖直电池为 0 度、水平为
    90 度、左上到右下为 135 度。这里仅在协议边界统一周期范围，不改变
    视觉几何方向。
    """
    if not math.isfinite(angle_deg):
        return 0.0
    return float(angle_deg % 180.0)


class GraspStabilizer:
    """抓取位姿稳定判定器。

    视觉检测每一帧都会有轻微抖动，如果目标刚出现就立刻发给 STM32，
    机械臂会跟着错误坐标或瞬时角度动作。这里缓存最近几帧，只在位置、
    角度和夹取宽度都足够稳定时，才把结果标记为可发送。
    """

    def __init__(
        self,
        window_size: int = 5,
        min_valid_count: int = 4,
        max_position_delta_px: float = 8.0,
        max_angle_delta_deg: float = 5.0,
        max_width_delta_px: float = 6.0,
    ) -> None:
        self.window_size = window_size
        self.min_valid_count = min_valid_count
        self.max_position_delta_px = max_position_delta_px
        self.max_angle_delta_deg = max_angle_delta_deg
        self.max_width_delta_px = max_width_delta_px
        self._history: deque[GraspPose | None] = deque(maxlen=window_size)

    def update(self, pose: GraspPose | None) -> StableGrasp:
        """加入最新一帧结果，并返回当前是否稳定。

        这里全部使用像素单位，便于先把视觉算法调准。后续机械臂实际运动时，
        再单独做像素到机械坐标的标定换算。
        """
        self._history.append(pose)
        valid_poses = [item for item in self._history if item is not None]
        valid_count = len(valid_poses)

        if valid_count < self.min_valid_count:
            return StableGrasp(pose, False, valid_count, "有效帧不足")

        x_values = np.array([item.x_px for item in valid_poses], dtype=np.float32)
        y_values = np.array([item.y_px for item in valid_poses], dtype=np.float32)
        width_values = np.array([item.width_px for item in valid_poses], dtype=np.float32)
        angles = [item.angle_deg for item in valid_poses]

        # 位置用最大值减最小值判断抖动范围，直观且方便现场调参。
        position_delta = max(float(np.ptp(x_values)), float(np.ptp(y_values)))
        if position_delta > self.max_position_delta_px:
            return StableGrasp(pose, False, valid_count, "位置抖动")

        width_delta = float(np.ptp(width_values))
        if width_delta > self.max_width_delta_px:
            return StableGrasp(pose, False, valid_count, "宽度抖动")

        # angle 是 0-180 度周期量，179 度和 1 度实际只差 2 度。
        # 直接 max-min 会误判，所以先把角度翻倍映射到圆上求平均方向。
        angle_delta = _angle_span_deg(angles)
        if angle_delta > self.max_angle_delta_deg:
            return StableGrasp(pose, False, valid_count, "角度抖动")

        return StableGrasp(pose, True, valid_count, "稳定")

    def reset(self) -> None:
        self._history.clear()


def compute_grasp_pose(
    detection: Detection,
    fixed_width_px: float = 10.0,
    center_ratio: float = 0.2,
    max_points: int = 3000,
) -> GraspPose | None:
    if detection.mask is None:
        return _box_grasp_pose(detection, fixed_width_px)

    mask = detection.mask.astype(np.uint8)
    x1, y1, x2, y2 = detection.box
    x1 = max(0, x1)
    y1 = max(0, y1)
    x2 = min(mask.shape[1], x2)
    y2 = min(mask.shape[0], y2)
    if x2 <= x1 or y2 <= y1:
        return None

    # 只在当前目标 bbox 内取 mask 点。整张图扫描会浪费 CPU，也可能把相邻目标
    # 的 mask 噪声带进来；局部计算更快，也更贴近当前被选中的电池。
    roi = mask[y1:y2, x1:x2]
    points = np.column_stack(np.nonzero(roi))
    if points.shape[0] < 20:
        return None

    # mask 点很多时做均匀抽样。PCA 和最窄截面统计不需要每个像素都参与，
    # 限制点数可以明显降低 RK3588 上的每帧计算时间。
    if points.shape[0] > max_points:
        sample_index = np.linspace(0, points.shape[0] - 1, max_points).astype(np.int32)
        points = points[sample_index]

    xy_points = points[:, ::-1].astype(np.float32)
    xy_points[:, 0] += x1
    xy_points[:, 1] += y1
    center = xy_points.mean(axis=0)
    long_axis = _long_axis(xy_points, center)
    short_axis = np.array([-long_axis[1], long_axis[0]], dtype=np.float32)

    local = xy_points - center
    u = local @ long_axis
    v = local @ short_axis
    section = _center_section_width(u, v, center_ratio)
    if section is None:
        return None

    v_min, v_max = section
    width_px = float(v_max - v_min)
    if width_px <= 1.0:
        return None

    # 小矩形中心固定在 mask 质心。这样电池不动时，夹取位置不会因为某一帧
    # mask 边缘略有变化，就沿长轴前后跳动。
    grasp_center_px = center
    return _make_grasp_pose(
        grasp_center_px,
        grasp_center_px,
        long_axis,
        short_axis,
        width_px,
        fixed_width_px,
        0.0,
    )


def build_grasp_candidates(
    detections: Sequence[Detection],
    image_shape: tuple[int, int],
    side_clearance_px: float = 42.0,
    finger_depth_px: float = 36.0,
    max_blocked_pixels: int = MAX_GRIPPER_BLOCKED_PIXELS,
) -> list[GraspCandidate]:
    """给每个电池计算抓取可达性，优先找夹爪两侧无遮挡的目标。

    夹爪张合方向按 pose.angle_deg 表示，也就是电池短边方向。对每个目标，
    在短边两侧各生成一条夹爪进入通道；通道里如果被其它电池 mask/bbox
    占用，就认为这一侧会挡住夹爪。

    如果中心截面两侧被挡，候选抓取点沿电池长轴前后偏移，保证夹取小框
    仍横跨电池宽度并包住电池，而不是沿短轴横向偏到电池边缘。
    """
    if not detections:
        return []

    image_h, image_w = image_shape
    center_x = image_w / 2.0
    center_y = image_h / 2.0
    diag2 = max(float(image_w * image_w + image_h * image_h), 1.0)
    candidates: list[GraspCandidate] = []

    for detection in detections:
        base_pose = compute_grasp_pose(detection)
        if base_pose is None:
            continue

        obstacles = _obstacle_mask(detections, image_shape, detection)
        pose, blocked_by_side = _best_offset_pose(
            detection,
            base_pose,
            obstacles,
            side_clearance_px,
            finger_depth_px,
        )
        clear_side_count = sum(1 for value in blocked_by_side if value <= max_blocked_pixels)
        blocked_pixels = int(sum(blocked_by_side))
        dist2 = (pose.x_px - center_x) ** 2 + (pose.y_px - center_y) ** 2
        grasp_allowed = (clear_side_count >= MIN_CLEAR_SIDE_COUNT) and (blocked_pixels <= max_blocked_pixels)
        score = _candidate_numeric_score(clear_side_count, blocked_pixels, detection.score, float(dist2 / diag2))
        reason = "允许抓取" if grasp_allowed else "夹爪空间不足"
        pose = _replace_pose_metadata(pose, clear_side_count, blocked_pixels, grasp_allowed)
        candidates.append(
            GraspCandidate(
                detection=detection,
                pose=pose,
                clear_side_count=clear_side_count,
                blocked_pixels=blocked_pixels,
                center_distance_norm=float(dist2 / diag2),
                score=score,
                grasp_allowed=grasp_allowed,
                reason=reason,
            )
        )

    return candidates


def _box_grasp_pose(detection: Detection, fixed_width_px: float) -> GraspPose | None:
    x1, y1, x2, y2 = detection.box
    width = float(max(0, x2 - x1))
    height = float(max(0, y2 - y1))
    if width <= 1.0 or height <= 1.0:
        return None

    center = np.array([(x1 + x2) / 2.0, (y1 + y2) / 2.0], dtype=np.float32)
    if width <= height:
        short_axis = np.array([1.0, 0.0], dtype=np.float32)
        long_axis = np.array([0.0, 1.0], dtype=np.float32)
        narrow_width = width
    else:
        short_axis = np.array([0.0, 1.0], dtype=np.float32)
        long_axis = np.array([1.0, 0.0], dtype=np.float32)
        narrow_width = height

    return _make_grasp_pose(center, center, long_axis, short_axis, narrow_width, fixed_width_px, 0.0)


def _make_grasp_pose(
    grasp_center_px: np.ndarray,
    original_center_px: np.ndarray,
    long_axis: np.ndarray,
    short_axis: np.ndarray,
    width_px: float,
    fixed_width_px: float,
    offset_px: float,
) -> GraspPose:
    half_len = width_px / 2.0
    half_thick = fixed_width_px / 2.0
    rect_points = np.array(
        [
            grasp_center_px - short_axis * half_len - long_axis * half_thick,
            grasp_center_px + short_axis * half_len - long_axis * half_thick,
            grasp_center_px + short_axis * half_len + long_axis * half_thick,
            grasp_center_px - short_axis * half_len + long_axis * half_thick,
        ],
        dtype=np.float32,
    )
    angle_deg = math.degrees(math.atan2(short_axis[1], short_axis[0])) % 180.0
    return GraspPose(
        x_px=float(grasp_center_px[0]),
        y_px=float(grasp_center_px[1]),
        angle_deg=angle_deg,
        width_px=width_px,
        rect_points=rect_points,
        original_x_px=float(original_center_px[0]),
        original_y_px=float(original_center_px[1]),
        short_axis_x=float(short_axis[0]),
        short_axis_y=float(short_axis[1]),
        offset_px=float(offset_px),
    )


def _replace_pose_metadata(
    pose: GraspPose,
    clear_side_count: int,
    blocked_pixels: int,
    grasp_allowed: bool,
) -> GraspPose:
    return GraspPose(
        pose.x_px,
        pose.y_px,
        pose.angle_deg,
        pose.width_px,
        pose.rect_points,
        pose.original_x_px,
        pose.original_y_px,
        pose.short_axis_x,
        pose.short_axis_y,
        pose.offset_px,
        clear_side_count,
        blocked_pixels,
        grasp_allowed,
    )


def _best_offset_pose(
    detection: Detection,
    base_pose: GraspPose,
    obstacles: np.ndarray,
    side_clearance_px: float,
    finger_depth_px: float,
) -> tuple[GraspPose, list[int]]:
    short_axis = np.array([base_pose.short_axis_x, base_pose.short_axis_y], dtype=np.float32)
    norm = float(np.linalg.norm(short_axis))
    if norm <= 1e-6:
        short_axis = np.array([1.0, 0.0], dtype=np.float32)
    else:
        short_axis /= norm

    # long_axis 是电池长边方向。多电池相邻时，夹取位置只能沿长边前后移动；
    # 不能沿 short_axis 横向移动，否则小框会跑到电池边缘，夹爪不再包住电池。
    long_axis = np.array([-short_axis[1], short_axis[0]], dtype=np.float32)
    original_center = np.array([base_pose.original_x_px, base_pose.original_y_px], dtype=np.float32)
    best_pose = base_pose
    best_blocked = [
        _side_blocked_pixels(obstacles, base_pose, -1.0, side_clearance_px, finger_depth_px),
        _side_blocked_pixels(obstacles, base_pose, 1.0, side_clearance_px, finger_depth_px),
    ]
    best_key = (sum(best_blocked), abs(base_pose.offset_px))

    for offset_px in LONG_AXIS_OFFSET_CANDIDATES_PX:
        # 关键修改：沿电池长边偏移抓取截面，而不是沿短边横向偏移。
        center = original_center + long_axis * float(offset_px)
        if not _point_near_detection_mask(detection, center, radius_px=8):
            continue

        pose = _make_grasp_pose(
            center,
            original_center,
            long_axis,
            short_axis,
            base_pose.width_px,
            10.0,
            float(offset_px),
        )
        blocked = [
            _side_blocked_pixels(obstacles, pose, -1.0, side_clearance_px, finger_depth_px),
            _side_blocked_pixels(obstacles, pose, 1.0, side_clearance_px, finger_depth_px),
        ]
        key = (sum(blocked), abs(offset_px))
        if key < best_key:
            best_key = key
            best_pose = pose
            best_blocked = blocked

    return best_pose, best_blocked


def _point_near_detection_mask(detection: Detection, center: np.ndarray, radius_px: int) -> bool:
    x = int(round(float(center[0])))
    y = int(round(float(center[1])))
    if detection.mask is None:
        x1, y1, x2, y2 = detection.box
        return x1 <= x <= x2 and y1 <= y <= y2

    mask = detection.mask.astype(bool)
    if y < 0 or y >= mask.shape[0] or x < 0 or x >= mask.shape[1]:
        return False
    y1 = max(0, y - radius_px)
    y2 = min(mask.shape[0], y + radius_px + 1)
    x1 = max(0, x - radius_px)
    x2 = min(mask.shape[1], x + radius_px + 1)
    return bool(np.any(mask[y1:y2, x1:x2]))


def _candidate_numeric_score(
    clear_side_count: int,
    blocked_pixels: int,
    confidence: float,
    center_distance_norm: float,
) -> float:
    return (
        float(clear_side_count) * 2.0
        - float(blocked_pixels) / max(float(MAX_GRIPPER_BLOCKED_PIXELS), 1.0)
        + float(confidence)
        - float(center_distance_norm)
    )


def _obstacle_mask(
    detections: Sequence[Detection],
    image_shape: tuple[int, int],
    ignored: Detection,
) -> np.ndarray:
    image_h, image_w = image_shape
    mask = np.zeros((image_h, image_w), dtype=bool)
    for detection in detections:
        if detection is ignored:
            continue

        if detection.mask is not None and detection.mask.shape[:2] == mask.shape:
            mask |= detection.mask.astype(bool)
            continue

        x1, y1, x2, y2 = detection.box
        x1 = max(0, min(image_w, x1))
        y1 = max(0, min(image_h, y1))
        x2 = max(0, min(image_w, x2))
        y2 = max(0, min(image_h, y2))
        if x2 > x1 and y2 > y1:
            mask[y1:y2, x1:x2] = True
    return mask


def _side_blocked_pixels(
    obstacles: np.ndarray,
    pose: GraspPose,
    side: float,
    side_clearance_px: float,
    finger_depth_px: float,
) -> int:
    polygon = _side_clearance_polygon(pose, side, side_clearance_px, finger_depth_px)
    corridor = np.zeros_like(obstacles, dtype=np.uint8)
    try:
        import cv2

        cv2.fillConvexPoly(corridor, np.round(polygon).astype(np.int32), 1)
    except ImportError:
        x_min = max(0, int(np.floor(np.min(polygon[:, 0]))))
        x_max = min(obstacles.shape[1], int(np.ceil(np.max(polygon[:, 0]))))
        y_min = max(0, int(np.floor(np.min(polygon[:, 1]))))
        y_max = min(obstacles.shape[0], int(np.ceil(np.max(polygon[:, 1]))))
        corridor[y_min:y_max, x_min:x_max] = 1

    return int(np.count_nonzero(obstacles & corridor.astype(bool)))


def _side_clearance_polygon(
    pose: GraspPose,
    side: float,
    side_clearance_px: float,
    finger_depth_px: float,
) -> np.ndarray:
    angle = math.radians(pose.angle_deg)
    short_axis = np.array([math.cos(angle), math.sin(angle)], dtype=np.float32)
    long_axis = np.array([-short_axis[1], short_axis[0]], dtype=np.float32)
    center = np.array([pose.x_px, pose.y_px], dtype=np.float32)

    inner = max(pose.width_px / 2.0 + 2.0, 2.0)
    outer = inner + max(side_clearance_px, 1.0)
    half_depth = max(finger_depth_px / 2.0, 2.0)
    inner_center = center + short_axis * float(side) * inner
    outer_center = center + short_axis * float(side) * outer
    return np.array(
        [
            inner_center - long_axis * half_depth,
            outer_center - long_axis * half_depth,
            outer_center + long_axis * half_depth,
            inner_center + long_axis * half_depth,
        ],
        dtype=np.float32,
    )


def _long_axis(points: np.ndarray, center: np.ndarray) -> np.ndarray:
    centered = points - center
    covariance = centered.T @ centered / max(points.shape[0] - 1, 1)
    values, vectors = np.linalg.eigh(covariance)
    axis = vectors[:, int(np.argmax(values))].astype(np.float32)
    norm = float(np.linalg.norm(axis))
    if norm <= 1e-6:
        return np.array([1.0, 0.0], dtype=np.float32)
    return axis / norm


def _center_section_width(
    u: np.ndarray,
    v: np.ndarray,
    center_ratio: float,
) -> tuple[float, float] | None:
    """估计电池中心位置的短轴宽度。

    旧算法会在中间区域寻找最窄切片，适合找可乐瓶腰部，但对电池这种边缘
    mask 会抖动的目标，最窄切片容易沿长轴来回跳。这里改为只看中心附近
    的一小段窗口：位置固定在质心，宽度用附近像素估计。
    """
    u_min = float(np.min(u))
    u_max = float(np.max(u))
    span = u_max - u_min
    if span <= 1.0:
        return None

    center_ratio = min(max(center_ratio, 0.05), 1.0)
    mid = (u_min + u_max) / 2.0
    half = span * center_ratio / 2.0
    left = mid - half
    right = mid + half
    selected = (u >= left) & (u <= right)
    if int(np.count_nonzero(selected)) < max(8, int(u.size * 0.005)):
        return None

    section_v = v[selected]
    v_min = float(np.percentile(section_v, 5))
    v_max = float(np.percentile(section_v, 95))
    if v_max - v_min <= 1.0:
        return None
    return v_min, v_max


def _angle_span_deg(angles: list[float]) -> float:
    if not angles:
        return 0.0

    radians = np.deg2rad(np.asarray(angles, dtype=np.float32) * 2.0)
    mean = math.atan2(float(np.mean(np.sin(radians))), float(np.mean(np.cos(radians))))
    mean_deg = (math.degrees(mean) / 2.0) % 180.0
    return max(_angle_distance_deg(angle, mean_deg) for angle in angles)


def _angle_distance_deg(a: float, b: float) -> float:
    diff = abs((a - b) % 180.0)
    return min(diff, 180.0 - diff)
