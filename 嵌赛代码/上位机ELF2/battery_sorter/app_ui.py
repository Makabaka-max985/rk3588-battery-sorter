from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import time
from pathlib import Path
from typing import Sequence

import numpy as np

from battery_sorter.grasp import (
    GraspCandidate,
    GraspPose,
    GraspStabilizer,
    StableGrasp,
    build_grasp_candidates,
)
from battery_sorter.lower_controller import (
    CMD_ALIGN_MOVE,
    CMD_ALIGN_VEL,
    CMD_CALIB_MOVE,
    CMD_CALIB_START,
    CMD_CALIB_Z_TOGGLE,
    CMD_PICK_SEQUENCE,
    ControllerConfig,
    LowerController,
    OBJ_TYPE_AA,
    OBJ_TYPE_AAA,
    OBJ_TYPE_9V,
    OBJ_TYPE_LI,
)
from battery_sorter.main import DEFAULT_CAMERA_ID, open_camera
from battery_sorter.yolo_seg import (
    Detection,
    RknnYoloSegPool,
    default_labels_path,
    default_model_path,
    draw_detections,
)

TYPE_LABEL_TO_CODE = {
    "aa": OBJ_TYPE_AA,
    "aaa": OBJ_TYPE_AAA,
    "9v": OBJ_TYPE_9V,
    "li": OBJ_TYPE_LI,
    "aa_battery": OBJ_TYPE_AA,
    "aaa_battery": OBJ_TYPE_AAA,
    "9v_battery": OBJ_TYPE_9V,
    "li_battery": OBJ_TYPE_LI,
}

# 检测有效区域，使用相对画面宽高的 0.0~1.0 比例，便于现场直接调整。
DETECTION_ROI_LEFT_RATIO = 0.0
DETECTION_ROI_TOP_RATIO = 0.0
DETECTION_ROI_RIGHT_RATIO = 0.75
DETECTION_ROI_BOTTOM_RATIO = 1.0
DETECTION_ROI_SHOW = True

ALIGN_ENABLED = True
# 追踪策略：全程使用 ALIGN_VEL 连续速度闭环，进入中心死区后再停下并执行夹爪固定偏移。
# 不再在 30px 内切换成低速 ALIGN_MOVE 微步修正，避免“越靠近越慢”和 RUN 状态假卡住。
ALIGN_COARSE_DEADBAND_PX = 45.0
ALIGN_FINE_DEADBAND_PX = 9.0
ALIGN_CENTER_DEADBAND_PX = ALIGN_FINE_DEADBAND_PX
ALIGN_CENTER_STABLE_FRAMES = 2
ALIGN_CENTER_FORCE_FRAMES = 6  # 近中心但位姿轻微抖动时，最多等待这些帧后继续，防止 RUN 卡住。
ALIGN_VEL_KP_X = 90.0
ALIGN_VEL_KP_Y = 90.0
ALIGN_X_SIGN = -1
ALIGN_Y_SIGN = -1
ALIGN_ERROR_FILTER_ALPHA = 0.55
ALIGN_MIN_VEL_HZ = 900
ALIGN_NEAR_MIN_VEL_HZ = 450
ALIGN_MAX_VEL_HZ = 18000
ALIGN_SEND_INTERVAL_S = 0.03
# 下面这些常量仅保留给手动标定/兼容旧状态，自动追踪不再用低速微步精调。
ALIGN_FINE_STEPS_PER_PX_X = 80
ALIGN_FINE_STEPS_PER_PX_Y = 80
ALIGN_FINE_MIN_STEPS = 80
ALIGN_FINE_MAX_STEPS = 800
ALIGN_FINE_STEP_HZ = 5000

TARGET_LOCK_KEEP_DISTANCE_PX = 80.0
TARGET_LOCK_SWITCH_DISTANCE_PX = 120.0
TARGET_LOCK_SWITCH_SCORE_MARGIN = 0.25
TARGET_LOCK_LOST_MAX_FRAMES = 8

OFFSET_FINE_STEP = 500
OFFSET_COARSE_STEP = 10000

# 标定保存方向：
# 标定时累计位移 = 手动把夹爪真实落点移动到屏幕中心的位移。
# 自动抓取 offset = 把屏幕中心的电池移动到夹爪真实落点的位移。
# 两者方向相反，所以默认取反保存。若现场只某一轴方向不对，只改对应符号。
CALIB_SAVE_X_SIGN = -1
CALIB_SAVE_Y_SIGN = -1

CALIBRATION_FILE = Path(__file__).resolve().with_name("calibration.json")

# 固定偏移：视觉居中后直接移动到夹爪落点，现场按夹爪和摄像头相对位置调。
DEFAULT_PICK_OFFSET_X_STEPS = 47500
DEFAULT_PICK_OFFSET_Y_STEPS = 26500
DEFAULT_PICK_OFFSET_STEP_HZ = 10000
pickOffsetXSteps = DEFAULT_PICK_OFFSET_X_STEPS
pickOffsetYSteps = DEFAULT_PICK_OFFSET_Y_STEPS
pickOffsetStepHz = DEFAULT_PICK_OFFSET_STEP_HZ

SORT_STAGE_CENTERING = "CENTERING"
SORT_STAGE_FINE_ALIGN_MOVING = "FINE_ALIGN_MOVING"
SORT_STAGE_PICK_OFFSET_MOVING = "PICK_OFFSET_MOVING"
SORT_STAGE_OFFSET_MOVING = SORT_STAGE_PICK_OFFSET_MOVING  # 兼容旧名称。
SORT_STAGE_READY_TO_PICK = "READY_TO_PICK"

CALIB_STAGE_IDLE = "IDLE"
CALIB_STAGE_STARTING = "STARTING"
CALIB_STAGE_READY = "READY"
CALIB_STAGE_MOVING = "MOVING"
CALIB_STAGE_SAVED = "SAVED"


def detection_roi_bounds(image_shape: tuple[int, int]) -> tuple[int, int, int, int]:
    image_h, image_w = image_shape
    return (
        int(image_w * DETECTION_ROI_LEFT_RATIO),
        int(image_h * DETECTION_ROI_TOP_RATIO),
        int(image_w * DETECTION_ROI_RIGHT_RATIO),
        int(image_h * DETECTION_ROI_BOTTOM_RATIO),
    )


def filter_detections_by_roi(
    detections: Sequence[Detection],
    image_shape: tuple[int, int],
) -> list[Detection]:
    left, top, right, bottom = detection_roi_bounds(image_shape)
    return [
        detection
        for detection in detections
        if left <= (detection.box[0] + detection.box[2]) / 2 < right
        and top <= (detection.box[1] + detection.box[3]) / 2 < bottom
    ]


def draw_detection_roi(frame, image_shape: tuple[int, int]) -> None:
    if not DETECTION_ROI_SHOW:
        return

    import cv2

    left, top, right, bottom = detection_roi_bounds(image_shape)
    cv2.rectangle(frame, (left, top), (right - 1, bottom - 1), (0, 255, 255), 2)


def _candidate_score(candidate: GraspCandidate, locked_bonus: int = 0) -> tuple[int, int, int, float, float, int]:
    x1, y1, x2, y2 = candidate.detection.box
    area = max(0, x2 - x1) * max(0, y2 - y1)
    return (
        candidate.clear_side_count,
        -candidate.blocked_pixels,
        locked_bonus,
        candidate.detection.score,
        -candidate.center_distance_norm,
        area,
    )


def load_pick_offset_calibration() -> str:
    global pickOffsetXSteps, pickOffsetYSteps, pickOffsetStepHz

    if not CALIBRATION_FILE.exists():
        return "标定: 使用默认 offset"

    try:
        data = json.loads(CALIBRATION_FILE.read_text(encoding="utf-8"))
        pickOffsetXSteps = int(data.get("pickOffsetXSteps", DEFAULT_PICK_OFFSET_X_STEPS))
        pickOffsetYSteps = int(data.get("pickOffsetYSteps", DEFAULT_PICK_OFFSET_Y_STEPS))
        pickOffsetStepHz = int(data.get("pickOffsetStepHz", DEFAULT_PICK_OFFSET_STEP_HZ))
        return f"标定: 已读取 {CALIBRATION_FILE.name}"
    except Exception as exc:
        pickOffsetXSteps = DEFAULT_PICK_OFFSET_X_STEPS
        pickOffsetYSteps = DEFAULT_PICK_OFFSET_Y_STEPS
        pickOffsetStepHz = DEFAULT_PICK_OFFSET_STEP_HZ
        return f"标定: 读取失败 {exc}"


def format_box(det: Detection | None) -> str:
    if det is None:
        return "--"
    x1, y1, x2, y2 = det.box
    return f"cx:{(x1 + x2) // 2}  cy:{(y1 + y2) // 2}"


def format_grasp(grasp: GraspPose | None) -> str:
    if grasp is None:
        return "--"
    return (
        f"x:{grasp.x_px:.1f} px\n"
        f"y:{grasp.y_px:.1f} px\n"
        f"a:{grasp.angle_deg:.1f} deg\n"
        f"w:{grasp.width_px:.1f} px"
    )


def format_stable_grasp(stable: StableGrasp) -> str:
    pose_text = format_grasp(stable.pose)
    status = "稳定" if stable.is_stable else "未稳定"
    return f"{pose_text}\n状态:{status}\n原因:{stable.reason}"


def load_qt():
    """优先使用 PyQt5；香橙派若装的是 PySide6，也可直接运行。"""
    try:
        from PyQt5 import QtCore, QtGui, QtWidgets

        return QtCore, QtGui, QtWidgets
    except ImportError:
        from PySide6 import QtCore, QtGui, QtWidgets

        return QtCore, QtGui, QtWidgets


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Battery sorter Qt UI")
    parser.add_argument("--camera", type=int, default=DEFAULT_CAMERA_ID, help="Camera index. ELF2 USB camera is usually 21.")
    parser.add_argument("--width", type=int, default=640, help="Camera width.")
    parser.add_argument("--height", type=int, default=480, help="Camera height.")
    parser.add_argument("--model", type=Path, default=default_model_path(), help="RKNN model path.")
    parser.add_argument("--labels", type=Path, default=default_labels_path(), help="Class label file path.")
    parser.add_argument("--conf", type=float, default=0.60, help="Confidence threshold.")
    parser.add_argument("--iou", type=float, default=0.45, help="NMS IoU threshold.")
    parser.add_argument("--no-detect", action="store_true", help="Only show camera frames without RKNN inference.")
    parser.add_argument("--mask", action="store_true", help="Draw segmentation masks. Slower on embedded boards.")
    parser.add_argument("--no-mask", action="store_true", help=argparse.SUPPRESS)
    return parser.parse_args(argv)


def configure_elf2_qt(qt_core) -> None:
    """Set conservative Qt defaults for ELF2 touchscreen runs.

    说明：
    - 不再同时打开 Touch -> Mouse 和 Mouse -> Touch 的双向合成。
    - 只保留 Touch -> Mouse 合成，让触摸屏点击能够触发 QPushButton.clicked。
    - 不再给按钮安装自定义 TouchBegin/TouchEnd 过滤器，避免单指触摸被提前吞掉。
    """
    if sys.platform.startswith("linux") and not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
        os.environ["DISPLAY"] = ":0"

    attr = getattr(qt_core.Qt, "AA_SynthesizeMouseForUnhandledTouchEvents", None)
    if attr is not None:
        qt_core.QCoreApplication.setAttribute(attr, True)


def run(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    qt_core, qt_gui, qt_widgets = load_qt()
    configure_elf2_qt(qt_core)
    app = qt_widgets.QApplication(sys.argv[:1])
    window = BatterySorterWindow(args, qt_core, qt_gui, qt_widgets)
    signal.signal(signal.SIGINT, lambda _signum, _frame: window.request_quit())
    app.aboutToQuit.connect(window.release)
    window.showFullScreen()
    return app.exec() if hasattr(app, "exec") else app.exec_()


class BatterySorterWindow:
    """Qt 主窗口。

    界面比例固定为左 2/3 视频区、右 1/3 信息区，适合触摸屏全屏运行。
    """

    def __init__(self, args, qt_core, qt_gui, qt_widgets) -> None:
        self.args = args
        self.qt_core = qt_core
        self.qt_gui = qt_gui
        self.qt_widgets = qt_widgets
        self.last_time = time.monotonic()
        self.fps = 0.0
        self.calibration_status_text = load_pick_offset_calibration()
        self.calibration_mode = False
        self.calibration_step_coarse = False
        self.calibration_stage = CALIB_STAGE_IDLE
        self.calib_dx_accum = 0
        self.calib_dy_accum = 0
        self.calib_pending_dx = 0
        self.calib_pending_dy = 0
        self.calib_last_done_event_id = 0
        self.grasp_stabilizer = GraspStabilizer()
        self.lower_controller = LowerController(ControllerConfig())
        self.grasp_sent_for_current_target = False
        self.current_target_key = None
        self.locked_candidate: GraspCandidate | None = None
        self.locked_target_center: tuple[float, float] | None = None
        self.locked_target_class_id: int | None = None
        self.lock_lost_frames = 0
        self.lock_generation = 0
        self.lock_switch_allowed = False
        self.lock_status_text = "UNLOCKED"
        self.latest_candidate: GraspCandidate | None = None
        self.align_err_x = 0.0
        self.align_err_y = 0.0
        self.last_align_send_time = 0.0
        self.align_velocity_active = False
        self.centered_frame_count = 0
        self.align_range_blocked = False
        self.align_status_text = ""
        self.sort_stage = SORT_STAGE_CENTERING
        self.pending_pick_pose: GraspPose | None = None
        self.pending_object_type = 0
        self.pending_image_shape: tuple[int, int] | None = None
        self.active_pick_object_type: int | None = None
        self.battery_counts = {
            OBJ_TYPE_AA: 0,
            OBJ_TYPE_AAA: 0,
            OBJ_TYPE_9V: 0,
            OBJ_TYPE_LI: 0,
        }
        self.last_handled_done_event_id = 0
        self._closing = False
        self.next_frame_id = 0
        self.latest_result_id = -1

        self.cap = open_camera(args.camera, args.width, args.height)
        self.detector_pool = None
        if not args.no_detect:
            # 抓取位姿必须依赖 mask。这里始终让检测器生成 mask；
            # 是否把半透明 mask 画到屏幕上，由 draw_detections 的 show_masks 控制。
            self.detector_pool = RknnYoloSegPool(args.model, args.labels, args.conf, args.iou, True)

        self.window = qt_widgets.QWidget()
        self.window.setWindowTitle("battery-sorter")
        self.video_label = qt_widgets.QLabel()
        self.class_value = qt_widgets.QLabel("--")
        self.coord_value = qt_widgets.QLabel("--")
        self.serial_value = qt_widgets.QLabel("--")
        self.count_value = qt_widgets.QLabel()
        self.bin_full_value = qt_widgets.QLabel()
        self.update_count_display()
        self.update_bin_full_display()
        self.exit_btn = None
        self.reset_btn = None
        self.start_btn = None
        self.calibration_btn = None
        self.conveyor_btn = None
        self.calibration_panel = None
        self.main_panel = None
        self.side_stack = None
        self.offset_value = qt_widgets.QLabel()
        self.calibration_mode_value = qt_widgets.QLabel()
        self.calibration_target_value = qt_widgets.QLabel()
        # 不再使用自定义触摸过滤器，避免 TouchBegin/TouchEnd 被拦截后按钮单指点击失效。
        # 让 Qt / 系统触摸驱动把触摸事件正常转换成 QPushButton 的 clicked 信号。
        self.touch_filter = None

        self.build_layout()
        # 不安装全局事件过滤器。原来的过滤器会消费 TouchBegin/TouchEnd，
        # 导致单指触摸按钮时 clicked 信号可能不触发。

        # QTimer 在 GUI 线程里按固定周期取图。推理慢时会自然降帧，不积压旧帧。
        self.timer = qt_core.QTimer()
        self.timer.timeout.connect(self.update_frame)
        self.timer.start(30)

    def showFullScreen(self) -> None:
        self.window.showFullScreen()

    def build_layout(self) -> None:
        q = self.qt_widgets
        self.window.setStyleSheet(
            """
            QWidget { background: #101418; color: white; font-size: 22px; }
            QLabel#video { background: #000000; }
            QLabel#title { color: #9fb3c8; font-size: 22px; }
            QLabel#box { border: 1px solid #3a4652; padding: 12px; font-size: 22px; }
            QPushButton { background: #b3261e; color: white; padding: 16px 22px; border-radius: 4px; font-size: 24px; }
            QPushButton#start { background: #1f7a4d; }
            QPushButton#start:pressed { background: #145c39; }
            QPushButton#reset { background: #9a6500; }
            QPushButton#reset:pressed { background: #744b00; }
            QPushButton#calib { background: #34568a; }
            QPushButton#calib:pressed { background: #263f67; }
            QPushButton#conveyor { background: #6f42c1; }
            QPushButton#conveyor:pressed { background: #533093; }
            QPushButton:pressed { background: #8c1d18; }
            """
        )

        self.video_label.setObjectName("video")
        self.video_label.setAlignment(self.qt_core.Qt.AlignCenter)
        self.video_label.setMinimumSize(0, 0)

        self.exit_btn = q.QPushButton("退出")
        self.exit_btn.setMinimumHeight(72)
        self.exit_btn.pressed.connect(self.close)
        self.exit_btn.clicked.connect(self.close)

        self.reset_btn = q.QPushButton("复位")
        self.reset_btn.setObjectName("reset")
        self.reset_btn.setMinimumHeight(72)
        self.reset_btn.clicked.connect(self.send_reset_command)

        self.start_btn = q.QPushButton("启动")
        self.start_btn.setObjectName("start")
        self.start_btn.setMinimumHeight(72)
        self.start_btn.clicked.connect(self.send_start_command)

        self.calibration_btn = q.QPushButton("标定")
        self.calibration_btn.setObjectName("calib")
        self.calibration_btn.setMinimumHeight(72)
        self.calibration_btn.clicked.connect(self.enter_calibration_mode)

        self.conveyor_btn = q.QPushButton("分拣")
        self.conveyor_btn.setObjectName("conveyor")
        self.conveyor_btn.setMinimumHeight(72)
        self.conveyor_btn.clicked.connect(self.send_conveyor_reverse_command)

        control_row = q.QHBoxLayout()
        control_row.setContentsMargins(0, 0, 0, 0)
        control_row.setSpacing(6)
        control_row.addWidget(self.reset_btn)
        control_row.addWidget(self.start_btn)

        side = q.QVBoxLayout()
        side.setContentsMargins(0, 0, 0, 0)
        side.setSpacing(6)
        calib_sort_row = q.QHBoxLayout()
        calib_sort_row.setContentsMargins(0, 0, 0, 0)
        calib_sort_row.setSpacing(6)
        calib_sort_row.addWidget(self.calibration_btn)
        calib_sort_row.addWidget(self.conveyor_btn)

        side.addWidget(self.exit_btn, alignment=self.qt_core.Qt.AlignRight)
        side.addLayout(control_row)
        side.addLayout(calib_sort_row)
        side.addWidget(self.info_box("完成计数", self.count_value))
        side.addWidget(self.info_box("仓库状态", self.bin_full_value))
        side.addWidget(self.info_box("类别", self.class_value))
        side.addWidget(self.info_box("坐标", self.coord_value))
        side.addWidget(self.info_box("串口", self.serial_value))
        side.addStretch(1)
        self.main_panel = q.QWidget()
        self.main_panel.setLayout(side)

        self.calibration_panel = self.build_calibration_panel()
        self.side_stack = q.QStackedWidget()
        self.side_stack.addWidget(self.main_panel)
        self.side_stack.addWidget(self.calibration_panel)

        root = q.QHBoxLayout(self.window)
        root.setContentsMargins(4, 4, 4, 4)
        root.setSpacing(4)
        root.addWidget(self.video_label, 2)  # 摄像头画面占 2/3。
        root.addWidget(self.side_stack, 1)

    def build_calibration_panel(self):
        q = self.qt_widgets

        back_btn = q.QPushButton("返回主界面")
        back_btn.setMinimumHeight(68)
        back_btn.clicked.connect(self.exit_calibration_mode)

        save_btn = q.QPushButton("保存 offset")
        save_btn.setObjectName("start")
        save_btn.setMinimumHeight(68)
        save_btn.clicked.connect(self.save_calibration)

        step_btn = q.QPushButton("小步/大步")
        step_btn.setObjectName("calib")
        step_btn.setMinimumHeight(68)
        step_btn.clicked.connect(self.toggle_calibration_step)

        up_btn = q.QPushButton("上")
        down_btn = q.QPushButton("下")
        left_btn = q.QPushButton("左")
        right_btn = q.QPushButton("右")
        z_btn = q.QPushButton("Z上/下")
        z_btn.setObjectName("calib")
        for button in (up_btn, down_btn, left_btn, right_btn, z_btn):
            button.setMinimumHeight(68)

        up_btn.clicked.connect(lambda: self.adjust_pick_offset(0, -1))
        down_btn.clicked.connect(lambda: self.adjust_pick_offset(0, 1))
        left_btn.clicked.connect(lambda: self.adjust_pick_offset(-1, 0))
        right_btn.clicked.connect(lambda: self.adjust_pick_offset(1, 0))
        z_btn.clicked.connect(self.toggle_calibration_z)

        grid = q.QGridLayout()
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setSpacing(6)
        grid.addWidget(up_btn, 0, 1)
        grid.addWidget(left_btn, 1, 0)
        grid.addWidget(z_btn, 1, 1)
        grid.addWidget(right_btn, 1, 2)
        grid.addWidget(down_btn, 2, 1)

        layout = q.QVBoxLayout()
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)
        layout.addWidget(back_btn)
        layout.addWidget(self.info_box("标定 offset", self.offset_value))
        layout.addWidget(self.info_box("步进模式", self.calibration_mode_value))
        layout.addLayout(grid)
        layout.addWidget(step_btn)
        layout.addWidget(save_btn)
        layout.addStretch(1)

        panel = q.QWidget()
        panel.setLayout(layout)
        self.update_calibration_labels()
        return panel

    def info_box(self, title: str, value_label):
        q = self.qt_widgets
        title_label = q.QLabel(title)
        title_label.setObjectName("title")
        value_label.setObjectName("box")
        value_label.setWordWrap(True)

        layout = q.QVBoxLayout()
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)
        layout.addWidget(title_label)
        layout.addWidget(value_label)

        box = q.QWidget()
        box.setLayout(layout)
        return box

    def update_frame(self) -> None:
        if self._closing:
            return

        try:
            ok, frame = self.cap.read()
            if not ok:
                return

            if self.detector_pool is None:
                self.process_detection_frame(frame, [])
                return

            newest_result = None
            for result in self.detector_pool.collect():
                if result.frame_id > self.latest_result_id and (
                    newest_result is None or result.frame_id > newest_result.frame_id
                ):
                    newest_result = result

            self.detector_pool.submit(self.next_frame_id, frame)
            self.next_frame_id += 1

            if newest_result is None:
                if self.latest_result_id < 0:
                    self.video_label.setPixmap(self.to_pixmap(frame))
                return

            self.latest_result_id = newest_result.frame_id
            self.process_detection_frame(newest_result.frame, newest_result.detections)
        except KeyboardInterrupt:
            self.request_quit()

    def process_detection_frame(self, frame, detections: Sequence[Detection]) -> None:
        detections = filter_detections_by_roi(detections, frame.shape[:2])
        display = draw_detections(frame, detections, show_masks=self.args.mask and not self.args.no_mask)
        draw_detection_roi(display, frame.shape[:2])
        candidates = build_grasp_candidates(detections, frame.shape[:2])
        candidate = self.select_locked_candidate(candidates)
        target = candidate.detection if candidate is not None else None
        self.latest_candidate = candidate
        self.reset_grasp_state_if_target_changed(candidate)
        grasp = candidate.pose if candidate is not None else None
        stable = self.grasp_stabilizer.update(grasp)
        if self.calibration_mode:
            self.lower_controller.poll_ack()
            self.handle_calibration_serial()
        else:
            self.update_lower_controller(target, stable, frame.shape[:2], len(detections))
        if not self.calibration_mode:
            self.draw_grasp(display, stable)
        self.draw_sort_overlay(display, stable, frame.shape[:2])
        self.update_fps(display)
        self.update_target_info(target, stable)
        if self.calibration_mode:
            self.update_calibration_labels()
        self.video_label.setPixmap(self.to_pixmap(display))

    def select_locked_candidate(self, candidates: Sequence[GraspCandidate]) -> GraspCandidate | None:
        allowed = [candidate for candidate in candidates if candidate.grasp_allowed]
        if not allowed:
            self.lock_lost_frames += 1
            if self.lock_lost_frames > TARGET_LOCK_LOST_MAX_FRAMES:
                self.clear_target_lock()
            self.lock_status_text = "LOCK LOST" if self.locked_candidate is not None else "UNLOCKED"
            self.lock_switch_allowed = self.lock_lost_frames > TARGET_LOCK_LOST_MAX_FRAMES
            return None

        best = max(allowed, key=lambda item: _candidate_score(item))
        locked_match = self.find_locked_match(allowed)
        self.lock_switch_allowed = False

        if self.locked_candidate is None or self.lock_lost_frames > TARGET_LOCK_LOST_MAX_FRAMES:
            self.set_locked_candidate(best, "LOCKED")
            return best

        if locked_match is None:
            self.lock_lost_frames += 1
            if self.lock_lost_frames > TARGET_LOCK_LOST_MAX_FRAMES:
                self.set_locked_candidate(best, "RELOCK")
                return best
            self.lock_status_text = "LOCK LOST"
            return None

        self.lock_lost_frames = 0
        distance = self.candidate_distance(best, locked_match)
        score_gain = best.score - locked_match.score
        self.lock_switch_allowed = (
            best is not locked_match
            and score_gain >= TARGET_LOCK_SWITCH_SCORE_MARGIN
            and distance >= TARGET_LOCK_SWITCH_DISTANCE_PX
        )
        if self.lock_switch_allowed:
            self.set_locked_candidate(best, "SWITCH")
            return best

        self.set_locked_candidate(locked_match, "LOCKED")
        return locked_match

    def find_locked_match(self, candidates: Sequence[GraspCandidate]) -> GraspCandidate | None:
        if self.locked_target_center is None or self.locked_target_class_id is None:
            return None

        matches = [
            candidate
            for candidate in candidates
            if candidate.detection.class_id == self.locked_target_class_id
            and self.distance_to_locked_center(candidate) <= TARGET_LOCK_KEEP_DISTANCE_PX
        ]
        if not matches:
            return None
        return max(matches, key=lambda item: _candidate_score(item, locked_bonus=1))

    def set_locked_candidate(self, candidate: GraspCandidate, status: str) -> None:
        previous = self.locked_candidate
        if previous is None or previous.detection.class_id != candidate.detection.class_id:
            self.lock_generation += 1
        elif self.candidate_distance(previous, candidate) >= TARGET_LOCK_SWITCH_DISTANCE_PX:
            self.lock_generation += 1

        self.locked_candidate = candidate
        self.locked_target_center = (candidate.pose.x_px, candidate.pose.y_px)
        self.locked_target_class_id = candidate.detection.class_id
        self.lock_lost_frames = 0
        self.lock_status_text = status

    def clear_target_lock(self) -> None:
        if self.locked_candidate is not None:
            self.lock_generation += 1
        self.locked_candidate = None
        self.locked_target_center = None
        self.locked_target_class_id = None
        self.lock_status_text = "UNLOCKED"

    def distance_to_locked_center(self, candidate: GraspCandidate) -> float:
        if self.locked_target_center is None:
            return float("inf")
        dx = candidate.pose.x_px - self.locked_target_center[0]
        dy = candidate.pose.y_px - self.locked_target_center[1]
        return float((dx * dx + dy * dy) ** 0.5)

    def candidate_distance(self, left: GraspCandidate, right: GraspCandidate) -> float:
        dx = left.pose.x_px - right.pose.x_px
        dy = left.pose.y_px - right.pose.y_px
        return float((dx * dx + dy * dy) ** 0.5)

    def reset_grasp_state_if_target_changed(self, candidate: GraspCandidate | None) -> None:
        if self.sort_stage != SORT_STAGE_CENTERING:
            return

        target_key = None if candidate is None else self.lock_generation
        if target_key == self.current_target_key:
            return

        self.current_target_key = target_key
        self.grasp_sent_for_current_target = False
        self.grasp_stabilizer.reset()
        self.reset_alignment_filter()
        self.align_range_blocked = False
        self.align_status_text = ""

    def send_reset_command(self) -> None:
        self.grasp_sent_for_current_target = False
        self.active_pick_object_type = None
        self.clear_target_lock()
        self.grasp_stabilizer.reset()
        self.reset_sort_flow()
        self.align_range_blocked = False
        self.align_status_text = ""
        self.lower_controller.send_reset()
        self.serial_value.setText(self.lower_controller.status_text)

    def send_start_command(self) -> None:
        self.grasp_sent_for_current_target = False
        self.active_pick_object_type = None
        self.clear_target_lock()
        self.grasp_stabilizer.reset()
        self.reset_sort_flow()
        self.align_range_blocked = False
        self.align_status_text = ""
        self.lower_controller.send_start()
        self.serial_value.setText(self.lower_controller.status_text)


    def send_conveyor_reverse_command(self) -> None:
        """手动让传送带反转 800 steps。"""
        self._stop_alignment()
        if self.lower_controller.send_conveyor_reverse():
            self.align_range_blocked = False
            self.align_status_text = ""
        self.serial_value.setText(self.lower_controller.status_text)

    def enter_calibration_mode(self) -> None:
        """进入夹爪落点标定模式。

        标定流程不是直接改 pickOffsetXSteps/YSteps，而是：
        1. 让 STM32 到启动待机位；
        2. Z 下降到标定夹取高度；
        3. 方向按钮实际移动 X/Y；
        4. 保存累计位移作为新的 offset。
        """
        if self.lower_controller.is_busy:
            self.calibration_status_text = "标定: 下位机忙，不能进入"
            self.update_calibration_labels()
            return

        self.calibration_mode = True
        self.calibration_stage = CALIB_STAGE_STARTING
        self.calib_dx_accum = 0
        self.calib_dy_accum = 0
        self.calib_pending_dx = 0
        self.calib_pending_dy = 0
        self.calib_last_done_event_id = self.lower_controller.done_event_id
        self.grasp_sent_for_current_target = False
        self.active_pick_object_type = None
        self.pending_pick_pose = None
        self.pending_image_shape = None
        self.sort_stage = SORT_STAGE_CENTERING
        self.clear_target_lock()
        self.grasp_stabilizer.reset()
        self._stop_alignment()
        self.align_range_blocked = False
        self.align_status_text = ""

        if self.lower_controller.send_calib_start():
            self.calibration_status_text = "标定: 准备中，到启动位并下降Z"
        else:
            self.calibration_status_text = self.lower_controller.status_text

        self.update_calibration_labels()
        if self.side_stack is not None and self.calibration_panel is not None:
            self.side_stack.setCurrentWidget(self.calibration_panel)

    def exit_calibration_mode(self) -> None:
        """退出标定模式，并自动发送复位命令。"""
        self.calibration_mode = False
        self.calibration_stage = CALIB_STAGE_IDLE
        self.calib_pending_dx = 0
        self.calib_pending_dy = 0
        self.reset_alignment_filter()
        self.lower_controller.send_reset()
        if self.side_stack is not None and self.main_panel is not None:
            self.side_stack.setCurrentWidget(self.main_panel)

    def toggle_calibration_step(self) -> None:
        self.calibration_step_coarse = not self.calibration_step_coarse
        self.update_calibration_labels()

    def adjust_pick_offset(self, x_direction: int, y_direction: int) -> None:
        """标定界面方向按钮：实际控制 X/Y 电机移动，而不是直接改 offset。"""
        if not self.calibration_mode:
            return

        if self.calibration_stage != CALIB_STAGE_READY:
            self.calibration_status_text = "标定: 等待下位机 READY"
            self.update_calibration_labels()
            return

        if self.lower_controller.is_busy:
            self.calibration_status_text = "标定: 移动中，请等待"
            self.update_calibration_labels()
            return

        step = OFFSET_COARSE_STEP if self.calibration_step_coarse else OFFSET_FINE_STEP
        dx_steps = int(x_direction * step)
        dy_steps = int(y_direction * step)
        if dx_steps == 0 and dy_steps == 0:
            return

        if self.lower_controller.send_calib_move(dx_steps, dy_steps, pickOffsetStepHz):
            self.calib_pending_dx = dx_steps
            self.calib_pending_dy = dy_steps
            self.calibration_stage = CALIB_STAGE_MOVING
            self.calibration_status_text = f"标定: 移动 dx={dx_steps} dy={dy_steps}"
        else:
            self.calibration_status_text = self.lower_controller.status_text
        self.update_calibration_labels()

    def toggle_calibration_z(self) -> None:
        """标定界面中心按钮：让 Z 轴在顶部和抓取高度之间切换。"""
        if not self.calibration_mode:
            return

        if self.calibration_stage != CALIB_STAGE_READY:
            self.calibration_status_text = "标定: 等待下位机 READY"
            self.update_calibration_labels()
            return

        if self.lower_controller.is_busy:
            self.calibration_status_text = "标定: Z移动中，请等待"
            self.update_calibration_labels()
            return

        if self.lower_controller.send_calib_z_toggle():
            self.calib_pending_dx = 0
            self.calib_pending_dy = 0
            self.calibration_stage = CALIB_STAGE_MOVING
            self.calibration_status_text = "标定: Z上/下切换中"
        else:
            self.calibration_status_text = self.lower_controller.status_text
        self.update_calibration_labels()

    def handle_calibration_serial(self) -> None:
        """处理 CALIB_START/CALIB_MOVE 的 DONE 事件。"""
        done_event_id = self.lower_controller.done_event_id
        if done_event_id == self.calib_last_done_event_id:
            return

        self.calib_last_done_event_id = done_event_id
        done_cmd = self.lower_controller.last_done_cmd

        if done_cmd == CMD_CALIB_START:
            self.calibration_stage = CALIB_STAGE_READY
            self.calibration_status_text = "标定: READY，可用方向键移动夹爪"
            self.update_calibration_labels()
            return

        if done_cmd == CMD_CALIB_MOVE:
            self.calib_dx_accum += self.calib_pending_dx
            self.calib_dy_accum += self.calib_pending_dy
            self.calib_pending_dx = 0
            self.calib_pending_dy = 0
            self.calibration_stage = CALIB_STAGE_READY
            self.calibration_status_text = "标定: XY移动完成"
            self.update_calibration_labels()
            return

        if done_cmd == CMD_CALIB_Z_TOGGLE:
            self.calib_pending_dx = 0
            self.calib_pending_dy = 0
            self.calibration_stage = CALIB_STAGE_READY
            self.calibration_status_text = "标定: Z移动完成"
            self.update_calibration_labels()
            return

        if done_cmd is not None:
            self.calibration_status_text = f"标定: 收到 DONE cmd=0x{done_cmd:02X}"
            self.update_calibration_labels()

    def save_calibration(self) -> None:
        global pickOffsetXSteps, pickOffsetYSteps

        if self.calibration_stage not in (CALIB_STAGE_READY, CALIB_STAGE_SAVED):
            self.calibration_status_text = "标定: 还未准备好，不能保存"
            self.update_calibration_labels()
            return

        # calib_dx_accum / calib_dy_accum 是标定过程中“移动夹爪落点到屏幕中心”的累计位移。
        # 自动分拣时需要的 pickOffset 是反方向：把屏幕中心的电池送到夹爪落点。
        # 因此默认用 CALIB_SAVE_*_SIGN = -1 取反保存。
        pickOffsetXSteps = CALIB_SAVE_X_SIGN * int(self.calib_dx_accum)
        pickOffsetYSteps = CALIB_SAVE_Y_SIGN * int(self.calib_dy_accum)

        data = {
            "pickOffsetXSteps": int(pickOffsetXSteps),
            "pickOffsetYSteps": int(pickOffsetYSteps),
            "pickOffsetStepHz": int(pickOffsetStepHz),
        }
        try:
            CALIBRATION_FILE.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
            self.calibration_stage = CALIB_STAGE_SAVED
            self.calibration_status_text = (
                f"标定: 已保存 {CALIBRATION_FILE.name}\n"
                f"保存X:{pickOffsetXSteps}\n"
                f"保存Y:{pickOffsetYSteps}"
            )
        except Exception as exc:
            self.calibration_status_text = f"标定: 保存失败 {exc}"
        self.update_calibration_labels()

    def update_calibration_labels(self) -> None:
        mode = "COARSE" if self.calibration_step_coarse else "FINE"
        step = OFFSET_COARSE_STEP if self.calibration_step_coarse else OFFSET_FINE_STEP
        self.offset_value.setText(
            f"累计X:{self.calib_dx_accum}\n"
            f"累计Y:{self.calib_dy_accum}\n"
            f"已保存X:{pickOffsetXSteps}\n"
            f"已保存Y:{pickOffsetYSteps}\n"
            f"V:{pickOffsetStepHz}\n"
            f"阶段:{self.calibration_stage}\n"
            f"{self.calibration_status_text}"
        )
        self.calibration_mode_value.setText(f"{mode}\nXY步长:{step}\n中间键:Z上/下")

    def update_lower_controller(
        self,
        target: Detection | None,
        stable: StableGrasp,
        image_shape: tuple[int, int],
        detection_count: int,
    ) -> None:
        """自动追踪并发送抓取任务。

        新逻辑：
        1) 只要没有进入中心死区，就持续刷新 ALIGN_VEL；
        2) 进入中心死区后停止速度模式，等待 2 帧确认；
        3) 直接执行夹爪固定偏移，再发送 PICK_SEQUENCE。
        """
        self.lower_controller.poll_ack()
        if self._handle_alignment_error():
            return
        if self.update_sort_stage_from_serial():
            return

        if not self.lower_controller.sorting_enabled:
            self.grasp_sent_for_current_target = False
            self.reset_sort_flow()
            return

        if self.sort_stage == SORT_STAGE_FINE_ALIGN_MOVING:
            self.handle_fine_align_done()
            return

        if self.sort_stage == SORT_STAGE_PICK_OFFSET_MOVING:
            self.handle_pick_offset_done()
            return

        if self.sort_stage == SORT_STAGE_READY_TO_PICK:
            self.send_pending_pick()
            return

        if stable.pose is None:
            self.grasp_sent_for_current_target = False
            self.reset_sort_flow()
            return

        if self.align_range_blocked:
            self._stop_alignment()
            return

        centered_ready = False

        if ALIGN_ENABLED:
            err_x, err_y = self._target_error(stable.pose, image_shape)
            abs_err_x = abs(err_x)
            abs_err_y = abs(err_y)

            if abs_err_x <= ALIGN_FINE_DEADBAND_PX and abs_err_y <= ALIGN_FINE_DEADBAND_PX:
                # 中心附近只停连续速度，不再发低速微步 ALIGN_MOVE，避免到中心后反复启停。
                if self.align_velocity_active:
                    self.lower_controller.send_align_stop()
                    self.align_velocity_active = False
                self.centered_frame_count += 1
                self.align_status_text = f"CENTER {self.centered_frame_count}/{ALIGN_CENTER_STABLE_FRAMES}"
                if self.centered_frame_count < ALIGN_CENTER_STABLE_FRAMES:
                    return
                centered_ready = True
            else:
                self.grasp_sent_for_current_target = False
                self.centered_frame_count = 0
                if not self.lower_controller.is_busy:
                    now = time.monotonic()
                    if now - self.last_align_send_time >= ALIGN_SEND_INTERVAL_S:
                        vx_hz, vy_hz = self._alignment_velocity(stable.pose, image_shape)
                        if vx_hz == 0 and vy_hz == 0:
                            return
                        if self.lower_controller.send_align_velocity(vx_hz, vy_hz):
                            self.align_velocity_active = True
                            self.last_align_send_time = now
                            self.align_status_text = f"TRACK vx={vx_hz} vy={vy_hz} err=({err_x:+.1f},{err_y:+.1f})"
                return
        else:
            self._stop_alignment()

        if not centered_ready:
            return

        if not stable.is_stable and self.centered_frame_count < ALIGN_CENTER_FORCE_FRAMES:
            self.align_status_text = f"CENTER WAIT stable={stable.reason} {self.centered_frame_count}/{ALIGN_CENTER_FORCE_FRAMES}"
            return

        if self.grasp_sent_for_current_target:
            return

        if self.lower_controller.is_busy:
            return

        object_type = self._get_target_type_code(target)
        self.pending_pick_pose = stable.pose
        self.pending_object_type = object_type
        self.pending_image_shape = image_shape
        self.lower_controller.send_align_stop()
        self.align_velocity_active = False
        if self.lower_controller.send_align_move(pickOffsetXSteps, pickOffsetYSteps, pickOffsetStepHz):
            self.sort_stage = SORT_STAGE_PICK_OFFSET_MOVING
            self.align_status_text = "PICK_OFFSET"
        else:
            self.align_status_text = self.lower_controller.status_text

    def handle_fine_align_done(self) -> None:
        if self.lower_controller.is_busy:
            return

        if self.lower_controller.last_error_cmd == CMD_ALIGN_MOVE:
            self.align_range_blocked = True
            self.align_status_text = f"FINE BLOCKED {self.lower_controller.last_error_message}"
            self._stop_alignment()
            self.sort_stage = SORT_STAGE_CENTERING
            return

        if self.lower_controller.last_done_cmd == CMD_ALIGN_MOVE:
            # 微调完成后回到 CENTERING，用新画面重新判断误差，必要时继续微调。
            self.sort_stage = SORT_STAGE_CENTERING
            self.reset_alignment_filter()
            self.align_status_text = "FINE DONE"
            return

        self.sort_stage = SORT_STAGE_CENTERING

    def handle_pick_offset_done(self) -> None:
        if self.lower_controller.is_busy:
            return

        if self.lower_controller.last_error_cmd == CMD_ALIGN_MOVE:
            self.align_range_blocked = True
            self.align_status_text = f"OFFSET BLOCKED {self.lower_controller.last_error_message}"
            self._stop_alignment()
            self.sort_stage = SORT_STAGE_CENTERING
            return

        if self.lower_controller.last_done_cmd == CMD_ALIGN_MOVE:
            self.sort_stage = SORT_STAGE_READY_TO_PICK
            self.send_pending_pick()
            return

        # 偏移被拒绝或串口异常时回到视觉居中，避免直接抓偏。
        self.reset_sort_flow()

    def send_pending_pick(self) -> None:
        if self.lower_controller.is_busy or self.grasp_sent_for_current_target:
            return
        if self.pending_pick_pose is None:
            self.reset_sort_flow()
            return

        if self.lower_controller.send_grasp(
            self.pending_pick_pose,
            self.pending_object_type,
            self.pending_image_shape,
        ):
            self.active_pick_object_type = self.pending_object_type
            self.grasp_sent_for_current_target = True

    def _target_error(self, pose: GraspPose, image_shape: tuple[int, int]) -> tuple[float, float]:
        image_h, image_w = image_shape
        return pose.x_px - image_w / 2.0, pose.y_px - image_h / 2.0

    def _is_target_centered(self, pose: GraspPose, image_shape: tuple[int, int]) -> bool:
        err_x, err_y = self._target_error(pose, image_shape)
        return abs(err_x) <= ALIGN_FINE_DEADBAND_PX and abs(err_y) <= ALIGN_FINE_DEADBAND_PX

    def _fine_alignment_steps(self, err_x: float, err_y: float) -> tuple[int, int]:
        dx_steps = self._signed_fine_step(err_x, ALIGN_FINE_STEPS_PER_PX_X, ALIGN_X_SIGN)
        dy_steps = self._signed_fine_step(err_y, ALIGN_FINE_STEPS_PER_PX_Y, ALIGN_Y_SIGN)
        return dx_steps, dy_steps

    def _signed_fine_step(self, err_px: float, steps_per_px: int, sign: int) -> int:
        if abs(err_px) <= ALIGN_FINE_DEADBAND_PX:
            return 0
        value = int(round(float(sign) * float(err_px) * float(steps_per_px)))
        if value == 0:
            return 0
        abs_value = abs(value)
        if abs_value < ALIGN_FINE_MIN_STEPS:
            abs_value = ALIGN_FINE_MIN_STEPS
        if abs_value > ALIGN_FINE_MAX_STEPS:
            abs_value = ALIGN_FINE_MAX_STEPS
        return abs_value if value > 0 else -abs_value

    def _handle_alignment_error(self) -> bool:
        if self.lower_controller.last_error_cmd not in (CMD_ALIGN_VEL, CMD_ALIGN_MOVE):
            return False
        message = self.lower_controller.last_error_message or self.lower_controller.status_text
        if "range" not in message.lower():
            return False
        self.align_range_blocked = True
        self.align_status_text = f"ALIGN RANGE BLOCKED {message}"
        self._stop_alignment()
        self.sort_stage = SORT_STAGE_CENTERING
        return True

    def _alignment_velocity(self, pose: GraspPose, image_shape: tuple[int, int]) -> tuple[int, int]:
        image_h, image_w = image_shape
        err_x = pose.x_px - image_w / 2.0
        err_y = pose.y_px - image_h / 2.0

        # 低通滤波只用于速度幅值，死区判断仍用原始误差，避免滤波滞后导致到中心后继续冲。
        self.align_err_x = (
            ALIGN_ERROR_FILTER_ALPHA * err_x
            + (1.0 - ALIGN_ERROR_FILTER_ALPHA) * self.align_err_x
        )
        self.align_err_y = (
            ALIGN_ERROR_FILTER_ALPHA * err_y
            + (1.0 - ALIGN_ERROR_FILTER_ALPHA) * self.align_err_y
        )

        vx_hz = self._axis_align_velocity(self.align_err_x, err_x, ALIGN_VEL_KP_X, ALIGN_X_SIGN)
        vy_hz = self._axis_align_velocity(self.align_err_y, err_y, ALIGN_VEL_KP_Y, ALIGN_Y_SIGN)
        return vx_hz, vy_hz

    def _axis_align_velocity(self, filtered_err_px: float, raw_err_px: float, kp: float, sign: int) -> int:
        if abs(raw_err_px) <= ALIGN_FINE_DEADBAND_PX:
            return 0

        velocity_hz = int(round(float(sign) * float(filtered_err_px) * float(kp)))
        return self._limit_align_velocity(velocity_hz, abs(raw_err_px))

    def _limit_align_velocity(self, velocity_hz: int, raw_abs_err_px: float) -> int:
        if velocity_hz == 0:
            return 0

        abs_velocity = abs(velocity_hz)
        min_velocity = ALIGN_NEAR_MIN_VEL_HZ if raw_abs_err_px <= ALIGN_COARSE_DEADBAND_PX else ALIGN_MIN_VEL_HZ
        if abs_velocity < min_velocity:
            abs_velocity = min_velocity
        if abs_velocity > ALIGN_MAX_VEL_HZ:
            abs_velocity = ALIGN_MAX_VEL_HZ
        return abs_velocity if velocity_hz > 0 else -abs_velocity

    def _stop_alignment(self) -> None:
        if self.align_velocity_active:
            self.lower_controller.send_align_stop()
            self.align_velocity_active = False
        self.centered_frame_count = 0

    def reset_sort_flow(self) -> None:
        self.sort_stage = SORT_STAGE_CENTERING
        self.pending_pick_pose = None
        self.pending_object_type = 0
        self.pending_image_shape = None
        self.reset_alignment_filter()

    def reset_alignment_filter(self) -> None:
        """清空视觉对中滤波状态，避免新目标沿用上一个目标的误差。"""
        self.align_err_x = 0.0
        self.align_err_y = 0.0
        self.centered_frame_count = 0
        self.last_align_send_time = 0.0
        self._stop_alignment()

    def update_sort_stage_from_serial(self) -> bool:
        done_event_id = self.lower_controller.done_event_id
        if done_event_id == self.last_handled_done_event_id:
            return False

        self.last_handled_done_event_id = done_event_id
        if self.lower_controller.last_done_cmd != CMD_PICK_SEQUENCE:
            return False

        if self.active_pick_object_type in self.battery_counts:
            self.battery_counts[self.active_pick_object_type] += 1
            self.update_count_display()

        self.active_pick_object_type = None
        self.grasp_sent_for_current_target = False
        self.clear_target_lock()
        self.grasp_stabilizer.reset()
        self.sort_stage = SORT_STAGE_CENTERING
        self.pending_pick_pose = None
        self.pending_image_shape = None
        self.reset_alignment_filter()
        self.align_range_blocked = False
        self.align_status_text = ""
        return True

    def update_count_display(self) -> None:
        self.count_value.setText(
            f"AA: {self.battery_counts[OBJ_TYPE_AA]}    AAA: {self.battery_counts[OBJ_TYPE_AAA]}\n"
            f"9V: {self.battery_counts[OBJ_TYPE_9V]}    锂电: {self.battery_counts[OBJ_TYPE_LI]}"
        )

    def update_bin_full_display(self) -> None:
        if not hasattr(self, "bin_full_value"):
            return

        mask = int(getattr(self.lower_controller, "bin_full_mask", 0)) & 0x1F
        names = ("AA", "AAA", "9V", "锂电", "危险")
        lines = []
        has_full = False
        for index, name in enumerate(names):
            full = (mask & (1 << index)) != 0
            has_full = has_full or full
            lines.append(f"{name}:{'满仓' if full else '正常'}")

        prefix = "⚠ 满仓警告" if has_full else "正常"
        self.bin_full_value.setText(prefix + "\n" + "  ".join(lines[:3]) + "\n" + "  ".join(lines[3:]))

    def _get_target_type_code(self, target: Detection | None) -> int:
        if target is None:
            return 0
        label = target.label.lower()
        return TYPE_LABEL_TO_CODE.get(label, TYPE_LABEL_TO_CODE.get(label.replace("_battery", ""), 0))

    def draw_grasp(self, frame, stable: StableGrasp) -> None:
        if stable.pose is None:
            return

        import cv2

        # 黄色表示已经找到夹取位置但还在抖动，绿色表示连续多帧稳定。
        color = (0, 255, 0) if stable.is_stable else (0, 255, 255)
        points = np.round(stable.pose.rect_points).astype(np.int32).reshape((-1, 1, 2))
        cv2.polylines(frame, [points], isClosed=True, color=color, thickness=2)
        # 小方框中心、视觉追踪中心、发送给下位机的抓取中心统一使用 GraspPose.x_px/y_px。
        center = (int(round(stable.pose.x_px)), int(round(stable.pose.y_px)))
        original = (int(round(stable.pose.original_x_px)), int(round(stable.pose.original_y_px)))
        cv2.circle(frame, center, 4, color, -1)
        cv2.circle(frame, original, 4, (255, 0, 255), 2)

        # 夹取点偏移现在沿电池长边方向。这里画长边方向箭头，避免误以为沿短边偏移。
        long_axis_x = -stable.pose.short_axis_y
        long_axis_y = stable.pose.short_axis_x
        arrow_end = (
            int(round(stable.pose.original_x_px + long_axis_x * 48.0)),
            int(round(stable.pose.original_y_px + long_axis_y * 48.0)),
        )
        cv2.arrowedLine(frame, original, arrow_end, (255, 0, 255), 2, tipLength=0.25)
        if abs(stable.pose.offset_px) > 0.1:
            cv2.line(frame, original, center, (255, 0, 255), 2)

    def draw_sort_overlay(self, frame, stable: StableGrasp, image_shape: tuple[int, int]) -> None:
        import cv2

        image_h, image_w = image_shape
        center_x = image_w // 2
        center_y = image_h // 2
        cv2.line(frame, (center_x - 18, center_y), (center_x + 18, center_y), (255, 255, 255), 1)
        cv2.line(frame, (center_x, center_y - 18), (center_x, center_y + 18), (255, 255, 255), 1)

        if self.calibration_mode:
            mode = "COARSE" if self.calibration_step_coarse else "FINE"
            cv2.putText(
                frame,
                f"CALIB {mode} stage:{self.calibration_stage} dX:{self.calib_dx_accum} dY:{self.calib_dy_accum}",
                (12, image_h - 48),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (255, 255, 255),
                2,
                cv2.LINE_AA,
            )
            return

        if stable.pose is not None:
            target_x = int(round(stable.pose.x_px))
            target_y = int(round(stable.pose.y_px))
            err_x = stable.pose.x_px - image_w / 2.0
            err_y = stable.pose.y_px - image_h / 2.0
            cv2.circle(frame, (target_x, target_y), 5, (0, 165, 255), 2)
            cv2.line(frame, (center_x, center_y), (target_x, target_y), (0, 165, 255), 1)
            cv2.putText(
                frame,
                f"ERR x:{err_x:+.1f} y:{err_y:+.1f}",
                (12, 96),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 165, 255),
                2,
                cv2.LINE_AA,
            )
            cv2.putText(
                frame,
                (
                    f"GRIP clear:{stable.pose.clear_side_count} "
                    f"block:{stable.pose.blocked_pixels} "
                    f"allow:{'YES' if stable.pose.grasp_allowed else 'NO'}"
                ),
                (12, 128),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (0, 255, 255) if stable.pose.grasp_allowed else (0, 0, 255),
                2,
                cv2.LINE_AA,
            )

        cv2.putText(
            frame,
            f"STAGE: {self.stage_display_text()}",
            (12, 64),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 255, 0),
            2,
            cv2.LINE_AA,
        )
        cv2.putText(
            frame,
            (
                f"LOCK: {self.lock_status_text} lost:{self.lock_lost_frames} "
                f"switch:{'YES' if self.lock_switch_allowed else 'NO'}"
            ),
            (12, 160),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 0),
            2,
            cv2.LINE_AA,
        )
        if self.latest_candidate is not None:
            pose = self.latest_candidate.pose
            cv2.putText(
                frame,
                f"locked target: ({pose.x_px:.0f},{pose.y_px:.0f}) score:{self.latest_candidate.score:.2f}",
                (12, 192),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (255, 255, 0),
                2,
                cv2.LINE_AA,
            )

        if self.calibration_mode:
            mode = "COARSE" if self.calibration_step_coarse else "FINE"
            cv2.putText(
                frame,
                f"CALIB {mode} stage:{self.calibration_stage} dX:{self.calib_dx_accum} dY:{self.calib_dy_accum}",
                (12, image_h - 48),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (255, 255, 255),
                2,
                cv2.LINE_AA,
            )
            if stable.pose is None:
                cv2.putText(
                    frame,
                    "NO TARGET",
                    (12, image_h - 18),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (0, 0, 255),
                    2,
                    cv2.LINE_AA,
                )

    def stage_display_text(self) -> str:
        if self.align_range_blocked:
            return "RANGE_BLOCK"
        if self.sort_stage == SORT_STAGE_FINE_ALIGN_MOVING:
            return "FINE"
        if self.sort_stage == SORT_STAGE_PICK_OFFSET_MOVING:
            return "OFFSET"
        if self.sort_stage == SORT_STAGE_READY_TO_PICK:
            return "PICK"
        return "CENTER"

    def update_fps(self, frame) -> None:
        import cv2

        now = time.monotonic()
        dt = now - self.last_time
        self.last_time = now
        if dt > 0:
            self.fps = 0.8 * self.fps + 0.2 * (1.0 / dt)

        cv2.putText(
            frame,
            f"FPS: {self.fps:.1f}",
            (12, 32),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.9,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )

    def update_target_info(self, target: Detection | None, stable: StableGrasp) -> None:
        self.class_value.setText("--" if target is None else target.label)
        lock_text = (
            f"锁定:{self.lock_status_text}\n"
            f"丢失:{self.lock_lost_frames}\n"
            f"允许切换:{'YES' if self.lock_switch_allowed else 'NO'}"
        )
        if stable.pose is not None:
            grip_text = (
                f"clear:{stable.pose.clear_side_count}\n"
                f"block:{stable.pose.blocked_pixels}\n"
                f"allow:{'YES' if stable.pose.grasp_allowed else 'NO'}"
            )
        else:
            grip_text = "clear:--\nblock:--\nallow:NO"
        self.coord_value.setText(
            f"{format_stable_grasp(stable)}\n"
            f"阶段:{self.stage_display_text()}\n"
            f"{lock_text}\n"
            f"{grip_text}"
        )
        self.update_bin_full_display()
        self.serial_value.setText(self.lower_controller.status_text)

    def to_pixmap(self, bgr_image):
        import cv2

        rgb = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        image = self.qt_gui.QImage(rgb.data, w, h, ch * w, self.qt_gui.QImage.Format_RGB888).copy()
        pixmap = self.qt_gui.QPixmap.fromImage(image)
        return pixmap.scaled(
            self.video_label.size(),
            self.qt_core.Qt.KeepAspectRatio,
            self.qt_core.Qt.FastTransformation,
        )

    def close(self) -> None:
        self.request_quit()

    def request_quit(self) -> None:
        if self._closing:
            return
        self._closing = True
        self.release()
        self.window.close()
        app = self.qt_widgets.QApplication.instance()
        if app is not None:
            app.quit()

    def is_exit_point(self, global_point) -> bool:
        if self.exit_btn is None:
            return False

        rect = self.exit_btn.rect()
        top_left = self.exit_btn.mapToGlobal(rect.topLeft())
        bottom_right = self.exit_btn.mapToGlobal(rect.bottomRight())
        global_rect = self.qt_core.QRect(top_left, bottom_right).adjusted(-40, -40, 40, 40)
        return global_rect.contains(global_point)

    def release(self) -> None:
        self._stop_alignment()
        if hasattr(self, "timer") and self.timer.isActive():
            self.timer.stop()
        if self.detector_pool is not None:
            self.detector_pool.close()
            self.detector_pool = None
        if self.cap is not None:
            self.cap.release()
            self.cap = None
        if self.lower_controller is not None:
            self.lower_controller.close()


def make_touch_click_filter(qt_core, quit_callback=None, is_exit_point=None):
    """备用函数：当前版本不再调用。

    原版本会消费 TouchBegin/TouchEnd，容易造成单指点击按钮无反应。
    保留此函数只是为了后续排查时备用，不建议在按钮上安装。
    """

    class TouchClickFilter(qt_core.QObject):
        def eventFilter(self, obj, event) -> bool:  # noqa: N802
            event_type = event.type()
            if event_type == qt_core.QEvent.TouchBegin:
                event.accept()
                return True

            if event_type == qt_core.QEvent.TouchEnd:
                if hasattr(obj, "click") and obj.isEnabled():
                    obj.click()
                    event.accept()
                    return True

                if quit_callback is not None and is_exit_point is not None:
                    point = _event_global_point(event)
                    if point is not None and is_exit_point(point):
                        quit_callback()
                        event.accept()
                        return True

                event.accept()
                return True

            if event_type == qt_core.QEvent.MouseButtonPress and quit_callback is not None and is_exit_point is not None:
                point = _event_global_point(event)
                if point is not None and is_exit_point(point):
                    quit_callback()
                    event.accept()
                    return True

            return super().eventFilter(obj, event)

    return TouchClickFilter()


def _event_global_point(event):
    if hasattr(event, "globalPos"):
        return event.globalPos()

    if hasattr(event, "touchPoints"):
        points = event.touchPoints()
        if points:
            point = points[0].screenPos()
            return point.toPoint() if hasattr(point, "toPoint") else point

    return None


def main() -> int:
    return run()


if __name__ == "__main__":
    raise SystemExit(main())
