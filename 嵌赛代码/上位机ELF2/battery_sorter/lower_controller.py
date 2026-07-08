from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
import struct
import time

from battery_sorter.grasp import GraspPose, normalize_battery_yaw_for_stm32


MAGIC = b"\xAA\x55"  # 串口帧头，用于从字节流中同步一帧数据。
FRAME_HEADER_FORMAT = "<BBH"  # 帧头格式：seq(uint8)、cmd(uint8)、payload_len(uint16)。
FRAME_HEADER_SIZE = struct.calcsize(FRAME_HEADER_FORMAT)  # 不含 MAGIC 的帧头长度，单位字节。
FRAME_PREFIX_SIZE = len(MAGIC) + FRAME_HEADER_SIZE  # MAGIC 加帧头的总长度，单位字节。
CMD_ACK = 0x01  # 下位机确认收到命令。
CMD_NACK = 0x02  # 下位机拒绝命令，payload 为原因。
CMD_PICK_SEQUENCE = 0x14  # 上位机发送一次完整抓取任务。
CMD_PICK_DONE = 0x15  # 下位机通知当前任务完成。
CMD_SORT_RESET = 0x16  # 上位机请求停止分拣并回到复位点。
CMD_SORT_START = 0x17  # 上位机请求到启动点并开始分拣。
CMD_ALIGN_VEL = 0x18  # 上位机请求下位机进入/更新 XY 连续速度对中。
CMD_ALIGN_STOP = 0x19  # 上位机请求下位机停止 XY 连续速度对中。
CMD_ALIGN_MOVE = 0x1A  # 固定 XY 偏移移动，等待 ACK/DONE 后再抓取。
CMD_CALIB_START = 0x1B  # 夹爪落点标定开始：下位机到启动位后 Z 下降到标定高度。
CMD_CALIB_MOVE = 0x1C  # 夹爪落点标定 XY 相对移动，payload 同 ALIGN_MOVE。
CMD_CALIB_END = 0x1D  # 夹爪落点标定结束。
CMD_CALIB_Z_TOGGLE = 0x1E  # 夹爪落点标定 Z 轴在 0 与抓取高度之间切换。
CMD_CONVEYOR_REVERSE = 0x1F  # 手动传送带反转一次。
CMD_BIN_FULL_STATUS = 0x20  # 下位机主动上报 5 个仓库满仓状态，payload 为 1 字节 bitmask。
MAX_PAYLOAD_LEN = 64  # 单帧 payload 最大长度，避免异常长度撑爆缓冲区。
DEFAULT_SERIAL_PORT = "/dev/ttyS9"  # ELF2 默认串口设备名，现场按实际接线修改。
DEFAULT_BAUDRATE = 115200  # 串口波特率，需要和 STM32 USART 配置一致。
DEFAULT_ACK_TIMEOUT_S = 0.5  # 等待 ACK 的超时时间，单位秒。
DEFAULT_DONE_TIMEOUT_S = 30.0  # 等待 DONE 的超时时间，单位秒。

OBJ_TYPE_AA = 0  # AA 电池类型编号。
OBJ_TYPE_AAA = 1  # AAA 电池类型编号。
OBJ_TYPE_9V = 2  # 9V 方块电池类型编号。
OBJ_TYPE_LI = 3  # 锂电池类型编号。
PICK_SEQUENCE_PAYLOAD_FORMAT = "<Bfff"  # 抓取 payload：类型、X、Y、角度。
PICK_SEQUENCE_PAYLOAD_SIZE = struct.calcsize(PICK_SEQUENCE_PAYLOAD_FORMAT)  # 抓取 payload 字节数。
ALIGN_MOVE_PAYLOAD_FORMAT = "<iiH"  # 固定偏移 payload：dx(int32)、dy(int32)、速度(uint16)。
ALIGN_MOVE_PAYLOAD_SIZE = struct.calcsize(ALIGN_MOVE_PAYLOAD_FORMAT)  # 固定偏移 payload 字节数。
ALIGN_VEL_PAYLOAD_FORMAT = "<hh"  # 连续对中 payload：vx(int16)、vy(int16)，单位 STEP/s。
ALIGN_VEL_PAYLOAD_SIZE = struct.calcsize(ALIGN_VEL_PAYLOAD_FORMAT)  # 连续对中 payload 字节数。


@dataclass(frozen=True)
class MotionCalibration:
    """相机像素到滑台坐标的线性标定。

    enabled=False 时，上位机先发送像素坐标，flags 不置位；现场完成标定后，
    把 enabled 改为 True，并填写图像中心对应的滑台坐标和像素比例。
    """

    enabled: bool = False  # 是否启用相机到滑台坐标的线性标定。
    image_width_px: int = 640  # 标定时使用的图像宽度，单位像素。
    image_height_px: int = 480  # 标定时使用的图像高度，单位像素。
    x_mm_at_image_center: float = 0.0  # 图像中心对应的滑台 X 坐标，单位 mm。
    y_mm_at_image_center: float = 0.0  # 图像中心对应的滑台 Y 坐标，单位 mm。
    mm_per_px_x: float = 1.0  # X 方向每个像素对应的实际距离，单位 mm/px。
    mm_per_px_y: float = 1.0  # Y 方向每个像素对应的实际距离，单位 mm/px。


@dataclass(frozen=True)
class PickCommand:
    object_type: int  # 电池类型编号，和 STM32 端 LOWER_OBJ_* 保持一致。
    x: float  # 发送给 STM32 的 X 坐标，标定后为滑台坐标，未标定时为像素坐标。
    y: float  # 发送给 STM32 的 Y 坐标，标定后为滑台坐标，未标定时为像素坐标。
    yaw_deg: float  # 夹爪旋转角度，单位度。


@dataclass(frozen=True)
class ControllerConfig:
    port: str = DEFAULT_SERIAL_PORT  # 串口设备名，例如 ELF2 上的 /dev/ttyS9。
    baudrate: int = DEFAULT_BAUDRATE  # 串口波特率，需要与 STM32 一致。
    ack_timeout_s: float = DEFAULT_ACK_TIMEOUT_S  # ACK 等待超时时间，单位秒。
    done_timeout_s: float = DEFAULT_DONE_TIMEOUT_S  # DONE 等待超时时间，单位秒。
    calibration: MotionCalibration = field(default_factory=MotionCalibration)  # 视觉到滑台坐标标定参数。


class LowerController:
    """STM32 下位机串口通信。

    当前只实现稳定抓取序列的发送：上位机把类别、目标坐标和夹爪角度打包成
    PICK_SEQUENCE 帧。STM32 校验成功后先返回同 seq 的 ACK，完整抓取投放结束
    后再返回 DONE；执行失败或参数非法时返回 NACK。STM32 端根据类别选择
    z 深度、夹爪开口和分类盒位置，不需要上位机发送这些机械参数。
    串口收发全部做成短时间非阻塞轮询，避免卡住摄像头和 Qt 界面刷新。

    协议结构：MAGIC + seq + cmd + len + payload + crc16
    PICK_SEQUENCE payload:
    object_type(uint8) + x(float32) + y(float32) + yaw_deg(float32)
    """

    def __init__(self, config: ControllerConfig) -> None:
        self.config = config
        self._serial = None
        self._seq = 0
        self._rx_buffer = bytearray()
        self._waiting_seq: int | None = None
        self._waiting_since = 0.0
        self._active_seq: int | None = None
        self._active_since = 0.0
        self._active_cmd: int | None = None
        self._realtime_seq: int | None = None  # 连续速度对中命令只看最近一帧 ACK/NACK，不进入 busy。
        self._realtime_cmd: int | None = None  # 最近一帧实时命令的 cmd，用于记录实时 NACK。
        self.last_done_cmd: int | None = None  # 最近一次收到 DONE 的命令，用于 UI 串联偏移和抓取。
        self.done_event_id = 0  # 每收到一个有效 DONE 递增，供 UI 精确消费一次完成事件。
        self.last_error_cmd: int | None = None  # 最近一次收到 NACK/超时的命令。
        self.last_error_message = ""  # 最近一次 NACK/超时的文本原因，例如 range。
        self.bin_full_mask = 0  # 5 个电池仓满仓状态 bitmask：bit0~bit4 对应 AA/AAA/9V/锂电/危险。
        self.bin_full_event_id = 0  # 每收到一次满仓状态帧递增，供 UI 刷新。
        self.sorting_enabled = False
        self.status_text = "串口: 未连接"

        try:
            import serial
        except ImportError:
            self.status_text = "串口: 未安装 pyserial"
            return

        try:
            # timeout=0 表示 read 非阻塞，主循环可以每帧 poll_ack 一次。
            self._serial = serial.Serial(
                config.port,
                config.baudrate,
                timeout=0,
                write_timeout=0.2,
            )
            self.status_text = f"串口: 已连接 {config.port}"
        except Exception as exc:
            self.status_text = f"串口: 打开失败 {exc}"
            self._serial = None

    @property
    def is_connected(self) -> bool:
        return self._serial is not None

    @property
    def is_waiting_ack(self) -> bool:
        return self._waiting_seq is not None

    @property
    def is_busy(self) -> bool:
        return self._waiting_seq is not None or self._active_seq is not None

    def send_grasp(
        self,
        pose: GraspPose,
        object_type: int = OBJ_TYPE_AA,
        image_shape: tuple[int, int] | None = None,
    ) -> bool:
        """发送一条抓取命令。

        payload 使用小端字节序。
        上位机只发送类别、x/y 坐标和夹爪旋转角，STM32 端根据类别使用固定
        z 值和夹爪开口。
        """
        if self._serial is None:
            return False
        if self.is_busy:
            self.status_text = "串口: 下位机执行中"
            return False

        seq = self._next_seq()
        command = self._build_pick_command(pose, object_type, image_shape)
        payload = self._build_pick_payload(command)
        frame = build_frame(seq, CMD_PICK_SEQUENCE, payload)

        try:
            self._serial.write(frame)
            self._serial.flush()
        except Exception as exc:
            self.status_text = f"串口: 发送失败 {exc}"
            self._waiting_seq = None
            self._active_seq = None
            self._active_cmd = None
            self._realtime_seq = None
            self._realtime_cmd = None
            return False

        self._waiting_seq = seq
        self._waiting_since = time.monotonic()
        self._active_seq = seq
        self._active_since = self._waiting_since
        self._active_cmd = CMD_PICK_SEQUENCE
        self.last_done_cmd = None
        self.last_error_cmd = None
        self.last_error_message = ""
        self.status_text = f"串口: 已发送 seq={seq}"
        return True

    def send_reset(self) -> bool:
        self.sorting_enabled = False
        return self._send_control(CMD_SORT_RESET, "复位")

    def send_start(self) -> bool:
        self.sorting_enabled = False
        return self._send_control(CMD_SORT_START, "启动")

    def send_align_move(self, dx_steps: int, dy_steps: int, step_hz: int) -> bool:
        """发送一次固定 XY 偏移移动命令。

        dx_steps、dy_steps 是相对当前位置的夹爪落点修正量，不做视觉闭环。
        该命令会占用 busy，必须等待 STM32 返回 DONE。
        """
        if self._serial is None:
            return False
        if self.is_busy:
            self.status_text = "串口: 下位机执行中"
            return False

        # ALIGN_MOVE 协议为 int32 dx/dy，但下位机软件行程是 0~112000 step，
        # 因此相对偏移按单轴最大行程限幅，避免 STM32 端直接 range 拒绝。
        dx_steps = max(-112000, min(112000, int(dx_steps)))
        dy_steps = max(-112000, min(112000, int(dy_steps)))
        step_hz = max(1, min(65535, int(step_hz)))
        payload = struct.pack(ALIGN_MOVE_PAYLOAD_FORMAT, dx_steps, dy_steps, step_hz)

        return self._send_payload_command(CMD_ALIGN_MOVE, payload, "偏移")


    def send_calib_start(self) -> bool:
        """进入夹爪落点标定：下位机先到启动待机位，再下降 Z 到标定高度。"""
        self.sorting_enabled = False
        return self._send_payload_command(CMD_CALIB_START, b"", "标定开始")

    def send_calib_move(self, dx_steps: int, dy_steps: int, step_hz: int) -> bool:
        """标定模式下的 XY 相对移动。Z 保持在标定高度不动。"""
        if self._serial is None:
            return False
        if self.is_busy:
            self.status_text = "串口: 下位机执行中"
            return False

        dx_steps = max(-112000, min(112000, int(dx_steps)))
        dy_steps = max(-112000, min(112000, int(dy_steps)))
        step_hz = max(1, min(65535, int(step_hz)))
        payload = struct.pack(ALIGN_MOVE_PAYLOAD_FORMAT, dx_steps, dy_steps, step_hz)
        return self._send_payload_command(CMD_CALIB_MOVE, payload, "标定移动")

    def send_calib_end(self) -> bool:
        """结束夹爪落点标定。通常返回主界面时会直接发送 reset。"""
        self.sorting_enabled = False
        return self._send_payload_command(CMD_CALIB_END, b"", "标定结束")

    def send_calib_z_toggle(self) -> bool:
        """标定模式下让 Z 轴在顶部 0 与抓取高度之间切换。"""
        if self._serial is None:
            return False
        if self.is_busy:
            self.status_text = "串口: 下位机执行中"
            return False
        return self._send_payload_command(CMD_CALIB_Z_TOGGLE, b"", "标定Z")

    def send_conveyor_reverse(self) -> bool:
        """手动让传送带反转一次。实际步数由 STM32 端固定为 800 steps。"""
        if self._serial is None:
            return False
        if self.is_busy:
            self.status_text = "串口: 下位机执行中"
            return False
        return self._send_payload_command(CMD_CONVEYOR_REVERSE, b"", "分拣")

    def send_align_velocity(self, vx_hz: int, vy_hz: int) -> bool:
        """发送一次 XY 连续速度对中命令。

        vx_hz、vy_hz 是 X/Y 轴速度，单位 STEP/s，正负表示方向。
        该命令属于实时刷新命令：发送后不设置 is_busy，也不等待 DONE。
        这样上位机可以每 30~50 ms 持续更新速度，避免原来 ALIGN_MOVE
        每段移动都要启动、停止、等待 DONE 造成的顿挫。
        """
        if self._serial is None:
            return False
        if self.is_busy:
            self.status_text = "串口: 下位机执行中"
            return False

        vx_hz = max(-32768, min(32767, int(vx_hz)))
        vy_hz = max(-32768, min(32767, int(vy_hz)))
        payload = struct.pack(ALIGN_VEL_PAYLOAD_FORMAT, vx_hz, vy_hz)
        return self._send_realtime_command(CMD_ALIGN_VEL, payload, f"对中 vx={vx_hz} vy={vy_hz}")

    def send_align_stop(self) -> bool:
        """停止 XY 连续速度对中。

        停止命令同样不进入 busy；停止后上位机等待目标稳定，再发送抓取任务。
        """
        if self._serial is None:
            return False
        return self._send_realtime_command(CMD_ALIGN_STOP, b"", "停止")

    def _send_realtime_command(self, cmd: int, payload: bytes, label: str) -> bool:
        if self._serial is None:
            return False

        seq = self._next_seq()
        frame = build_frame(seq, cmd, payload)

        try:
            self._serial.write(frame)
            self._serial.flush()
        except Exception as exc:
            self.status_text = f"串口: {label}发送失败 {exc}"
            self._realtime_seq = None
            self._realtime_cmd = None
            return False

        self._realtime_seq = seq
        self._realtime_cmd = cmd
        self.status_text = f"串口: 已发送{label} seq={seq}"
        return True

    def _send_control(self, cmd: int, label: str) -> bool:
        return self._send_payload_command(cmd, b"", label)

    def _send_payload_command(self, cmd: int, payload: bytes, label: str) -> bool:
        if self._serial is None:
            return False

        seq = self._next_seq()
        frame = build_frame(seq, cmd, payload)

        try:
            self._serial.write(frame)
            self._serial.flush()
        except Exception as exc:
            self.status_text = f"串口: {label}发送失败 {exc}"
            self._waiting_seq = None
            self._active_seq = None
            self._active_cmd = None
            self._realtime_seq = None
            self._realtime_cmd = None
            return False

        self._waiting_seq = seq
        self._waiting_since = time.monotonic()
        self._active_seq = seq
        self._active_since = self._waiting_since
        self._active_cmd = cmd
        self._realtime_seq = None
        self._realtime_cmd = None
        self.last_done_cmd = None
        self.last_error_cmd = None
        self.last_error_message = ""
        self.status_text = f"串口: 已发送{label} seq={seq}"
        return True

    def _build_pick_command(
        self,
        pose: GraspPose,
        object_type: int,
        image_shape: tuple[int, int] | None,
    ) -> PickCommand:
        calibration = self.config.calibration

        if calibration.enabled:
            image_h, image_w = image_shape or (calibration.image_height_px, calibration.image_width_px)
            x = calibration.x_mm_at_image_center + (pose.x_px - image_w / 2.0) * calibration.mm_per_px_x
            y = calibration.y_mm_at_image_center + (pose.y_px - image_h / 2.0) * calibration.mm_per_px_y
        else:
            # 未标定时先发像素坐标，便于 STM32 串口联调和现场记录标定点。
            x = pose.x_px
            y = pose.y_px

        return PickCommand(
            object_type=int(object_type) & 0xFF,
            x=float(x),
            y=float(y),
            yaw_deg=normalize_battery_yaw_for_stm32(pose.angle_deg),
        )

    def _build_pick_payload(self, command: PickCommand) -> bytes:
        return struct.pack(
            PICK_SEQUENCE_PAYLOAD_FORMAT,
            command.object_type,
            command.x,
            command.y,
            command.yaw_deg,
        )

    def poll_ack(self) -> None:
        """读取 STM32 返回帧并更新状态。

        这个函数可以每帧调用一次。没有数据时立即返回；收到 ACK/NACK 或超时
        时只更新状态文本，不在这里做机械动作决策。
        """
        if self._serial is None:
            return

        self._read_available_bytes()
        now = time.monotonic()
        for seq, cmd, payload in parse_frames(self._rx_buffer):
            # 满仓状态是 STM32 主动上报的异步状态帧，不要求 seq 匹配当前命令。
            # 只更新 UI 状态，不 ACK、不 DONE、不影响当前运动流程。
            if cmd == CMD_BIN_FULL_STATUS:
                if len(payload) >= 1:
                    self.bin_full_mask = int(payload[0]) & 0x1F
                    self.bin_full_event_id += 1
                    self.status_text = f"串口: 仓满状态 0x{self.bin_full_mask:02X}"
                continue

            is_current = seq == self._waiting_seq or seq == self._active_seq or seq == self._realtime_seq
            if not is_current:
                continue

            if cmd == CMD_ACK:
                message = _payload_text(payload)
                if seq == self._waiting_seq:
                    self._waiting_seq = None
                    self.status_text = f"串口: 执行中 {message}".rstrip()
                elif seq == self._realtime_seq:
                    # 连续速度对中 ACK 只更新状态，不改变 is_busy。
                    self.status_text = f"串口: 实时 {message}".rstrip()
                    self._realtime_seq = None
                    self._realtime_cmd = None
                continue

            if cmd == CMD_NACK:
                message = _payload_text(payload)
                self.status_text = f"串口: NACK {message}".rstrip()
                if seq == self._realtime_seq:
                    self.last_error_cmd = self._realtime_cmd
                    self.last_error_message = message
                    self._realtime_seq = None
                    self._realtime_cmd = None
                    return
                self.last_error_cmd = self._active_cmd
                self.last_error_message = message
                self._waiting_seq = None
                self._active_seq = None
                self._active_cmd = None
                self._realtime_seq = None
                self._realtime_cmd = None
                return

            if cmd == CMD_PICK_DONE:
                message = _payload_text(payload)
                if seq == self._realtime_seq:
                    # ALIGN_STOP 是实时命令，STM32 返回 DONE 只表示速度模式已停，
                    # 不应该误触发 UI 的普通 DONE 状态机。
                    self.status_text = f"串口: 实时完成 {message}".rstrip()
                    self._realtime_seq = None
                    self._realtime_cmd = None
                    continue

                self.last_done_cmd = self._active_cmd
                self.done_event_id += 1
                self.last_error_cmd = None
                self.last_error_message = ""
                if self._active_cmd == CMD_SORT_START:
                    self.sorting_enabled = True
                elif self._active_cmd == CMD_SORT_RESET:
                    self.sorting_enabled = False
                self.status_text = f"串口: DONE {message}".rstrip()
                self._waiting_seq = None
                self._active_seq = None
                self._active_cmd = None
                self._realtime_seq = None
                self._realtime_cmd = None
                return

        if self._waiting_seq is not None:
            elapsed = now - self._waiting_since
            if elapsed > self.config.ack_timeout_s:
                self._waiting_seq = None
                self.status_text = "串口: ACK 超时，等待 DONE"

        if self._active_seq is not None:
            elapsed = now - self._active_since
            if elapsed > self.config.done_timeout_s:
                self.status_text = "串口: DONE 超时"
                self.last_error_cmd = self._active_cmd
                self.last_error_message = "timeout"
                self._waiting_seq = None
                self._active_seq = None
                self._active_cmd = None
                self._realtime_seq = None
                self._realtime_cmd = None

    def close(self) -> None:
        if self._serial is None:
            return

        try:
            self._serial.close()
        finally:
            self._serial = None
            self._realtime_seq = None
            self._realtime_cmd = None
            self.status_text = "串口: 已关闭"

    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFF
        return self._seq

    def _read_available_bytes(self) -> None:
        try:
            count = int(getattr(self._serial, "in_waiting", 0))
            if count <= 0:
                return
            self._rx_buffer.extend(self._serial.read(count))
        except Exception as exc:
            self.status_text = f"串口: 读取失败 {exc}"


def build_frame(seq: int, cmd: int, payload: bytes) -> bytes:
    header = struct.pack(FRAME_HEADER_FORMAT, seq & 0xFF, cmd & 0xFF, len(payload))
    crc = crc16_modbus(header + payload)
    return MAGIC + header + payload + struct.pack("<H", crc)


def parse_frames(buffer: bytearray) -> list[tuple[int, int, bytes]]:
    """从接收缓冲区解析完整帧。

    串口是字节流，可能从任意位置开始收到数据，所以解析时先找帧头；
    CRC 不对或长度异常时丢掉一个字节重新同步。
    """
    frames: list[tuple[int, int, bytes]] = []

    while True:
        magic_index = buffer.find(MAGIC)
        if magic_index < 0:
            buffer.clear()
            return frames
        if magic_index > 0:
            del buffer[:magic_index]

        if len(buffer) < len(MAGIC) + FRAME_HEADER_SIZE + 2:
            return frames

        seq, cmd, payload_len = struct.unpack_from(FRAME_HEADER_FORMAT, buffer, len(MAGIC))
        if payload_len > MAX_PAYLOAD_LEN:
            del buffer[0]
            continue

        if cmd == CMD_PICK_SEQUENCE and payload_len != PICK_SEQUENCE_PAYLOAD_SIZE:
            del buffer[0]
            continue

        frame_len = len(MAGIC) + FRAME_HEADER_SIZE + payload_len + 2
        if len(buffer) < frame_len:
            return frames

        crc_start = len(MAGIC)
        crc_end = len(MAGIC) + FRAME_HEADER_SIZE + payload_len
        expected_crc = struct.unpack_from("<H", buffer, crc_end)[0]
        actual_crc = crc16_modbus(bytes(buffer[crc_start:crc_end]))
        if expected_crc != actual_crc:
            del buffer[0]
            continue

        payload = bytes(buffer[len(MAGIC) + FRAME_HEADER_SIZE : len(MAGIC) + FRAME_HEADER_SIZE + payload_len])
        frames.append((seq, cmd, payload))
        del buffer[:frame_len]


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def _payload_text(payload: bytes) -> str:
    if not payload:
        return ""
    return payload.decode("utf-8", errors="replace")
