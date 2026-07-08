#include "app_protocol.h"
#include <stddef.h>
#include <string.h>

#define LOWER_MAGIC0             0xAAU
#define LOWER_MAGIC1             0x55U
#define LOWER_HEADER_LEN         4U
#define LOWER_PICK_PAYLOAD_LEN   13U
#define LOWER_ALIGN_PAYLOAD_LEN  10U   /* ALIGN_MOVE/CALIB_MOVE: int32_t dx, int32_t dy, uint16_t step_hz。 */
#define LOWER_ALIGN_VEL_LEN      4U
#define LOWER_MAX_PAYLOAD_LEN    64U
#define LOWER_RX_RING_SIZE       256U
#define LOWER_TX_TIMEOUT_MS      50U

typedef enum
{
  PARSER_WAIT_MAGIC0 = 0,
  PARSER_WAIT_MAGIC1,
  PARSER_READ_HEADER,
  PARSER_READ_BODY
} LowerParser_State_t;

static UART_HandleTypeDef *lower_uart = NULL;
static uint8_t lower_rx_byte = 0U;
static volatile uint8_t lower_rx_ring[LOWER_RX_RING_SIZE];
static volatile uint16_t lower_rx_head = 0U;
static volatile uint16_t lower_rx_tail = 0U;
static volatile uint32_t lower_drop_count = 0U;

static LowerParser_State_t parser_state = PARSER_WAIT_MAGIC0;
static uint8_t parser_frame[LOWER_HEADER_LEN + LOWER_MAX_PAYLOAD_LEN + 2U];
static uint16_t parser_index = 0U;
static uint16_t parser_payload_len = 0U;
static uint16_t parser_body_len = 0U;

static volatile uint8_t pending_pick_valid = 0U;
static volatile uint8_t pending_control_valid = 0U;
static volatile uint8_t pending_align_vel_valid = 0U;
static volatile uint8_t pending_align_stop_valid = 0U;
static volatile uint8_t lower_accepting = 0U;
static LowerProtocol_PickRequest_t pending_pick;
static LowerProtocol_ControlRequest_t pending_control;
static LowerProtocol_AlignVelRequest_t pending_align_vel;
static uint8_t pending_align_stop_seq = 0U;
static uint32_t rx_frame_count = 0U;
static uint32_t crc_error_count = 0U;
static const char *protocol_status_text = "UART IDLE";

static uint16_t LowerProtocol_Crc16Modbus(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFFU;
  uint16_t i;
  uint8_t bit;

  for (i = 0U; i < len; ++i)
  {
    crc ^= data[i];
    for (bit = 0U; bit < 8U; ++bit)
    {
      if ((crc & 0x0001U) != 0U)
      {
        crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
      }
      else
      {
        crc >>= 1U;
      }
    }
  }

  return crc;
}

static uint16_t LowerProtocol_StrLenClamped(const char *message)
{
  uint16_t len = 0U;

  if (message == NULL)
  {
    return 0U;
  }

  while ((message[len] != '\0') && (len < LOWER_MAX_PAYLOAD_LEN))
  {
    ++len;
  }

  return len;
}

static float LowerProtocol_FloatLe(const uint8_t *bytes)
{
  uint32_t raw;
  float value;

  raw = ((uint32_t)bytes[0]) |
        ((uint32_t)bytes[1] << 8U) |
        ((uint32_t)bytes[2] << 16U) |
        ((uint32_t)bytes[3] << 24U);
  memcpy(&value, &raw, sizeof(value));
  return value;
}

static int16_t LowerProtocol_Int16Le(const uint8_t *bytes)
{
  return (int16_t)(((uint16_t)bytes[0]) |
                   ((uint16_t)bytes[1] << 8U));
}

static int32_t LowerProtocol_Int32Le(const uint8_t *bytes)
{
  uint32_t raw;

  raw = ((uint32_t)bytes[0]) |
        ((uint32_t)bytes[1] << 8U) |
        ((uint32_t)bytes[2] << 16U) |
        ((uint32_t)bytes[3] << 24U);

  return (int32_t)raw;
}

static uint16_t LowerProtocol_UInt16Le(const uint8_t *bytes)
{
  return (uint16_t)(((uint16_t)bytes[0]) |
                    ((uint16_t)bytes[1] << 8U));
}

static void LowerProtocol_ResetParser(void)
{
  parser_state = PARSER_WAIT_MAGIC0;
  parser_index = 0U;
  parser_payload_len = 0U;
  parser_body_len = 0U;
}

static void LowerProtocol_SendPayloadFrame(uint8_t seq,
                                           uint8_t cmd,
                                           const uint8_t *payload,
                                           uint16_t payload_len)
{
  uint8_t frame[2U + LOWER_HEADER_LEN + LOWER_MAX_PAYLOAD_LEN + 2U];
  uint16_t crc;
  uint16_t frame_len;

  if ((lower_uart == NULL) || (payload_len > LOWER_MAX_PAYLOAD_LEN))
  {
    return;
  }

  frame[0] = LOWER_MAGIC0;
  frame[1] = LOWER_MAGIC1;
  frame[2] = seq;
  frame[3] = cmd;
  frame[4] = (uint8_t)(payload_len & 0xFFU);
  frame[5] = (uint8_t)(payload_len >> 8U);

  if ((payload_len != 0U) && (payload != NULL))
  {
    memcpy(&frame[6], payload, payload_len);
  }

  crc = LowerProtocol_Crc16Modbus(&frame[2], (uint16_t)(LOWER_HEADER_LEN + payload_len));
  frame[6U + payload_len] = (uint8_t)(crc & 0xFFU);
  frame[7U + payload_len] = (uint8_t)(crc >> 8U);
  frame_len = (uint16_t)(2U + LOWER_HEADER_LEN + payload_len + 2U);

  (void)HAL_UART_Transmit(lower_uart, frame, frame_len, LOWER_TX_TIMEOUT_MS);
}

static void LowerProtocol_SendFrame(uint8_t seq, uint8_t cmd, const char *message)
{
  uint8_t frame[2U + LOWER_HEADER_LEN + LOWER_MAX_PAYLOAD_LEN + 2U];
  uint16_t payload_len = LowerProtocol_StrLenClamped(message);
  uint16_t crc;
  uint16_t frame_len;

  if (lower_uart == NULL)
  {
    return;
  }

  frame[0] = LOWER_MAGIC0;
  frame[1] = LOWER_MAGIC1;
  frame[2] = seq;
  frame[3] = cmd;
  frame[4] = (uint8_t)(payload_len & 0xFFU);
  frame[5] = (uint8_t)(payload_len >> 8U);

  if (payload_len != 0U)
  {
    memcpy(&frame[6], message, payload_len);
  }

  crc = LowerProtocol_Crc16Modbus(&frame[2], (uint16_t)(LOWER_HEADER_LEN + payload_len));
  frame[6U + payload_len] = (uint8_t)(crc & 0xFFU);
  frame[7U + payload_len] = (uint8_t)(crc >> 8U);
  frame_len = (uint16_t)(2U + LOWER_HEADER_LEN + payload_len + 2U);

  (void)HAL_UART_Transmit(lower_uart, frame, frame_len, LOWER_TX_TIMEOUT_MS);
}

static void LowerProtocol_HandleFrame(void)
{
  uint8_t seq = parser_frame[0];
  uint8_t cmd = parser_frame[1];
  const uint8_t *payload = &parser_frame[LOWER_HEADER_LEN];
  uint16_t crc_pos = (uint16_t)(LOWER_HEADER_LEN + parser_payload_len);
  uint16_t expected_crc = ((uint16_t)parser_frame[crc_pos]) |
                          ((uint16_t)parser_frame[crc_pos + 1U] << 8U);
  uint16_t actual_crc = LowerProtocol_Crc16Modbus(parser_frame,
                                                  (uint16_t)(LOWER_HEADER_LEN + parser_payload_len));

  if (expected_crc != actual_crc)
  {
    ++crc_error_count;
    protocol_status_text = "CRC ERR";
    return;
  }

  ++rx_frame_count;

  if ((cmd == LOWER_CMD_SORT_RESET) ||
      (cmd == LOWER_CMD_SORT_START) ||
      (cmd == LOWER_CMD_CALIB_START) ||
      (cmd == LOWER_CMD_CALIB_END) ||
      (cmd == LOWER_CMD_CALIB_Z_TOGGLE) ||
      (cmd == LOWER_CMD_CONVEYOR_REVERSE))
  {
    if (parser_payload_len != 0U)
    {
      LowerProtocol_SendNack(seq, "len");
      protocol_status_text = "NACK LEN";
      return;
    }

    pending_control.seq = seq;
    pending_control.cmd = cmd;
    pending_control.dx_steps = 0;
    pending_control.dy_steps = 0;
    pending_control.step_hz = 0U;
    pending_control_valid = 1U;
    protocol_status_text = "CTRL RX";
    return;
  }

  if (cmd == LOWER_CMD_ALIGN_VEL)
  {
    if (parser_payload_len != LOWER_ALIGN_VEL_LEN)
    {
      LowerProtocol_SendNack(seq, "len");
      protocol_status_text = "NACK LEN";
      return;
    }

    if ((lower_accepting == 0U) || (pending_control_valid != 0U) || (pending_pick_valid != 0U))
    {
      LowerProtocol_SendNack(seq, "busy");
      protocol_status_text = "NACK BUSY";
      return;
    }

    /*
     * 连续速度对中只保留最新速度，旧速度未被主循环取走时直接覆盖。
     * 这样可以避免 ELF2 发送频率高时堆积旧速度，导致滑台延迟跟随。
     */
    pending_align_vel.seq = seq;
    pending_align_vel.vx_hz = LowerProtocol_Int16Le(&payload[0]);
    pending_align_vel.vy_hz = LowerProtocol_Int16Le(&payload[2]);
    pending_align_vel_valid = 1U;
    protocol_status_text = "VEL RX";
    return;
  }

  if (cmd == LOWER_CMD_ALIGN_STOP)
  {
    if (parser_payload_len != 0U)
    {
      LowerProtocol_SendNack(seq, "len");
      protocol_status_text = "NACK LEN";
      return;
    }

    pending_align_stop_seq = seq;
    pending_align_stop_valid = 1U;
    pending_align_vel_valid = 0U;
    protocol_status_text = "STOP RX";
    return;
  }

  if ((cmd == LOWER_CMD_ALIGN_MOVE) || (cmd == LOWER_CMD_CALIB_MOVE))
  {
    if (parser_payload_len != LOWER_ALIGN_PAYLOAD_LEN)
    {
      LowerProtocol_SendNack(seq, "len");
      protocol_status_text = "NACK LEN";
      return;
    }

    if ((pending_control_valid != 0U) || (pending_pick_valid != 0U))
    {
      LowerProtocol_SendNack(seq, "busy");
      protocol_status_text = "NACK BUSY";
      return;
    }

    /*
     * ALIGN_MOVE 只允许自动分拣 READY 状态接收；CALIB_MOVE 需要在标定
     * READY 状态接收，此时 lower_accepting 为 0，所以不能在协议层统一拦截。
     * 具体状态合法性由 main.c 根据 cmd 判断。
     */
    if ((cmd == LOWER_CMD_ALIGN_MOVE) && (lower_accepting == 0U))
    {
      LowerProtocol_SendNack(seq, "busy");
      protocol_status_text = "NACK BUSY";
      return;
    }

    pending_control.seq = seq;
    pending_control.cmd = cmd;
    pending_control.dx_steps = LowerProtocol_Int32Le(&payload[0]);
    pending_control.dy_steps = LowerProtocol_Int32Le(&payload[4]);
    pending_control.step_hz = LowerProtocol_UInt16Le(&payload[8]);
    pending_control_valid = 1U;
    protocol_status_text = (cmd == LOWER_CMD_CALIB_MOVE) ? "CAL MOVE RX" : "ALIGN RX";
    return;
  }

  if (cmd != LOWER_CMD_PICK_SEQUENCE)
  {
    LowerProtocol_SendNack(seq, "bad_cmd");
    protocol_status_text = "NACK CMD";
    return;
  }

  if (parser_payload_len != LOWER_PICK_PAYLOAD_LEN)
  {
    LowerProtocol_SendNack(seq, "len");
    protocol_status_text = "NACK LEN";
    return;
  }

  if (payload[0] > LOWER_OBJ_LI)
  {
    LowerProtocol_SendNack(seq, "bad_type");
    protocol_status_text = "NACK TYPE";
    return;
  }

  if (lower_accepting == 0U)
  {
    LowerProtocol_SendNack(seq, "busy");
    protocol_status_text = "NACK BUSY";
    return;
  }

  if (pending_pick_valid != 0U)
  {
    LowerProtocol_SendNack(seq, "busy");
    protocol_status_text = "NACK BUSY";
    return;
  }

  pending_pick.seq = seq;
  pending_pick.object_type = payload[0];
  pending_pick.x = LowerProtocol_FloatLe(&payload[1]);
  pending_pick.y = LowerProtocol_FloatLe(&payload[5]);
  pending_pick.yaw_deg = LowerProtocol_FloatLe(&payload[9]);
  pending_pick_valid = 1U;
  protocol_status_text = "PICK RX";
}

static void LowerProtocol_ParseByte(uint8_t byte)
{
  switch (parser_state)
  {
    case PARSER_WAIT_MAGIC0:
      if (byte == LOWER_MAGIC0)
      {
        parser_state = PARSER_WAIT_MAGIC1;
      }
      break;

    case PARSER_WAIT_MAGIC1:
      if (byte == LOWER_MAGIC1)
      {
        parser_index = 0U;
        parser_state = PARSER_READ_HEADER;
      }
      else if (byte != LOWER_MAGIC0)
      {
        parser_state = PARSER_WAIT_MAGIC0;
      }
      break;

    case PARSER_READ_HEADER:
      parser_frame[parser_index++] = byte;
      if (parser_index >= LOWER_HEADER_LEN)
      {
        parser_payload_len = ((uint16_t)parser_frame[2]) |
                             ((uint16_t)parser_frame[3] << 8U);
        if (parser_payload_len > LOWER_MAX_PAYLOAD_LEN)
        {
          protocol_status_text = "LEN ERR";
          LowerProtocol_ResetParser();
          break;
        }

        parser_body_len = (uint16_t)(parser_payload_len + 2U);
        parser_state = PARSER_READ_BODY;
      }
      break;

    case PARSER_READ_BODY:
      parser_frame[parser_index++] = byte;
      if (parser_index >= (uint16_t)(LOWER_HEADER_LEN + parser_body_len))
      {
        LowerProtocol_HandleFrame();
        LowerProtocol_ResetParser();
      }
      break;

    default:
      LowerProtocol_ResetParser();
      break;
  }
}

static void LowerProtocol_PushRxByte(uint8_t byte)
{
  uint16_t next_head = (uint16_t)((lower_rx_head + 1U) % LOWER_RX_RING_SIZE);

  if (next_head == lower_rx_tail)
  {
    ++lower_drop_count;
    return;
  }

  lower_rx_ring[lower_rx_head] = byte;
  lower_rx_head = next_head;
}

static uint8_t LowerProtocol_PopRxByte(uint8_t *byte)
{
  if (lower_rx_head == lower_rx_tail)
  {
    return 0U;
  }

  *byte = lower_rx_ring[lower_rx_tail];
  lower_rx_tail = (uint16_t)((lower_rx_tail + 1U) % LOWER_RX_RING_SIZE);
  return 1U;
}

void LowerProtocol_Init(UART_HandleTypeDef *huart)
{
  lower_uart = huart;
  lower_rx_head = 0U;
  lower_rx_tail = 0U;
  lower_drop_count = 0U;
  pending_pick_valid = 0U;
  pending_control_valid = 0U;
  pending_align_vel_valid = 0U;
  pending_align_stop_valid = 0U;
  lower_accepting = 0U;
  rx_frame_count = 0U;
  crc_error_count = 0U;
  protocol_status_text = "UART READY";
  LowerProtocol_ResetParser();

  if (lower_uart != NULL)
  {
    (void)HAL_UART_Receive_IT(lower_uart, &lower_rx_byte, 1U);
  }
}

void LowerProtocol_Task(void)
{
  uint8_t byte;

  while (LowerProtocol_PopRxByte(&byte) != 0U)
  {
    LowerProtocol_ParseByte(byte);
  }
}

void LowerProtocol_SetAccepting(uint8_t accepting)
{
  lower_accepting = (accepting != 0U) ? 1U : 0U;
}

uint8_t LowerProtocol_GetPickRequest(LowerProtocol_PickRequest_t *request)
{
  if ((request == NULL) || (pending_pick_valid == 0U))
  {
    return 0U;
  }

  *request = pending_pick;
  pending_pick_valid = 0U;
  return 1U;
}

uint8_t LowerProtocol_GetControlRequest(LowerProtocol_ControlRequest_t *request)
{
  if ((request == NULL) || (pending_control_valid == 0U))
  {
    return 0U;
  }

  *request = pending_control;
  pending_control_valid = 0U;
  return 1U;
}

uint8_t LowerProtocol_GetAlignVelRequest(LowerProtocol_AlignVelRequest_t *request)
{
  if ((request == NULL) || (pending_align_vel_valid == 0U))
  {
    return 0U;
  }

  *request = pending_align_vel;
  pending_align_vel_valid = 0U;
  return 1U;
}

uint8_t LowerProtocol_GetAlignStopRequest(uint8_t *seq)
{
  if ((seq == NULL) || (pending_align_stop_valid == 0U))
  {
    return 0U;
  }

  *seq = pending_align_stop_seq;
  pending_align_stop_valid = 0U;
  pending_align_vel_valid = 0U;
  return 1U;
}

void LowerProtocol_ClearPickRequest(void)
{
  pending_pick_valid = 0U;
}

void LowerProtocol_ClearAlignRequests(void)
{
  pending_align_vel_valid = 0U;
  pending_align_stop_valid = 0U;
}

void LowerProtocol_SendAck(uint8_t seq, const char *message)
{
  LowerProtocol_SendFrame(seq, LOWER_CMD_ACK, message);
}

void LowerProtocol_SendNack(uint8_t seq, const char *message)
{
  LowerProtocol_SendFrame(seq, LOWER_CMD_NACK, message);
}

void LowerProtocol_SendDone(uint8_t seq, const char *message)
{
  LowerProtocol_SendFrame(seq, LOWER_CMD_PICK_DONE, message);
}


void LowerProtocol_SendBinFullStatus(uint8_t full_mask)
{
  uint8_t payload[1];

  payload[0] = (uint8_t)(full_mask & 0x1FU);
  LowerProtocol_SendPayloadFrame(0U, LOWER_CMD_BIN_FULL_STATUS, payload, 1U);
}

const char *LowerProtocol_GetStatusText(void)
{
  return protocol_status_text;
}

uint32_t LowerProtocol_GetRxFrameCount(void)
{
  return rx_frame_count;
}

uint32_t LowerProtocol_GetCrcErrorCount(void)
{
  return crc_error_count;
}

uint32_t LowerProtocol_GetDropCount(void)
{
  return lower_drop_count;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if ((lower_uart != NULL) && (huart == lower_uart))
  {
    LowerProtocol_PushRxByte(lower_rx_byte);
    (void)HAL_UART_Receive_IT(lower_uart, &lower_rx_byte, 1U);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if ((lower_uart != NULL) && (huart == lower_uart))
  {
    (void)HAL_UART_Receive_IT(lower_uart, &lower_rx_byte, 1U);
  }
}
