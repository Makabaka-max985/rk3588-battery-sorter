#ifndef __APP_PROTOCOL_H__
#define __APP_PROTOCOL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define LOWER_CMD_ACK            0x01U  /* 下位机已接收命令并开始处理。 */
#define LOWER_CMD_NACK           0x02U  /* 下位机拒绝命令，payload 为错误原因。 */
#define LOWER_CMD_PICK_SEQUENCE  0x14U  /* 上位机下发一次完整抓取任务。 */
#define LOWER_CMD_PICK_DONE      0x15U  /* 下位机通知一次任务执行完成。 */
#define LOWER_CMD_SORT_RESET     0x16U  /* 上位机请求停止分拣并回到复位点。 */
#define LOWER_CMD_SORT_START     0x17U  /* 上位机请求移动到启动点并允许分拣。 */
#define LOWER_CMD_ALIGN_VEL      0x18U  /* 上位机请求视觉连续对中速度控制，payload 为 vx/vy。 */
#define LOWER_CMD_ALIGN_STOP     0x19U  /* 上位机请求停止视觉连续对中速度控制。 */
#define LOWER_CMD_ALIGN_MOVE     0x1AU  /* 固定 XY 偏移移动，payload 为 dx/dy/step_hz。 */
#define LOWER_CMD_CALIB_START    0x1BU  /* 夹爪落点标定开始：到启动位后 Z 下降到标定高度。 */
#define LOWER_CMD_CALIB_MOVE     0x1CU  /* 夹爪落点标定 XY 相对移动，payload 同 ALIGN_MOVE。 */
#define LOWER_CMD_CALIB_END      0x1DU  /* 夹爪落点标定结束。 */
#define LOWER_CMD_CALIB_Z_TOGGLE 0x1EU  /* 夹爪落点标定 Z 轴在 0 与抓取高度之间切换。 */
#define LOWER_CMD_CONVEYOR_REVERSE 0x1FU /* 手动传送带反转一次。 */
#define LOWER_CMD_BIN_FULL_STATUS  0x20U /* 下位机主动上报五路电池仓满仓状态，payload 为 1 字节 bitmask。 */

#define LOWER_OBJ_AA             0U     /* AA 电池类型编号。 */
#define LOWER_OBJ_AAA            1U     /* AAA 电池类型编号。 */
#define LOWER_OBJ_9V             2U     /* 9V 方块电池类型编号。 */
#define LOWER_OBJ_LI             3U     /* 锂电池类型编号。 */

typedef struct
{
  uint8_t seq;          /* 上位机命令序号，用于 ACK/DONE 对应。 */
  uint8_t object_type;  /* 电池类型编号，范围 LOWER_OBJ_AA ~ LOWER_OBJ_LI。 */
  float x;              /* 上位机发送的 X 坐标，按项目标定解释。 */
  float y;              /* 上位机发送的 Y 坐标，按项目标定解释。 */
  float yaw_deg;        /* 电池抓取角度，单位度。 */
} LowerProtocol_PickRequest_t;

typedef struct
{
  uint8_t seq;          /* 上位机控制命令序号，用于 ACK/DONE 对应。 */
  uint8_t cmd;          /* 控制命令码：复位、启动或 ALIGN_MOVE。 */
  int32_t dx_steps;     /* X 轴相对移动步数，仅 ALIGN_MOVE 使用，单位 STEP。 */
  int32_t dy_steps;     /* Y 轴相对移动步数，仅 ALIGN_MOVE 使用，单位 STEP。 */
  uint16_t step_hz;     /* ALIGN_MOVE / CALIB_MOVE 的移动速度，单位 STEP/s。 */
} LowerProtocol_ControlRequest_t;

typedef struct
{
  uint8_t seq;          /* 上位机连续对中命令序号，用于 ACK 对应。 */
  int16_t vx_hz;        /* X 轴速度，单位 STEP/s，正负表示方向。 */
  int16_t vy_hz;        /* Y 轴速度，单位 STEP/s，正负表示方向。 */
} LowerProtocol_AlignVelRequest_t;

void LowerProtocol_Init(UART_HandleTypeDef *huart);
void LowerProtocol_Task(void);
void LowerProtocol_SetAccepting(uint8_t accepting);
uint8_t LowerProtocol_GetPickRequest(LowerProtocol_PickRequest_t *request);
uint8_t LowerProtocol_GetControlRequest(LowerProtocol_ControlRequest_t *request);
uint8_t LowerProtocol_GetAlignVelRequest(LowerProtocol_AlignVelRequest_t *request);
uint8_t LowerProtocol_GetAlignStopRequest(uint8_t *seq);
void LowerProtocol_ClearPickRequest(void);
void LowerProtocol_ClearAlignRequests(void);
void LowerProtocol_SendAck(uint8_t seq, const char *message);
void LowerProtocol_SendNack(uint8_t seq, const char *message);
void LowerProtocol_SendDone(uint8_t seq, const char *message);
void LowerProtocol_SendBinFullStatus(uint8_t full_mask);
const char *LowerProtocol_GetStatusText(void);
uint32_t LowerProtocol_GetRxFrameCount(void);
uint32_t LowerProtocol_GetCrcErrorCount(void);
uint32_t LowerProtocol_GetDropCount(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_PROTOCOL_H__ */
