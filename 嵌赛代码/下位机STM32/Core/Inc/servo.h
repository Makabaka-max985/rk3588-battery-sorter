#ifndef __SERVO_H__
#define __SERVO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef enum
{
  SERVO_ID_GRIPPER = 0,
  SERVO_ID_ROTATE
} Servo_Id_t;

#define SERVO_PWM_MIN_US       500U
#define SERVO_PWM_CENTER_US    1500U
#define SERVO_PWM_MAX_US       2500U

#define SERVO_GRIPPER_INITIAL_US     1750U
#define SERVO_ROTATE_INITIAL_US      1720U

#define SERVO_GRIPPER_OPEN_US        1000U
#define SERVO_GRIPPER_SAFE_CLOSE_US  1800U
#define SERVO_GRIPPER_MAX_GRIP_US    1850U
#define SERVO_GRIPPER_CLOSE_US       SERVO_GRIPPER_SAFE_CLOSE_US
#define SERVO_GRIPPER_STEP_US        20U
#define SERVO_GRIPPER_STEP_DELAY_MS  10U
#define SERVO_GRIPPER_SETTLE_MS      120U
#define SERVO_GRIPPER_BACKOFF_US     0U
#define SERVO_ROTATE_LEFT_US    1000U
#define SERVO_ROTATE_RIGHT_US   2000U
#define SERVO_ROTATE_STEP_US         20U
#define SERVO_ROTATE_STEP_DELAY_MS   10U
#define SERVO_ROTATE_SETTLE_MS       120U

typedef enum
{
  SERVO_TASK_IDLE = 0,
  SERVO_TASK_BUSY,
  SERVO_TASK_DONE,
  SERVO_TASK_ERROR
} Servo_TaskStatus_t;

void Servo_Init(void);
HAL_StatusTypeDef Servo_StartAllAtInitial(void);
uint16_t Servo_GetPulseUs(Servo_Id_t id);
HAL_StatusTypeDef Servo_SetPulseUs(Servo_Id_t id, uint16_t pulse_us);
HAL_StatusTypeDef Servo_MoveToPulseUs(Servo_Id_t id,
                                      uint16_t target_pulse_us,
                                      uint16_t step_us,
                                      uint32_t step_delay_ms);
HAL_StatusTypeDef Servo_SetAngle(Servo_Id_t id, uint16_t angle_deg);
HAL_StatusTypeDef Servo_Center(Servo_Id_t id);
HAL_StatusTypeDef Servo_GripperOpen(void);
HAL_StatusTypeDef Servo_GripperClose(void);
HAL_StatusTypeDef Servo_GripperRelease(void);
HAL_StatusTypeDef Servo_GripperGripByPulse(uint16_t grip_pulse_us);
HAL_StatusTypeDef Servo_GripperGripSoft(void);
HAL_StatusTypeDef Servo_GripperStartMoveToPulse(uint16_t pulse_us);
HAL_StatusTypeDef Servo_GripperStartRelease(void);
HAL_StatusTypeDef Servo_GripperStartGripByPulse(uint16_t grip_pulse_us);
HAL_StatusTypeDef Servo_GripperStartGripSoft(void);
HAL_StatusTypeDef Servo_RotateStartMoveToPulse(uint16_t pulse_us);
void Servo_Task(uint32_t now_ms);
void Servo_StopTask(void);
uint8_t Servo_IsBusy(void);
Servo_TaskStatus_t Servo_GetTaskStatus(void);
void Servo_GripperOpenCloseTest(uint8_t cycles, uint32_t dwell_ms);

#ifdef __cplusplus
}
#endif

#endif /* __SERVO_H__ */
