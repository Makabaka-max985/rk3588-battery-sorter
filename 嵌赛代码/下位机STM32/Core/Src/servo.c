#include "servo.h"
#include "tim.h"

typedef struct
{
  TIM_HandleTypeDef *htim;
  uint32_t channel;
} Servo_Channel_t;

static const Servo_Channel_t servo_channels[] =
{
  { &htim9, TIM_CHANNEL_2 }, /* PE6 / J_GRIPPER.3: gripper open-close servo */
  { &htim9, TIM_CHANNEL_1 }, /* PE5 / J_ROTATE.3: rotate servo */
};

static uint16_t servo_current_pulse_us[] =
{
  SERVO_GRIPPER_INITIAL_US,
  SERVO_ROTATE_INITIAL_US,
};

static uint8_t servo_pwm_started[] =
{
  0U,
  0U,
};

typedef enum
{
  SERVO_CMD_IDLE = 0,
  SERVO_CMD_MOVING,
  SERVO_CMD_SETTLE,
  SERVO_CMD_BACKOFF,
  SERVO_CMD_DONE,
  SERVO_CMD_ERROR
} Servo_CommandPhase_t;

typedef struct
{
  Servo_CommandPhase_t phase;
  Servo_TaskStatus_t status;
  uint16_t target_us;
  uint16_t backoff_target_us;
  uint16_t step_us;
  uint32_t step_delay_ms;
  uint32_t next_tick_ms;
  uint32_t settle_until_ms;
  uint8_t backoff_enabled;
} Servo_GripperCommand_t;

static Servo_GripperCommand_t gripper_cmd =
{
  SERVO_CMD_IDLE,
  SERVO_TASK_IDLE,
  SERVO_GRIPPER_OPEN_US,
  SERVO_GRIPPER_OPEN_US,
  SERVO_GRIPPER_STEP_US,
  SERVO_GRIPPER_STEP_DELAY_MS,
  0U,
  0U,
  0U
};


typedef struct
{
  Servo_CommandPhase_t phase;
  Servo_TaskStatus_t status;
  uint16_t target_us;
  uint16_t step_us;
  uint32_t step_delay_ms;
  uint32_t next_tick_ms;
  uint32_t settle_until_ms;
} Servo_RotateCommand_t;

static Servo_RotateCommand_t rotate_cmd =
{
  SERVO_CMD_IDLE,
  SERVO_TASK_IDLE,
  SERVO_ROTATE_INITIAL_US,
  SERVO_ROTATE_STEP_US,
  SERVO_ROTATE_STEP_DELAY_MS,
  0U,
  0U
};

static void Servo_ResetGripperCommand(void)
{
  gripper_cmd.phase = SERVO_CMD_IDLE;
  gripper_cmd.status = SERVO_TASK_IDLE;
  gripper_cmd.target_us = SERVO_GRIPPER_OPEN_US;
  gripper_cmd.backoff_target_us = SERVO_GRIPPER_OPEN_US;
  gripper_cmd.step_us = SERVO_GRIPPER_STEP_US;
  gripper_cmd.step_delay_ms = SERVO_GRIPPER_STEP_DELAY_MS;
  gripper_cmd.next_tick_ms = 0U;
  gripper_cmd.settle_until_ms = 0U;
  gripper_cmd.backoff_enabled = 0U;
}


static void Servo_ResetRotateCommand(void)
{
  rotate_cmd.phase = SERVO_CMD_IDLE;
  rotate_cmd.status = SERVO_TASK_IDLE;
  rotate_cmd.target_us = SERVO_ROTATE_INITIAL_US;
  rotate_cmd.step_us = SERVO_ROTATE_STEP_US;
  rotate_cmd.step_delay_ms = SERVO_ROTATE_STEP_DELAY_MS;
  rotate_cmd.next_tick_ms = 0U;
  rotate_cmd.settle_until_ms = 0U;
}


static void Servo_SetTaskError(Servo_Id_t id)
{
  if (id == SERVO_ID_GRIPPER)
  {
    gripper_cmd.phase = SERVO_CMD_ERROR;
    gripper_cmd.status = SERVO_TASK_ERROR;
  }
  else if (id == SERVO_ID_ROTATE)
  {
    rotate_cmd.phase = SERVO_CMD_ERROR;
    rotate_cmd.status = SERVO_TASK_ERROR;
  }
}

static uint16_t Servo_ClampPulse(uint16_t pulse_us)
{
  if (pulse_us < SERVO_PWM_MIN_US)
  {
    return SERVO_PWM_MIN_US;
  }
  if (pulse_us > SERVO_PWM_MAX_US)
  {
    return SERVO_PWM_MAX_US;
  }
  return pulse_us;
}

static uint16_t Servo_ClampGripperGripPulse(uint16_t pulse_us)
{
  if (pulse_us < SERVO_GRIPPER_OPEN_US)
  {
    return SERVO_GRIPPER_OPEN_US;
  }
  if (pulse_us > SERVO_GRIPPER_MAX_GRIP_US)
  {
    return SERVO_GRIPPER_MAX_GRIP_US;
  }
  return pulse_us;
}

static uint16_t Servo_BackoffPulse(uint16_t pulse_us)
{
  if (pulse_us <= (uint16_t)(SERVO_GRIPPER_OPEN_US + SERVO_GRIPPER_BACKOFF_US))
  {
    return SERVO_GRIPPER_OPEN_US;
  }
  return (uint16_t)(pulse_us - SERVO_GRIPPER_BACKOFF_US);
}

static uint8_t Servo_TimeReached(uint32_t now_ms, uint32_t due_ms)
{
  return ((int32_t)(now_ms - due_ms) >= 0) ? 1U : 0U;
}

static HAL_StatusTypeDef Servo_EnsurePwmStarted(Servo_Id_t id)
{
  if (id > SERVO_ID_ROTATE)
  {
    return HAL_ERROR;
  }

  if (servo_pwm_started[id] != 0U)
  {
    return HAL_OK;
  }

  if (HAL_TIM_PWM_Start(servo_channels[id].htim, servo_channels[id].channel) != HAL_OK)
  {
    return HAL_ERROR;
  }

  servo_pwm_started[id] = 1U;
  return HAL_OK;
}

static uint8_t Servo_StepToward(Servo_Id_t id, uint16_t target_us, uint16_t step_us)
{
  uint16_t pulse_us;

  if (step_us == 0U)
  {
    step_us = 1U;
  }

  pulse_us = servo_current_pulse_us[id];
  if (pulse_us == target_us)
  {
    if (Servo_SetPulseUs(id, target_us) != HAL_OK)
    {
      Servo_SetTaskError(id);
    }
    return 1U;
  }

  if (pulse_us < target_us)
  {
    if ((uint16_t)(target_us - pulse_us) < step_us)
    {
      pulse_us = target_us;
    }
    else
    {
      pulse_us = (uint16_t)(pulse_us + step_us);
    }
  }
  else
  {
    if ((uint16_t)(pulse_us - target_us) < step_us)
    {
      pulse_us = target_us;
    }
    else
    {
      pulse_us = (uint16_t)(pulse_us - step_us);
    }
  }

  if (Servo_SetPulseUs(id, pulse_us) != HAL_OK)
  {
    Servo_SetTaskError(id);
    return 1U;
  }
  return (pulse_us == target_us) ? 1U : 0U;
}

static HAL_StatusTypeDef Servo_StartGripperMove(uint16_t target_us, uint8_t backoff_enabled)
{
  if (gripper_cmd.status == SERVO_TASK_BUSY)
  {
    return HAL_BUSY;
  }

  target_us = Servo_ClampGripperGripPulse(target_us);

  /* 目标 PWM 已经到位时，只确保 PWM 输出保持，不再启动一次新的 MOVING 任务。 */
  if (servo_current_pulse_us[SERVO_ID_GRIPPER] == target_us)
  {
    if (Servo_SetPulseUs(SERVO_ID_GRIPPER, target_us) != HAL_OK)
    {
      gripper_cmd.phase = SERVO_CMD_ERROR;
      gripper_cmd.status = SERVO_TASK_ERROR;
      return HAL_ERROR;
    }
    gripper_cmd.phase = SERVO_CMD_DONE;
    gripper_cmd.status = SERVO_TASK_DONE;
    return HAL_OK;
  }

  gripper_cmd.phase = SERVO_CMD_MOVING;
  gripper_cmd.status = SERVO_TASK_BUSY;
  gripper_cmd.target_us = target_us;
  gripper_cmd.backoff_target_us = backoff_enabled ? Servo_BackoffPulse(target_us) : target_us;
  gripper_cmd.step_us = SERVO_GRIPPER_STEP_US;
  gripper_cmd.step_delay_ms = SERVO_GRIPPER_STEP_DELAY_MS;
  gripper_cmd.next_tick_ms = HAL_GetTick();
  gripper_cmd.settle_until_ms = 0U;
  gripper_cmd.backoff_enabled = backoff_enabled;
  return HAL_OK;
}

void Servo_Init(void)
{
  Servo_ResetGripperCommand();
  Servo_ResetRotateCommand();

  servo_current_pulse_us[SERVO_ID_GRIPPER] = SERVO_GRIPPER_INITIAL_US;
  servo_current_pulse_us[SERVO_ID_ROTATE] = SERVO_ROTATE_INITIAL_US;
  servo_pwm_started[SERVO_ID_GRIPPER] = 0U;
  servo_pwm_started[SERVO_ID_ROTATE] = 0U;

  __HAL_TIM_SET_COMPARE(servo_channels[SERVO_ID_GRIPPER].htim,
                        servo_channels[SERVO_ID_GRIPPER].channel,
                        servo_current_pulse_us[SERVO_ID_GRIPPER]);
  __HAL_TIM_SET_COMPARE(servo_channels[SERVO_ID_ROTATE].htim,
                        servo_channels[SERVO_ID_ROTATE].channel,
                        servo_current_pulse_us[SERVO_ID_ROTATE]);
}

HAL_StatusTypeDef Servo_StartAllAtInitial(void)
{
  if (Servo_SetPulseUs(SERVO_ID_ROTATE, SERVO_ROTATE_INITIAL_US) != HAL_OK)
  {
    return HAL_ERROR;
  }

  return Servo_SetPulseUs(SERVO_ID_GRIPPER, SERVO_GRIPPER_INITIAL_US);
}

uint16_t Servo_GetPulseUs(Servo_Id_t id)
{
  if (id > SERVO_ID_ROTATE)
  {
    return 0U;
  }
  return servo_current_pulse_us[id];
}

HAL_StatusTypeDef Servo_SetPulseUs(Servo_Id_t id, uint16_t pulse_us)
{
  if (id > SERVO_ID_ROTATE)
  {
    return HAL_ERROR;
  }

  pulse_us = Servo_ClampPulse(pulse_us);
  if (servo_current_pulse_us[id] != pulse_us)
  {
    servo_current_pulse_us[id] = pulse_us;
    __HAL_TIM_SET_COMPARE(servo_channels[id].htim,
                          servo_channels[id].channel,
                          pulse_us);
  }
  return Servo_EnsurePwmStarted(id);
}

HAL_StatusTypeDef Servo_MoveToPulseUs(Servo_Id_t id,
                                      uint16_t target_pulse_us,
                                      uint16_t step_us,
                                      uint32_t step_delay_ms)
{
  uint16_t pulse_us;

  if (id > SERVO_ID_ROTATE)
  {
    return HAL_ERROR;
  }

  if (step_us == 0U)
  {
    step_us = 1U;
  }

  target_pulse_us = Servo_ClampPulse(target_pulse_us);
  pulse_us = servo_current_pulse_us[id];
  if (pulse_us == target_pulse_us)
  {
    return Servo_SetPulseUs(id, target_pulse_us);
  }

  while (pulse_us != target_pulse_us)
  {
    if (pulse_us < target_pulse_us)
    {
      if ((uint16_t)(target_pulse_us - pulse_us) < step_us)
      {
        pulse_us = target_pulse_us;
      }
      else
      {
        pulse_us = (uint16_t)(pulse_us + step_us);
      }
    }
    else
    {
      if ((uint16_t)(pulse_us - target_pulse_us) < step_us)
      {
        pulse_us = target_pulse_us;
      }
      else
      {
        pulse_us = (uint16_t)(pulse_us - step_us);
      }
    }

    (void)Servo_SetPulseUs(id, pulse_us);
    HAL_Delay(step_delay_ms);
  }

  return HAL_OK;
}

HAL_StatusTypeDef Servo_SetAngle(Servo_Id_t id, uint16_t angle_deg)
{
  uint32_t pulse_us;

  if (angle_deg > 180U)
  {
    angle_deg = 180U;
  }

  pulse_us = SERVO_PWM_MIN_US;
  pulse_us += ((uint32_t)(SERVO_PWM_MAX_US - SERVO_PWM_MIN_US) * angle_deg) / 180U;
  return Servo_SetPulseUs(id, (uint16_t)pulse_us);
}

HAL_StatusTypeDef Servo_Center(Servo_Id_t id)
{
  return Servo_SetPulseUs(id, SERVO_PWM_CENTER_US);
}

HAL_StatusTypeDef Servo_GripperOpen(void)
{
  return Servo_GripperRelease();
}

HAL_StatusTypeDef Servo_GripperClose(void)
{
  return Servo_GripperGripSoft();
}

HAL_StatusTypeDef Servo_GripperRelease(void)
{
  return Servo_MoveToPulseUs(SERVO_ID_GRIPPER,
                             SERVO_GRIPPER_OPEN_US,
                             SERVO_GRIPPER_STEP_US,
                             SERVO_GRIPPER_STEP_DELAY_MS);
}

HAL_StatusTypeDef Servo_GripperGripByPulse(uint16_t grip_pulse_us)
{
  HAL_StatusTypeDef status;
  uint16_t target_us;
  uint16_t backoff_us;

  target_us = Servo_ClampGripperGripPulse(grip_pulse_us);
  backoff_us = Servo_BackoffPulse(target_us);

  status = Servo_MoveToPulseUs(SERVO_ID_GRIPPER,
                               target_us,
                               SERVO_GRIPPER_STEP_US,
                               SERVO_GRIPPER_STEP_DELAY_MS);
  if (status != HAL_OK)
  {
    return status;
  }

  HAL_Delay(SERVO_GRIPPER_SETTLE_MS);
  return Servo_MoveToPulseUs(SERVO_ID_GRIPPER,
                             backoff_us,
                             SERVO_GRIPPER_STEP_US,
                             SERVO_GRIPPER_STEP_DELAY_MS);
}

HAL_StatusTypeDef Servo_GripperGripSoft(void)
{
  return Servo_GripperGripByPulse(SERVO_GRIPPER_SAFE_CLOSE_US);
}

HAL_StatusTypeDef Servo_GripperStartMoveToPulse(uint16_t pulse_us)
{
  return Servo_StartGripperMove(pulse_us, 0U);
}

HAL_StatusTypeDef Servo_GripperStartRelease(void)
{
  return Servo_GripperStartMoveToPulse(SERVO_GRIPPER_OPEN_US);
}

HAL_StatusTypeDef Servo_GripperStartGripByPulse(uint16_t grip_pulse_us)
{
  return Servo_StartGripperMove(grip_pulse_us, 1U);
}

HAL_StatusTypeDef Servo_GripperStartGripSoft(void)
{
  return Servo_GripperStartGripByPulse(SERVO_GRIPPER_SAFE_CLOSE_US);
}

HAL_StatusTypeDef Servo_RotateStartMoveToPulse(uint16_t pulse_us)
{
  if (rotate_cmd.status == SERVO_TASK_BUSY)
  {
    return HAL_BUSY;
  }

  pulse_us = Servo_ClampPulse(pulse_us);
  if (servo_current_pulse_us[SERVO_ID_ROTATE] == pulse_us)
  {
    if (Servo_SetPulseUs(SERVO_ID_ROTATE, pulse_us) != HAL_OK)
    {
      rotate_cmd.phase = SERVO_CMD_ERROR;
      rotate_cmd.status = SERVO_TASK_ERROR;
      return HAL_ERROR;
    }
    rotate_cmd.phase = SERVO_CMD_DONE;
    rotate_cmd.status = SERVO_TASK_DONE;
    return HAL_OK;
  }

  rotate_cmd.phase = SERVO_CMD_MOVING;
  rotate_cmd.status = SERVO_TASK_BUSY;
  rotate_cmd.target_us = pulse_us;
  rotate_cmd.step_us = SERVO_ROTATE_STEP_US;
  rotate_cmd.step_delay_ms = SERVO_ROTATE_STEP_DELAY_MS;
  rotate_cmd.next_tick_ms = HAL_GetTick();
  rotate_cmd.settle_until_ms = 0U;
  return HAL_OK;
}

static void Servo_GripperTask(uint32_t now_ms)
{
  switch (gripper_cmd.phase)
  {
    case SERVO_CMD_IDLE:
    case SERVO_CMD_DONE:
    case SERVO_CMD_ERROR:
      return;

    case SERVO_CMD_MOVING:
      if (Servo_TimeReached(now_ms, gripper_cmd.next_tick_ms) == 0U)
      {
        return;
      }
      gripper_cmd.next_tick_ms = now_ms + gripper_cmd.step_delay_ms;
      if (Servo_StepToward(SERVO_ID_GRIPPER, gripper_cmd.target_us, gripper_cmd.step_us) == 0U)
      {
        return;
      }

      if (gripper_cmd.backoff_enabled != 0U)
      {
        gripper_cmd.phase = SERVO_CMD_SETTLE;
        gripper_cmd.settle_until_ms = now_ms + SERVO_GRIPPER_SETTLE_MS;
      }
      else
      {
        gripper_cmd.phase = SERVO_CMD_DONE;
        gripper_cmd.status = SERVO_TASK_DONE;
      }
      break;

    case SERVO_CMD_SETTLE:
      if (Servo_TimeReached(now_ms, gripper_cmd.settle_until_ms) == 0U)
      {
        return;
      }
      gripper_cmd.phase = SERVO_CMD_BACKOFF;
      gripper_cmd.next_tick_ms = now_ms;
      break;

    case SERVO_CMD_BACKOFF:
      if (Servo_TimeReached(now_ms, gripper_cmd.next_tick_ms) == 0U)
      {
        return;
      }
      gripper_cmd.next_tick_ms = now_ms + gripper_cmd.step_delay_ms;
      if (Servo_StepToward(SERVO_ID_GRIPPER, gripper_cmd.backoff_target_us, gripper_cmd.step_us) != 0U)
      {
        gripper_cmd.phase = SERVO_CMD_DONE;
        gripper_cmd.status = SERVO_TASK_DONE;
      }
      break;

    default:
      gripper_cmd.phase = SERVO_CMD_ERROR;
      gripper_cmd.status = SERVO_TASK_ERROR;
      break;
  }
}

static void Servo_RotateTask(uint32_t now_ms)
{
  switch (rotate_cmd.phase)
  {
    case SERVO_CMD_IDLE:
    case SERVO_CMD_DONE:
    case SERVO_CMD_ERROR:
      return;

    case SERVO_CMD_MOVING:
      if (Servo_TimeReached(now_ms, rotate_cmd.next_tick_ms) == 0U)
      {
        return;
      }
      rotate_cmd.next_tick_ms = now_ms + rotate_cmd.step_delay_ms;
      if (Servo_StepToward(SERVO_ID_ROTATE, rotate_cmd.target_us, rotate_cmd.step_us) == 0U)
      {
        return;
      }
      rotate_cmd.phase = SERVO_CMD_SETTLE;
      rotate_cmd.settle_until_ms = now_ms + SERVO_ROTATE_SETTLE_MS;
      break;

    case SERVO_CMD_SETTLE:
      if (Servo_TimeReached(now_ms, rotate_cmd.settle_until_ms) == 0U)
      {
        return;
      }
      rotate_cmd.phase = SERVO_CMD_DONE;
      rotate_cmd.status = SERVO_TASK_DONE;
      break;

    default:
      rotate_cmd.phase = SERVO_CMD_ERROR;
      rotate_cmd.status = SERVO_TASK_ERROR;
      break;
  }
}

void Servo_Task(uint32_t now_ms)
{
  Servo_GripperTask(now_ms);
  Servo_RotateTask(now_ms);
}

void Servo_StopTask(void)
{
  Servo_ResetGripperCommand();
  Servo_ResetRotateCommand();
}

uint8_t Servo_IsBusy(void)
{
  return ((gripper_cmd.status == SERVO_TASK_BUSY) ||
          (rotate_cmd.status == SERVO_TASK_BUSY)) ? 1U : 0U;
}

Servo_TaskStatus_t Servo_GetTaskStatus(void)
{
  return gripper_cmd.status;
}

void Servo_GripperOpenCloseTest(uint8_t cycles, uint32_t dwell_ms)
{
  uint8_t i;

  for (i = 0U; i < cycles; ++i)
  {
    (void)Servo_GripperOpen();
    HAL_Delay(dwell_ms);

    (void)Servo_GripperClose();
    HAL_Delay(dwell_ms);
  }
}
