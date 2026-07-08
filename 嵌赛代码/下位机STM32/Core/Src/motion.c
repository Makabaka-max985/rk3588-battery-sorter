#include "motion.h"
#include "tim.h"

#define MOTION_TIMER_CLK_HZ       1000000U
#define MOTION_EN_ACTIVE_STATE    GPIO_PIN_RESET
#define MOTION_EN_INACTIVE_STATE  GPIO_PIN_SET
/* 新板子的 Z_EN 与其他步进驱动一致，低电平使能，高电平关闭。 */
#define MOTION_Z_EN_ACTIVE_STATE    GPIO_PIN_RESET
#define MOTION_Z_EN_INACTIVE_STATE  GPIO_PIN_SET
#define MOTION_DIR_POS_STATE      GPIO_PIN_SET
#define MOTION_DIR_NEG_STATE      GPIO_PIN_RESET
/* Z 坐标增加时向下，坐标减小时向上；若实际方向相反，只需交换下面两个电平。 */
#define MOTION_Z_DIR_POS_STATE    GPIO_PIN_SET
#define MOTION_Z_DIR_NEG_STATE    GPIO_PIN_RESET

typedef struct
{
  int32_t target;
  int32_t pos;
  int32_t dir;
  uint32_t steps;
  uint32_t acc;
} Motion_Axis_t;

static volatile Motion_Axis_t motion_x = {0};
static volatile Motion_Axis_t motion_y = {0};
static volatile Motion_Axis_t motion_z = {0};
static volatile uint32_t motion_total_steps = 0U;
static volatile uint32_t motion_remain_steps = 0U;
static volatile uint32_t motion_accel_steps = 0U;
static volatile uint32_t motion_decel_steps = 0U;
static volatile uint32_t motion_target_step_hz = 0U;
static volatile uint32_t motion_current_step_hz = 0U;
static volatile uint32_t motion_start_step_hz = MOTION_START_STEP_HZ;
static volatile uint8_t motion_busy = 0U;
static volatile uint8_t motion_step_high = 0U;
static volatile Motion_Status_t motion_last_status = MOTION_OK;
static volatile uint8_t motion_xy_velocity_mode = 0U;

void Motion_XYVelocityStop(void);

/**
  * @brief  计算 int32_t 数值的绝对值。
  * @param  value 输入的有符号整数，当前运动模块实际输入范围约为 -112000 ~ 112000。
  * @retval value 的绝对值，返回类型为 uint32_t。
  */
static uint32_t Motion_Abs32(int32_t value)
{
  return (value < 0) ? (uint32_t)(-value) : (uint32_t)value;
}

/**
  * @brief  计算三个无符号整数中的最大值。
  * @param  a 第 1 个数，当前用于 X 轴本次运动步数，范围 0 ~ 112000。
  * @param  b 第 2 个数，当前用于 Y 轴本次运动步数，范围 0 ~ 112000。
  * @param  c 第 3 个数，当前用于 Z 轴本次运动步数，范围 0 ~ 112000。
  * @retval a、b、c 中的最大值，用作直线插补的主轴总节拍数。
  */
static uint32_t Motion_Max3(uint32_t a, uint32_t b, uint32_t c)
{
  uint32_t max_value = a;

  if (b > max_value)
  {
    max_value = b;
  }

  if (c > max_value)
  {
    max_value = c;
  }

  return max_value;
}

/**
  * @brief  判断目标坐标是否在软件行程范围内。
  * @param  value 目标坐标，单位 STEP，允许范围 MOTION_AXIS_MIN_STEPS ~ MOTION_AXIS_MAX_STEPS。
  * @retval 1 表示在范围内，0 表示超出范围。
  */
static uint8_t Motion_IsTargetInRange(int32_t value)
{
  return (value >= MOTION_AXIS_MIN_STEPS) && (value <= MOTION_AXIS_MAX_STEPS);
}

/**
  * @brief  按当前运动方向检查硬件限位是否触发。
  * @note   只检查正在运动且运动方向对应的限位。例如 X 轴向正方向运动时只检查 X_MAX，
  *         向负方向运动时只检查 X_MIN；这样允许电机从已触发的反方向限位离开。
  * @param  无
  * @retval 1 表示当前运动方向上的限位已触发，0 表示未触发。
  */
static uint8_t Motion_IsMoveLimitActive(void)
{
  uint8_t x_active;
  uint8_t y_active;
  uint8_t z_active;

  /*
   * 普通三轴插补时，各轴行程不同，短轴会先到目标点。
   * 例如启动：X/Y 还要继续跑到 56000，但 Z 已经先从 2300 到 0。
   * 如果 Z 到 0 后仍按 motion_z.steps != 0U 继续检查 pos <= MIN，
   * 就会把“已经到达 0”误判为 LIMIT STOP。
   *
   * 因此普通 MoveTo 只检查“本轴还没到目标点”的轴；
   * XY 连续速度模式没有固定 target，则仍按 steps 判断边界。
   */
  if (motion_xy_velocity_mode != 0U)
  {
    x_active = (motion_x.steps != 0U) ? 1U : 0U;
    y_active = (motion_y.steps != 0U) ? 1U : 0U;
    z_active = (motion_z.steps != 0U) ? 1U : 0U;
  }
  else
  {
    x_active = ((motion_x.steps != 0U) && (motion_x.pos != motion_x.target)) ? 1U : 0U;
    y_active = ((motion_y.steps != 0U) && (motion_y.pos != motion_y.target)) ? 1U : 0U;
    z_active = ((motion_z.steps != 0U) && (motion_z.pos != motion_z.target)) ? 1U : 0U;
  }

  if (x_active != 0U)
  {
    if ((motion_x.dir < 0) &&
        ((motion_x.pos <= MOTION_AXIS_MIN_STEPS) ||
         (HAL_GPIO_ReadPin(LIM_X_MIN_GPIO_Port, LIM_X_MIN_Pin) == GPIO_PIN_RESET)))
    {
      return 1U;
    }
    if ((motion_x.dir > 0) &&
        ((motion_x.pos >= MOTION_AXIS_MAX_STEPS) ||
         (HAL_GPIO_ReadPin(LIM_X_MAX_GPIO_Port, LIM_X_MAX_Pin) == GPIO_PIN_RESET)))
    {
      return 1U;
    }
  }

  if (y_active != 0U)
  {
    if ((motion_y.dir < 0) &&
        ((motion_y.pos <= MOTION_AXIS_MIN_STEPS) ||
         (HAL_GPIO_ReadPin(LIM_Y_MIN_GPIO_Port, LIM_Y_MIN_Pin) == GPIO_PIN_RESET)))
    {
      return 1U;
    }
    if ((motion_y.dir > 0) &&
        ((motion_y.pos >= MOTION_AXIS_MAX_STEPS) ||
         (HAL_GPIO_ReadPin(LIM_Y_MAX_GPIO_Port, LIM_Y_MAX_Pin) == GPIO_PIN_RESET)))
    {
      return 1U;
    }
  }

  if (z_active != 0U)
  {
    if ((motion_z.dir < 0) &&
        ((motion_z.pos <= MOTION_AXIS_MIN_STEPS) ||
         (HAL_GPIO_ReadPin(LIM_Z_MIN_GPIO_Port, LIM_Z_MIN_Pin) == GPIO_PIN_RESET)))
    {
      return 1U;
    }
    if ((motion_z.dir > 0) &&
        ((motion_z.pos >= MOTION_AXIS_MAX_STEPS) ||
         (HAL_GPIO_ReadPin(LIM_Z_MAX_GPIO_Port, LIM_Z_MAX_Pin) == GPIO_PIN_RESET)))
    {
      return 1U;
    }
  }

  return 0U;
}

/**
  * @brief  拉低三轴 STEP 输出引脚。
  * @note   X_STEP 为 PC6，Y_STEP 为 PA7，Z_STEP 为 PF6。本函数用于初始化、停止运动和生成 STEP 低电平相位。
  * @param  无
  * @retval 无
  */
static void Motion_ClearStepPins(void)
{
  HAL_GPIO_WritePin(X_STEP_GPIO_Port, X_STEP_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(Y_STEP_GPIO_Port, Y_STEP_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(Z_STEP_GPIO_Port, Z_STEP_Pin, GPIO_PIN_RESET);
}

/**
  * @brief  使能 X/Y/Z 三轴步进驱动器。
  * @note   X/Y 轴保持原工程低电平使能；Z 轴按新板子单独使用 MOTION_Z_EN_ACTIVE_STATE。
  * @param  无
  * @retval 无
  */
static void Motion_EnableAxes(void)
{
  HAL_GPIO_WritePin(X_EN_GPIO_Port, X_EN_Pin, MOTION_EN_ACTIVE_STATE);
  HAL_GPIO_WritePin(Y_EN_GPIO_Port, Y_EN_Pin, MOTION_EN_ACTIVE_STATE);
  HAL_GPIO_WritePin(Z_EN_GPIO_Port, Z_EN_Pin, MOTION_Z_EN_ACTIVE_STATE);
}

/**
  * @brief  关闭 X/Y 轴步进驱动器使能，Z 轴保持使能。
  * @note   X/Y 轴高电平关闭；Z_EN 低有效，保持低电平用于提供 Z 轴保持力。
  * @param  无
  * @retval 无
  */
static void Motion_DisableAxes(void)
{
  HAL_GPIO_WritePin(X_EN_GPIO_Port, X_EN_Pin, MOTION_EN_INACTIVE_STATE);
  HAL_GPIO_WritePin(Y_EN_GPIO_Port, Y_EN_Pin, MOTION_EN_INACTIVE_STATE);
  /* Z_EN 低有效：Z 轴上电后始终保持使能，停止时不关闭，保证有保持力。 */
  HAL_GPIO_WritePin(Z_EN_GPIO_Port, Z_EN_Pin, MOTION_Z_EN_ACTIVE_STATE);
}

/**
  * @brief  按本次运动方向设置三轴 DIR 引脚。
  * @note   dir >= 0 表示正方向，输出 MOTION_DIR_POS_STATE；dir < 0 表示负方向，输出 MOTION_DIR_NEG_STATE。
  *         如果某轴本次不运动，方向电平不影响 STEP 输出。
  * @param  无
  * @retval 无
  */
static void Motion_SetDirPins(void)
{
  HAL_GPIO_WritePin(X_DIR_GPIO_Port, X_DIR_Pin, (motion_x.dir >= 0) ? MOTION_DIR_POS_STATE : MOTION_DIR_NEG_STATE);
  HAL_GPIO_WritePin(Y_DIR_GPIO_Port, Y_DIR_Pin, (motion_y.dir >= 0) ? MOTION_DIR_POS_STATE : MOTION_DIR_NEG_STATE);
  HAL_GPIO_WritePin(Z_DIR_GPIO_Port, Z_DIR_Pin, (motion_z.dir >= 0) ? MOTION_Z_DIR_POS_STATE : MOTION_Z_DIR_NEG_STATE);
}

/**
  * @brief  根据目标步频设置 TIM2 插补中断周期。
  * @note   TIM2 计数频率固定为 1MHz。运动模块使用高/低两相中断生成 STEP 脉冲，
  *         因此 TIM2 实际中断频率为 step_hz * 2。
  * @param  step_hz 最长轴目标步频，单位 Hz，范围 MOTION_MIN_STEP_HZ ~ MOTION_MAX_STEP_HZ。
  * @retval 无
  */
static void Motion_SetTimerStepHz(uint32_t step_hz)
{
  uint32_t half_period_count;
  uint32_t timer_irq_hz = step_hz * 2U;

  half_period_count = MOTION_TIMER_CLK_HZ / timer_irq_hz;
  if (half_period_count == 0U)
  {
    half_period_count = 1U;
  }

  HAL_TIM_Base_Stop_IT(&htim2);
  __HAL_TIM_SET_AUTORELOAD(&htim2, half_period_count - 1U);
  __HAL_TIM_SET_COUNTER(&htim2, 0U);
}

static void Motion_UpdateTimerStepHz(uint32_t step_hz)
{
  uint32_t half_period_count;
  uint32_t timer_irq_hz;

  if (step_hz < MOTION_MIN_STEP_HZ)
  {
    step_hz = MOTION_MIN_STEP_HZ;
  }
  else if (step_hz > MOTION_MAX_STEP_HZ)
  {
    step_hz = MOTION_MAX_STEP_HZ;
  }

  timer_irq_hz = step_hz * 2U;
  half_period_count = MOTION_TIMER_CLK_HZ / timer_irq_hz;
  if (half_period_count == 0U)
  {
    half_period_count = 1U;
  }

  __HAL_TIM_SET_AUTORELOAD(&htim2, half_period_count - 1U);
  motion_current_step_hz = step_hz;
}

static uint32_t Motion_ComputeRampStepHz(void)
{
  uint32_t done_steps;
  uint32_t steps_after_this;
  uint32_t ramp_steps;
  uint32_t ramp_pos;
  uint32_t speed_delta;

  if ((motion_accel_steps == 0U) || (motion_target_step_hz <= motion_start_step_hz))
  {
    return motion_target_step_hz;
  }

  done_steps = motion_total_steps - motion_remain_steps;
  steps_after_this = motion_remain_steps - 1U;
  speed_delta = motion_target_step_hz - motion_start_step_hz;

  if (done_steps < motion_accel_steps)
  {
    ramp_steps = motion_accel_steps;
    ramp_pos = done_steps + 1U;
  }
  else if (steps_after_this < motion_decel_steps)
  {
    ramp_steps = motion_decel_steps;
    ramp_pos = steps_after_this;
  }
  else
  {
    return motion_target_step_hz;
  }

  if (ramp_steps == 0U)
  {
    return motion_target_step_hz;
  }

  return motion_start_step_hz + ((speed_delta * ramp_pos) / ramp_steps);
}

static uint32_t Motion_CalcAccelSteps(uint32_t start_hz,
                                      uint32_t target_hz,
                                      uint32_t accel_hz_s,
                                      uint32_t total_steps)
{
  uint64_t start_sq;
  uint64_t target_sq;
  uint64_t denom;
  uint64_t steps;

  if ((accel_hz_s == 0U) || (target_hz <= start_hz) || (total_steps < 4U))
  {
    return 0U;
  }

  start_sq = (uint64_t)start_hz * (uint64_t)start_hz;
  target_sq = (uint64_t)target_hz * (uint64_t)target_hz;
  denom = 2ULL * (uint64_t)accel_hz_s;
  steps = (target_sq - start_sq + denom - 1ULL) / denom;

  if (steps == 0ULL)
  {
    steps = 1ULL;
  }

  if (steps > (uint64_t)(total_steps / 2U))
  {
    steps = total_steps / 2U;
  }

  return (uint32_t)steps;
}

/**
  * @brief  准备单个轴的插补参数。
  * @param  axis 轴状态结构体指针，取值为 &motion_x、&motion_y 或 &motion_z。
  * @param  target 该轴目标坐标，单位 STEP，范围 0 ~ 112000。
  * @retval 无
  */
static void Motion_PrepareAxis(volatile Motion_Axis_t *axis, int32_t target)
{
  int32_t delta = target - axis->pos;

  axis->target = target;
  axis->dir = (delta >= 0) ? 1 : -1;
  axis->steps = Motion_Abs32(delta);
  axis->acc = motion_total_steps / 2U;
}

/**
  * @brief  结束当前运动并更新运动状态。
  * @param  status 结束原因，正常完成用 MOTION_OK，限位停止用 MOTION_ERR_LIMIT。
  * @param  disable_axes 非 0 表示结束后关闭三轴使能，0 表示保持使能用于维持电机力矩。
  * @retval 无
  */
static void Motion_Finish(Motion_Status_t status, uint8_t disable_axes)
{
  HAL_TIM_Base_Stop_IT(&htim2);
  Motion_ClearStepPins();
  if (disable_axes != 0U)
  {
    Motion_DisableAxes();
  }
  motion_step_high = 0U;
  motion_xy_velocity_mode = 0U;
  motion_remain_steps = 0U;
  motion_current_step_hz = 0U;
  motion_busy = 0U;
  motion_last_status = status;
}

/**
  * @brief  执行一次直线插补 STEP 高电平相位。
  * @note   使用整数 DDA/Bresenham 思路，根据 X/Y/Z 的目标步数比例决定本节拍哪些轴输出 STEP。
  *         本函数只负责置高需要走步的 STEP 引脚，低电平由下一次 TIM2 中断统一拉低。
  * @param  无
  * @retval 无
  */
static void Motion_OutputStepPhase(void)
{
  uint8_t x_step = 0U;
  uint8_t y_step = 0U;
  uint8_t z_step = 0U;
  uint32_t next_step_hz;

  motion_x.acc += motion_x.steps;
  if (motion_x.acc >= motion_total_steps)
  {
    motion_x.acc -= motion_total_steps;
    motion_x.pos += motion_x.dir;
    x_step = 1U;
  }

  motion_y.acc += motion_y.steps;
  if (motion_y.acc >= motion_total_steps)
  {
    motion_y.acc -= motion_total_steps;
    motion_y.pos += motion_y.dir;
    y_step = 1U;
  }

  motion_z.acc += motion_z.steps;
  if (motion_z.acc >= motion_total_steps)
  {
    motion_z.acc -= motion_total_steps;
    motion_z.pos += motion_z.dir;
    z_step = 1U;
  }

  if (x_step != 0U)
  {
    HAL_GPIO_WritePin(X_STEP_GPIO_Port, X_STEP_Pin, GPIO_PIN_SET);
  }
  if (y_step != 0U)
  {
    HAL_GPIO_WritePin(Y_STEP_GPIO_Port, Y_STEP_Pin, GPIO_PIN_SET);
  }
  if (z_step != 0U)
  {
    HAL_GPIO_WritePin(Z_STEP_GPIO_Port, Z_STEP_Pin, GPIO_PIN_SET);
  }

  next_step_hz = Motion_ComputeRampStepHz();
  motion_remain_steps--;
  Motion_UpdateTimerStepHz(next_step_hz);
  motion_step_high = 1U;
}

/**
  * @brief  执行一次 XY 连续速度模式 STEP 高电平相位。
  * @note   该模式只输出 X/Y，Z 轴保持当前位置；不递减 motion_remain_steps。
  */
static void Motion_OutputXYVelocityStepPhase(void)
{
  uint8_t x_step = 0U;
  uint8_t y_step = 0U;

  motion_x.acc += motion_x.steps;
  if (motion_x.acc >= motion_total_steps)
  {
    motion_x.acc -= motion_total_steps;
    motion_x.pos += motion_x.dir;
    x_step = 1U;
  }

  motion_y.acc += motion_y.steps;
  if (motion_y.acc >= motion_total_steps)
  {
    motion_y.acc -= motion_total_steps;
    motion_y.pos += motion_y.dir;
    y_step = 1U;
  }

  if (x_step != 0U)
  {
    HAL_GPIO_WritePin(X_STEP_GPIO_Port, X_STEP_Pin, GPIO_PIN_SET);
  }
  if (y_step != 0U)
  {
    HAL_GPIO_WritePin(Y_STEP_GPIO_Port, Y_STEP_Pin, GPIO_PIN_SET);
  }

  motion_step_high = 1U;
}


/**
  * @brief  在线更新 XY 连续速度参数。
  * @note   追踪模式下上位机约 30~40ms 发送一次速度。如果每次都 Stop/Start TIM2，
  *         滑台会在视觉接近中心时反复顿挫。本函数只更新 DDA 参数和定时器 ARR，
  *         不重启定时器，连续性更好。
  */
static void Motion_UpdateXYVelocityRuntime(int16_t vx_hz,
                                           int16_t vy_hz,
                                           uint32_t x_hz,
                                           uint32_t y_hz,
                                           uint32_t master_hz)
{
  uint32_t primask;

  primask = __get_PRIMASK();
  __disable_irq();

  Motion_ClearStepPins();
  motion_step_high = 0U;

  motion_x.dir = (vx_hz >= 0) ? 1 : -1;
  motion_y.dir = (vy_hz >= 0) ? 1 : -1;
  motion_z.dir = 1;
  motion_x.steps = x_hz;
  motion_y.steps = y_hz;
  motion_z.steps = 0U;
  motion_x.acc = master_hz / 2U;
  motion_y.acc = master_hz / 2U;
  motion_z.acc = 0U;
  motion_x.target = motion_x.pos;
  motion_y.target = motion_y.pos;
  motion_z.target = motion_z.pos;
  motion_total_steps = master_hz;
  motion_remain_steps = 0U;
  motion_accel_steps = 0U;
  motion_decel_steps = 0U;
  motion_start_step_hz = master_hz;
  motion_target_step_hz = master_hz;
  motion_xy_velocity_mode = 1U;
  motion_busy = 1U;

  Motion_SetDirPins();
  Motion_UpdateTimerStepHz(master_hz);

  if (primask == 0U)
  {
    __enable_irq();
  }
}

/**
  * @brief  初始化三轴直线插补运动控制模块。
  * @note   当前位置默认清零为 (0, 0, 0)，STEP 引脚拉低；X/Y 关闭，Z 保持使能但不输出 STEP。
  * @param  无
  * @retval 无
  */
void Motion_Init(void)
{
  HAL_TIM_Base_Stop_IT(&htim2);
  Motion_ClearStepPins();
  Motion_DisableAxes();

  motion_x.pos = 0;
  motion_y.pos = 0;
  motion_z.pos = 0;
  motion_x.target = 0;
  motion_y.target = 0;
  motion_z.target = 0;
  motion_x.dir = 1;
  motion_y.dir = 1;
  motion_z.dir = 1;
  motion_x.steps = 0U;
  motion_y.steps = 0U;
  motion_z.steps = 0U;
  motion_x.acc = 0U;
  motion_y.acc = 0U;
  motion_z.acc = 0U;
  motion_total_steps = 0U;
  motion_remain_steps = 0U;
  motion_accel_steps = 0U;
  motion_decel_steps = 0U;
  motion_target_step_hz = 0U;
  motion_current_step_hz = 0U;
  motion_start_step_hz = MOTION_START_STEP_HZ;
  motion_busy = 0U;
  motion_step_high = 0U;
  motion_last_status = MOTION_OK;
}

/**
  * @brief  设置三轴当前软件位置。
  * @note   本函数只修改软件坐标，不输出 STEP 脉冲，不改变机械实际位置。
  *         如果正在运动或输入坐标超出 0 ~ 112000，本函数会忽略本次设置。
  * @param  x X 轴当前软件位置，单位 STEP，范围 0 ~ 112000。
  * @param  y Y 轴当前软件位置，单位 STEP，范围 0 ~ 112000。
  * @param  z Z 轴当前软件位置，单位 STEP，范围 0 ~ 112000。
  * @retval 无
  */
void Motion_SetPosition(int32_t x, int32_t y, int32_t z)
{
  if (motion_busy != 0U)
  {
    return;
  }

  if ((Motion_IsTargetInRange(x) == 0U) ||
      (Motion_IsTargetInRange(y) == 0U) ||
      (Motion_IsTargetInRange(z) == 0U))
  {
    motion_last_status = MOTION_ERR_RANGE;
    return;
  }

  motion_x.pos = x;
  motion_y.pos = y;
  motion_z.pos = z;
  motion_x.target = x;
  motion_y.target = y;
  motion_z.target = z;
  motion_x.steps = 0U;
  motion_y.steps = 0U;
  motion_z.steps = 0U;
  motion_x.acc = 0U;
  motion_y.acc = 0U;
  motion_z.acc = 0U;
  motion_total_steps = 0U;
  motion_remain_steps = 0U;
  motion_accel_steps = 0U;
  motion_decel_steps = 0U;
  motion_target_step_hz = 0U;
  motion_current_step_hz = 0U;
  motion_last_status = MOTION_OK;
}

/**
  * @brief  启动一次三轴恒速直线插补运动。
  * @note   目标坐标必须在 0 ~ 112000 步内；超范围直接返回 MOTION_ERR_RANGE，不输出脉冲。
  * @param  x X 轴目标位置，单位 STEP，范围 0 ~ 112000。
  * @param  y Y 轴目标位置，单位 STEP，范围 0 ~ 112000。
  * @param  z Z 轴目标位置，单位 STEP，范围 0 ~ 112000。
  * @param  step_hz 最长轴步频，单位 Hz，范围 1 ~ 20000。
  * @retval Motion_Status_t 运动启动结果。
  */
Motion_Status_t Motion_MoveTo(int32_t x, int32_t y, int32_t z, uint32_t step_hz)
{
  return Motion_MoveToEx(x, y, z, step_hz, MOTION_DEFAULT_ACCEL_HZ_S);
}

Motion_Status_t Motion_MoveToEx(int32_t x,
                                int32_t y,
                                int32_t z,
                                uint32_t step_hz,
                                uint32_t accel_hz_s)
{
  uint32_t x_steps;
  uint32_t y_steps;
  uint32_t z_steps;
  uint32_t start_hz;

  if (motion_busy != 0U)
  {
    motion_last_status = MOTION_ERR_BUSY;
    return MOTION_ERR_BUSY;
  }

  if ((step_hz < MOTION_MIN_STEP_HZ) || (step_hz > MOTION_MAX_STEP_HZ))
  {
    motion_last_status = MOTION_ERR_PARAM;
    return MOTION_ERR_PARAM;
  }

  if ((Motion_IsTargetInRange(x) == 0U) ||
      (Motion_IsTargetInRange(y) == 0U) ||
      (Motion_IsTargetInRange(z) == 0U))
  {
    motion_last_status = MOTION_ERR_RANGE;
    return MOTION_ERR_RANGE;
  }

  x_steps = Motion_Abs32(x - motion_x.pos);
  y_steps = Motion_Abs32(y - motion_y.pos);
  z_steps = Motion_Abs32(z - motion_z.pos);
  motion_total_steps = Motion_Max3(x_steps, y_steps, z_steps);

  if (motion_total_steps == 0U)
  {
    motion_last_status = MOTION_OK;
    return MOTION_OK;
  }

  Motion_PrepareAxis(&motion_x, x);
  Motion_PrepareAxis(&motion_y, y);
  Motion_PrepareAxis(&motion_z, z);
  if (Motion_IsMoveLimitActive() != 0U)
  {
    motion_last_status = MOTION_ERR_LIMIT;
    return MOTION_ERR_LIMIT;
  }

  Motion_SetDirPins();
  Motion_ClearStepPins();
  Motion_EnableAxes();

  start_hz = (step_hz < MOTION_START_STEP_HZ) ? step_hz : MOTION_START_STEP_HZ;
  motion_start_step_hz = start_hz;
  motion_target_step_hz = step_hz;
  motion_accel_steps = Motion_CalcAccelSteps(start_hz, step_hz, accel_hz_s, motion_total_steps);
  motion_decel_steps = motion_accel_steps;
  motion_current_step_hz = (motion_accel_steps == 0U) ? step_hz : start_hz;
  Motion_SetTimerStepHz(motion_current_step_hz);

  motion_remain_steps = motion_total_steps;
  motion_step_high = 0U;
  motion_busy = 1U;
  motion_last_status = MOTION_OK;

  if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK)
  {
    Motion_Finish(MOTION_ERR_PARAM, 1U);
    return MOTION_ERR_PARAM;
  }

  return MOTION_OK;
}


Motion_Status_t Motion_XYVelocity(int16_t vx_hz, int16_t vy_hz)
{
  uint32_t x_hz = Motion_Abs32((int32_t)vx_hz);
  uint32_t y_hz = Motion_Abs32((int32_t)vy_hz);
  uint32_t master_hz = (x_hz > y_hz) ? x_hz : y_hz;

  if ((x_hz > MOTION_MAX_STEP_HZ) || (y_hz > MOTION_MAX_STEP_HZ))
  {
    motion_last_status = MOTION_ERR_PARAM;
    return MOTION_ERR_PARAM;
  }

  if (master_hz == 0U)
  {
    Motion_XYVelocityStop();
    return MOTION_OK;
  }

  if ((motion_busy != 0U) && (motion_xy_velocity_mode == 0U))
  {
    motion_last_status = MOTION_ERR_BUSY;
    return MOTION_ERR_BUSY;
  }

  if (motion_xy_velocity_mode != 0U)
  {
    Motion_UpdateXYVelocityRuntime(vx_hz, vy_hz, x_hz, y_hz, master_hz);
    if (Motion_IsMoveLimitActive() != 0U)
    {
      Motion_Finish(MOTION_ERR_LIMIT, 0U);
      return MOTION_ERR_LIMIT;
    }
    motion_last_status = MOTION_OK;
    return MOTION_OK;
  }

  HAL_TIM_Base_Stop_IT(&htim2);
  Motion_ClearStepPins();

  Motion_UpdateXYVelocityRuntime(vx_hz, vy_hz, x_hz, y_hz, master_hz);

  if (Motion_IsMoveLimitActive() != 0U)
  {
    Motion_Finish(MOTION_ERR_LIMIT, 0U);
    return MOTION_ERR_LIMIT;
  }

  Motion_EnableAxes();
  Motion_SetTimerStepHz(master_hz);
  motion_last_status = MOTION_OK;

  if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK)
  {
    Motion_Finish(MOTION_ERR_PARAM, 1U);
    return MOTION_ERR_PARAM;
  }

  return MOTION_OK;
}

void Motion_XYVelocityStop(void)
{
  if (motion_xy_velocity_mode == 0U)
  {
    return;
  }

  HAL_TIM_Base_Stop_IT(&htim2);
  Motion_ClearStepPins();
  motion_step_high = 0U;
  motion_xy_velocity_mode = 0U;
  motion_busy = 0U;
  motion_remain_steps = 0U;
  motion_current_step_hz = 0U;
  motion_last_status = MOTION_OK;

  /* 连续对中停止后保持三轴使能，防止滑台和 Z 轴掉力矩。 */
  Motion_EnableAxes();
}

uint8_t Motion_IsXYVelocityMode(void)
{
  return motion_xy_velocity_mode;
}

/**
  * @brief  立即停止当前三轴运动。
  * @note   复位/启动命令会调用本函数打断当前动作。这里只停止 STEP 插补，
  *         不关闭 X/Y/Z 轴使能，避免复位途中出现类似断电的掉轴现象；
  *         Z_EN 继续保持低电平使能。
  * @param  无
  * @retval 无
  */
void Motion_Stop(void)
{
  Motion_Finish(MOTION_OK, 0U);
  Motion_EnableAxes();
}

/**
  * @brief  查询三轴运动模块是否正在运动。
  * @param  无
  * @retval 0 表示空闲，非 0 表示正在运动。
  */
uint8_t Motion_IsBusy(void)
{
  return motion_busy;
}

/**
  * @brief  获取 X 轴当前软件位置。
  * @param  无
  * @retval X 轴当前位置，单位 STEP，正常范围 0 ~ 112000。
  */
int32_t Motion_GetXPos(void)
{
  return motion_x.pos;
}

/**
  * @brief  获取 Y 轴当前软件位置。
  * @param  无
  * @retval Y 轴当前位置，单位 STEP，正常范围 0 ~ 112000。
  */
int32_t Motion_GetYPos(void)
{
  return motion_y.pos;
}

/**
  * @brief  获取 Z 轴当前软件位置。
  * @param  无
  * @retval Z 轴当前位置，单位 STEP，正常范围 0 ~ 112000。
  */
int32_t Motion_GetZPos(void)
{
  return motion_z.pos;
}

/**
  * @brief  获取最近一次运动控制状态。
  * @param  无
  * @retval Motion_Status_t 最近一次运动启动或停止状态。
  */
Motion_Status_t Motion_GetLastStatus(void)
{
  return motion_last_status;
}

uint32_t Motion_GetCurrentStepHz(void)
{
  return motion_current_step_hz;
}

uint32_t Motion_GetRemainingSteps(void)
{
  return motion_remain_steps;
}

void Motion_ConveyorEnable(void)
{
  HAL_GPIO_WritePin(CONV_EN_GPIO_Port, CONV_EN_Pin, MOTION_EN_ACTIVE_STATE);
}

void Motion_ConveyorDisable(void)
{
  HAL_GPIO_WritePin(CONV_EN_GPIO_Port, CONV_EN_Pin, MOTION_EN_INACTIVE_STATE);
}

HAL_StatusTypeDef Motion_ConveyorRun(uint32_t step_hz, int8_t dir)
{
  uint32_t period;

  if ((step_hz < MOTION_CONVEYOR_MIN_HZ) || (step_hz > MOTION_MAX_STEP_HZ))
  {
    motion_last_status = MOTION_ERR_PARAM;
    return HAL_ERROR;
  }

  period = (MOTION_TIMER_CLK_HZ / step_hz) - 1U;
  HAL_GPIO_WritePin(CONV_DIR_GPIO_Port,
                    CONV_DIR_Pin,
                    (dir >= 0) ? MOTION_DIR_POS_STATE : MOTION_DIR_NEG_STATE);
  Motion_ConveyorEnable();
  HAL_TIM_PWM_Stop(&htim11, TIM_CHANNEL_1);
  __HAL_TIM_SET_AUTORELOAD(&htim11, period);
  __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, (period + 1U) / 2U);
  __HAL_TIM_SET_COUNTER(&htim11, 0U);

  return HAL_TIM_PWM_Start(&htim11, TIM_CHANNEL_1);
}

void Motion_ConveyorStop(void)
{
  HAL_TIM_PWM_Stop(&htim11, TIM_CHANNEL_1);
  __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, 0U);
  Motion_ConveyorDisable();
}

/**
  * @brief  HAL 定时器周期中断回调函数。
  * @note   本模块只处理 TIM2。TIM2 用于三轴插补节拍，采用高/低两相中断生成 STEP 脉冲：
  *         高相位根据插补算法置高需要走步的轴，低相位统一拉低 STEP 引脚。
  * @param  htim HAL 定时器句柄指针，本模块只接受 htim->Instance == TIM2。
  * @retval 无
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM2)
  {
    return;
  }

  if (motion_busy == 0U)
  {
    Motion_ClearStepPins();
    return;
  }

  /* TIM2 使用两相节拍：第一相输出 STEP 高电平，第二相拉低，保证脉冲宽度。 */
  if (motion_step_high != 0U)
  {
    Motion_ClearStepPins();
    motion_step_high = 0U;

    if ((motion_xy_velocity_mode == 0U) && (motion_remain_steps == 0U))
    {
      Motion_Finish(MOTION_OK, 0U);
    }
    return;
  }

  if (Motion_IsMoveLimitActive() != 0U)
  {
    Motion_Finish(MOTION_ERR_LIMIT, 1U);
    return;
  }

  if (motion_xy_velocity_mode != 0U)
  {
    Motion_OutputXYVelocityStepPhase();
  }
  else
  {
    Motion_OutputStepPhase();
  }
}
