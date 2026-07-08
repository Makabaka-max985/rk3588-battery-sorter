#ifndef __MOTION_H__
#define __MOTION_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define MOTION_AXIS_MIN_STEPS      0L
#define MOTION_AXIS_MAX_STEPS      118000L
#define MOTION_MIN_STEP_HZ         1U
#define MOTION_MAX_STEP_HZ         20000U
#define MOTION_START_STEP_HZ       300U
#define MOTION_DEFAULT_ACCEL_HZ_S  8000U
#define MOTION_CONVEYOR_MIN_HZ     16U

typedef enum
{
  MOTION_OK = 0,
  MOTION_ERR_BUSY,
  MOTION_ERR_RANGE,
  MOTION_ERR_LIMIT,
  MOTION_ERR_PARAM
} Motion_Status_t;

/**
  * @brief  初始化三轴直线插补运动控制模块。
  * @note   本函数会清零内部运动状态，并默认当前位置为机械原点 (0, 0, 0)。
  *         调用本函数前，应先完成 MX_GPIO_Init() 和 MX_TIM2_Init()。
  * @param  无
  * @retval 无
  */
void Motion_Init(void);

/**
  * @brief  设置三轴当前软件位置。
  * @note   本函数只修改软件记录的当前位置，不会输出 STEP 脉冲，也不会让电机实际运动。
  *         常用于上电时根据已知机械位置初始化坐标，例如机械已在最大行程点时设置为 (112000, 112000, 112000)。
  *         如果当前正在运动，或输入坐标超出软件行程范围，本函数会直接忽略本次设置。
  * @param  x X 轴当前软件位置，单位为 STEP 脉冲数，范围 MOTION_AXIS_MIN_STEPS ~ MOTION_AXIS_MAX_STEPS。
  * @param  y Y 轴当前软件位置，单位为 STEP 脉冲数，范围 MOTION_AXIS_MIN_STEPS ~ MOTION_AXIS_MAX_STEPS。
  * @param  z Z 轴当前软件位置，单位为 STEP 脉冲数，范围 MOTION_AXIS_MIN_STEPS ~ MOTION_AXIS_MAX_STEPS。
  * @retval 无
  */
void Motion_SetPosition(int32_t x, int32_t y, int32_t z);

/**
  * @brief  启动一次三轴恒速直线插补运动。
  * @note   本函数使用目标坐标形式输入，目标点超出软件行程时直接拒绝运动。
  *         当前版本只做恒速直线插补，不包含 GRBL 的加减速、前瞻规划和 G-code 解析。
  * @param  x X 轴目标位置，单位为 STEP 脉冲数，范围 MOTION_AXIS_MIN_STEPS ~ MOTION_AXIS_MAX_STEPS。
  * @param  y Y 轴目标位置，单位为 STEP 脉冲数，范围 MOTION_AXIS_MIN_STEPS ~ MOTION_AXIS_MAX_STEPS。
  * @param  z Z 轴目标位置，单位为 STEP 脉冲数，范围 MOTION_AXIS_MIN_STEPS ~ MOTION_AXIS_MAX_STEPS。
  * @param  step_hz 最长轴步频，单位 Hz，范围 MOTION_MIN_STEP_HZ ~ MOTION_MAX_STEP_HZ。
  * @retval MOTION_OK        启动成功，或目标点与当前位置相同无需运动。
  * @retval MOTION_ERR_BUSY  当前已有运动正在执行。
  * @retval MOTION_ERR_RANGE 目标坐标超出 0 ~ 112000 步的软件行程范围。
  * @retval MOTION_ERR_LIMIT 启动前检测到硬件限位处于触发状态。
  * @retval MOTION_ERR_PARAM step_hz 参数非法。
  */
Motion_Status_t Motion_MoveTo(int32_t x, int32_t y, int32_t z, uint32_t step_hz);

/**
  * @brief  Start one XYZ linear interpolation move with configurable ramp.
  * @note   accel_hz_s is the longest-axis acceleration in STEP/s^2. Pass 0 to
  *         keep the old constant-speed behavior.
  */
Motion_Status_t Motion_MoveToEx(int32_t x,
                                int32_t y,
                                int32_t z,
                                uint32_t step_hz,
                                uint32_t accel_hz_s);

/**
  * @brief  启动或更新 XY 轴连续速度对中模式。
  * @note   本函数只控制 X/Y 两轴，不改变 Z 轴。vx_hz、vy_hz 单位为 STEP/s，
  *         正负表示方向；两个速度都为 0 时等价于 Motion_XYVelocityStop()。
  *         该模式用于视觉伺服连续跟随，不能和 Motion_MoveTo()/Motion_MoveToEx() 同时运行。
  * @param  vx_hz X 轴速度，单位 STEP/s，范围 -MOTION_MAX_STEP_HZ ~ MOTION_MAX_STEP_HZ。
  * @param  vy_hz Y 轴速度，单位 STEP/s，范围 -MOTION_MAX_STEP_HZ ~ MOTION_MAX_STEP_HZ。
  * @retval MOTION_OK        启动或更新成功。
  * @retval MOTION_ERR_BUSY  普通三轴插补运动正在执行，不能进入速度模式。
  * @retval MOTION_ERR_LIMIT 当前方向限位触发或软件行程已到边界。
  * @retval MOTION_ERR_PARAM 速度参数超范围。
  */
Motion_Status_t Motion_XYVelocity(int16_t vx_hz, int16_t vy_hz);

/**
  * @brief  停止 XY 轴连续速度对中模式。
  * @note   停止后保持 X/Y/Z 三轴使能，用于维持当前位置力矩；复位或急停时仍可调用 Motion_Stop() 关闭使能。
  * @param  无
  * @retval 无
  */
void Motion_XYVelocityStop(void);

/**
  * @brief  查询 XY 轴是否处于连续速度对中模式。
  * @param  无
  * @retval 0 表示未启用，非 0 表示正在速度对中。
  */
uint8_t Motion_IsXYVelocityMode(void);

/**
  * @brief  立即停止当前三轴运动。
  * @note   本函数会停止插补定时器、拉低 STEP 引脚并关闭三轴使能。
  *         停止后当前位置保持为软件已累计到的位置，不会自动回零。
  * @param  无
  * @retval 无
  */
void Motion_Stop(void);

/**
  * @brief  查询三轴运动模块是否正在执行插补运动。
  * @param  无
  * @retval 0 表示空闲，非 0 表示正在运动。
  */
uint8_t Motion_IsBusy(void);

/**
  * @brief  获取 X 轴当前软件位置。
  * @note   位置单位为 STEP 脉冲数，正常范围为 0 ~ 112000。
  * @param  无
  * @retval X 轴当前位置，单位为 STEP 脉冲数。
  */
int32_t Motion_GetXPos(void);

/**
  * @brief  获取 Y 轴当前软件位置。
  * @note   位置单位为 STEP 脉冲数，正常范围为 0 ~ 112000。
  * @param  无
  * @retval Y 轴当前位置，单位为 STEP 脉冲数。
  */
int32_t Motion_GetYPos(void);

/**
  * @brief  获取 Z 轴当前软件位置。
  * @note   位置单位为 STEP 脉冲数，正常范围为 0 ~ 112000。
  * @param  无
  * @retval Z 轴当前位置，单位为 STEP 脉冲数。
  */
int32_t Motion_GetZPos(void);

/**
  * @brief  获取最近一次运动控制状态。
  * @param  无
  * @retval MOTION_OK 表示正常；其他返回值表示最近一次拒绝运动或停止运动的原因。
  */
Motion_Status_t Motion_GetLastStatus(void);

uint32_t Motion_GetCurrentStepHz(void);
uint32_t Motion_GetRemainingSteps(void);

HAL_StatusTypeDef Motion_ConveyorRun(uint32_t step_hz, int8_t dir);
void Motion_ConveyorStop(void);
void Motion_ConveyorEnable(void);
void Motion_ConveyorDisable(void);

#ifdef __cplusplus
}
#endif

#endif /* __MOTION_H__ */
