/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motion.h"
#include "oled.h"
#include "servo.h"
#include "app_protocol.h"
#include <stdio.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  APP_STATE_SERVO_OPEN_START = 0,
  APP_STATE_SERVO_OPEN_WAIT,
  APP_STATE_SERVO_GRIP_START,
  APP_STATE_SERVO_GRIP_WAIT,
  APP_STATE_SERVO_RELEASE_START,
  APP_STATE_SERVO_RELEASE_WAIT,
  APP_STATE_BOOT_ZERO_START,
  APP_STATE_BOOT_ZERO_WAIT,
  APP_STATE_MOTION_DEMO_START,
  APP_STATE_READY,
  APP_STATE_STOPPED,
  APP_STATE_CONTROL_MOVE_START,
  APP_STATE_CONTROL_MOVE_WAIT,
  APP_STATE_PICK_PREPARE_START,
  APP_STATE_PICK_PREPARE_WAIT,
  APP_STATE_PICK_DESCEND_START,
  APP_STATE_PICK_DESCEND_WAIT,
  APP_STATE_PICK_GRIP_START,
  APP_STATE_PICK_GRIP_WAIT,
  APP_STATE_PICK_LIFT_START,
  APP_STATE_PICK_LIFT_WAIT,
  APP_STATE_PICK_DROP_ROTATE_START,
  APP_STATE_PICK_DROP_ROTATE_WAIT,
  APP_STATE_PICK_DROP_MOVE_START,
  APP_STATE_PICK_DROP_MOVE_WAIT,
  APP_STATE_PICK_RELEASE_START,
  APP_STATE_PICK_RELEASE_WAIT,
  APP_STATE_PICK_RETURN_START,
  APP_STATE_PICK_RETURN_WAIT,
  APP_STATE_PICK_SERVO_HOME_START,
  APP_STATE_PICK_SERVO_HOME_WAIT,
  APP_STATE_CALIB_START_MOVE_START,
  APP_STATE_CALIB_START_MOVE_WAIT,
  APP_STATE_CALIB_Z_DOWN_START,
  APP_STATE_CALIB_Z_DOWN_WAIT,
  APP_STATE_CALIB_READY,
  APP_STATE_CALIB_MOVE_START,
  APP_STATE_CALIB_MOVE_WAIT,
  APP_STATE_ERROR
} App_State_t;

typedef struct
{
  int32_t pick_z_steps;      /* 抓取下降 Z 轴坐标，单位 STEP。 */
  uint16_t open_pulse_us;    /* 夹爪套入电池前的开口 PWM，单位 us。 */
  uint16_t grip_pulse_us;    /* 夹住当前电池类型的闭合 PWM，单位 us。 */
  int32_t drop_x_steps;      /* 分类盒 X 轴坐标，单位 STEP。 */
  int32_t drop_y_steps;      /* 分类盒 Y 轴坐标，单位 STEP。 */
  int32_t drop_z_steps;      /* 分类盒投放 Z 轴坐标，单位 STEP。 */
} App_ObjectProfile_t;

typedef struct
{
  uint8_t active;            /* 当前是否有正在执行的抓取任务。 */
  uint8_t seq;               /* 上位机抓取命令序号，用于 ACK/DONE 对应。 */
  uint8_t object_type;       /* 电池类型编号：0-AA，1-AAA，2-9V，3-锂电。 */
  float x_input;             /* 上位机发送的 X 坐标，未标定时通常为像素坐标。 */
  float y_input;             /* 上位机发送的 Y 坐标，未标定时通常为像素坐标。 */
  float yaw_deg;             /* 视觉识别出的电池角度，单位度。 */
  int32_t x_steps;           /* 换算后的抓取 X 轴坐标，单位 STEP。 */
  int32_t y_steps;           /* 换算后的抓取 Y 轴坐标，单位 STEP。 */
  int32_t pick_z_steps;      /* 抓取下降 Z 轴坐标，单位 STEP。 */
  int32_t lift_z_steps;      /* 抓取和搬运时的抬升 Z 轴坐标，单位 STEP。 */
  int32_t drop_x_steps;      /* 分类盒 X 轴坐标，单位 STEP。 */
  int32_t drop_y_steps;      /* 分类盒 Y 轴坐标，单位 STEP。 */
  int32_t drop_z_steps;      /* 分类盒投放 Z 轴坐标，单位 STEP。 */
  uint16_t rotate_pulse_us;  /* 视觉角度分段标定后的旋转舵机 PWM，单位 us。 */
  uint16_t open_pulse_us;    /* 当前电池类型的夹爪开口 PWM，单位 us。 */
  uint16_t grip_pulse_us;    /* 当前电池类型的夹爪闭合 PWM，单位 us。 */
} App_PickJob_t;

typedef struct
{
  uint8_t seq;               /* 上位机控制命令序号，用于 ACK/DONE 对应。 */
  const char *message;       /* 返回给上位机的状态文本，例如 reset/start。 */
  int32_t x_steps;           /* 人工控制移动的 X 轴目标坐标，单位 STEP。 */
  int32_t y_steps;           /* 人工控制移动的 Y 轴目标坐标，单位 STEP。 */
  int32_t z_steps;           /* 人工控制移动的 Z 轴目标坐标，单位 STEP。 */
  uint32_t step_hz;           /* 人工控制移动速度，单位 STEP/s。 */
  uint8_t sorting_after_done;/* 控制移动完成后是否允许自动分拣。 */
  uint8_t align_move;         /* 是否为视觉居中移动：0-复位/启动，1-居中。 */
  App_State_t done_state;    /* 控制移动完成后进入的应用状态。 */
} App_ControlMove_t;

typedef struct
{
  uint8_t seq;               /* 标定命令序号，用于 ACK/DONE 对应。 */
  int32_t x_steps;           /* 标定移动目标 X。 */
  int32_t y_steps;           /* 标定移动目标 Y。 */
  int32_t z_steps;           /* 标定移动目标 Z。 */
  uint32_t step_hz;          /* 标定移动速度。 */
  const char *message;       /* DONE 返回文本：calib_move/calib_z。 */
} App_CalibMove_t;

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
} App_BinFullInput_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define APP_SERVO_BOOT_TEST_ENABLED   0U      /* 上电是否执行夹爪测试：0-跳过，1-执行。 */
#define APP_SERVO_BOOT_DWELL_MS       500U    /* 上电夹爪测试每个动作的停留时间，单位 ms。 */
#define APP_SERVO_BOOT_SETTLE_MS      300U    /* 上电启动双路 PWM 后等待舵机稳定的时间，单位 ms。 */
#define APP_MOTION_BOOT_DEMO_ENABLED  0U      /* 上电是否执行滑台演示移动：0-跳过，1-执行。 */
#define APP_SORTING_BOOT_ENABLED      0U      /* 上电是否直接允许分拣：0-等待启动按钮，1-直接运行。 */

#define APP_START_X_STEPS             0L      /* 上电时软件记录的 X 轴当前位置，单位 STEP。 */
#define APP_START_Y_STEPS             0L      /* 上电时软件记录的 Y 轴当前位置，单位 STEP。 */
#define APP_START_Z_STEPS             2500L   /* 上电时只记录的 Z 轴当前位置，单位 STEP；上电不输出 STEP 脉冲。 */
#define APP_BOOT_ZERO_Z_STEPS         0L      /* 启动后 Z 轴顶部待机目标坐标，单位 STEP。 */
#define APP_BOOT_ZERO_STEP_HZ         1000U   /* 上电 Z 轴归零速度，单位 STEP/s；先用低速，确认方向和使能后再提高。 */
#define APP_RESET_X_STEPS             0L      /* 复位按钮的 X 轴目标坐标，单位 STEP。 */
#define APP_RESET_Y_STEPS             0L      /* 复位按钮的 Y 轴目标坐标，单位 STEP。 */
#define APP_RESET_Z_STEPS             2500L   /* 复位按钮的 Z 轴目标坐标，单位 STEP。 */
#define APP_RUN_X_STEPS               15000L  /* 启动按钮的 X 轴待机坐标，单位 STEP。 */
#define APP_RUN_Y_STEPS               60000L  /* 启动按钮的 Y 轴待机坐标，单位 STEP。 */
#define APP_RUN_Z_STEPS               0L      /* 启动按钮的 Z 轴待机坐标，单位 STEP。 */
#define APP_DEMO_X_STEPS              0L      /* 上电演示移动的 X 轴目标坐标，单位 STEP。 */
#define APP_DEMO_Y_STEPS              0L      /* 上电演示移动的 Y 轴目标坐标，单位 STEP。 */
#define APP_DEMO_Z_STEPS              0L      /* 上电演示移动的 Z 轴目标坐标，单位 STEP。 */
#define APP_DEMO_STEP_HZ              10000U  /* 上电演示移动速度，单位 STEP/s。 */

#define APP_CONTROL_STEP_HZ           7000U  /* 复位/启动按钮控制移动速度，单位 STEP/s。 */
#define APP_ALIGN_STEP_HZ_DEFAULT     5000U   /* 视觉居中时 XY 相对移动的默认速度，单位 STEP/s。 */
#define APP_ALIGN_ACCEL_HZ_S          50000U  /* 视觉居中专用加速度，单位 STEP/s^2；越大响应越快，过大会丢步。 */
#define APP_PICK_STEP_HZ              10000U  /* 自动抓取流程中的三轴移动速度，单位 STEP/s。 */
#define APP_PICK_ROTATE_SETTLE_MS     300U    /* 夹爪、旋转舵机和抓取点移动完成后的稳定时间，单位 ms。 */
#define APP_HOME_SERVO_SETTLE_MS      500U    /* 抓取完成回待机点后，两个舵机复位稳定等待时间，单位 ms。 */
#define APP_HOME_GRIPPER_US           1825U   /* 每次抓取完成后的夹爪舵机复位 PWM，单位 us。 */
#define APP_HOME_ROTATE_US            1720U   /* 每次抓取完成后的旋转舵机复位 PWM，单位 us。 */
#define APP_DROP_ROTATE_US            770U    /* 归仓投放前旋转舵机固定水平姿态；方向相反时现场改为 2500U。 */
#define APP_CALIB_X_STEPS             56000L  /* 标定专用 X 起点；放在中间可避免从 APP_RUN_X=25000 往负方向约 24000 后触发软件边界。 */
#define APP_CALIB_Y_STEPS             56000L  /* 标定专用 Y 起点；只用于夹爪落点标定，不影响启动/复位/自动抓取。 */
#define APP_CALIB_Z_STEPS             2200L   /* 夹爪落点标定时 Z 轴下降到的夹取高度。 */
#define APP_CALIB_STEP_HZ             APP_CONTROL_STEP_HZ  /* 夹爪落点标定启动速度，与启动按钮速度一致。 */
#define APP_ROTATE_YAW_0_US           770U    /* 视觉 yaw=0 度时的旋转舵机标定 PWM。 */
#define APP_ROTATE_YAW_90_US          1720U   /* 视觉 yaw=90 度时的旋转舵机标定 PWM。 */
#define APP_ROTATE_YAW_180_US         2500U   /* 视觉 yaw 接近 180 度时的旋转舵机标定 PWM。 */
#define APP_CONVEYOR_AUTO_ENABLED     0U      /* 传送带只允许由上位机“分拣”按钮手动触发：0-关闭自动运行。 */
#define APP_CONVEYOR_STEP_HZ          800U    /* 传送带步进电机速度，单位 STEP/s。 */
#define APP_CONVEYOR_DIR              1       /* 传送带方向：1-正向，0-反向，按接线实际调整。 */
#define APP_CONVEYOR_MANUAL_STEPS     3200U    /* 上位机“分拣”按钮每次让传送带反转的步数。 */
#define APP_CONVEYOR_MANUAL_DIR       (-1)    /* 手动分拣按钮方向：-1 表示相对正常进料方向反转。 */
#define APP_CONVEYOR_MANUAL_MS        ((APP_CONVEYOR_MANUAL_STEPS * 1000U + APP_CONVEYOR_STEP_HZ - 1U) / APP_CONVEYOR_STEP_HZ)

#define APP_BIN_FULL_COUNT            5U      /* 五个电池仓满仓红外输入。 */
#define APP_BIN_FULL_ACTIVE_STATE     GPIO_PIN_RESET /* 低电平表示满仓。 */
#define APP_BIN_FULL_SAMPLE_MS        50U     /* 满仓红外扫描周期，单位 ms。 */
#define APP_BIN_FULL_CONFIRM_MS       3000U   /* 连续低电平 3 秒才确认满仓。 */
#define APP_BIN_CLEAR_CONFIRM_MS      3000U   /* 连续高电平 3 秒才解除满仓。 */

/*
 * 上位机坐标到滑台 STEP 的线性标定。
 * 调试初期 ELF2 可以直接发送像素坐标，此时保持 1.0f 便于串口联调；
 * 正式比赛前建议在上位机完成像素->mm 标定，或在这里填入 STEP/mm 与
 * 原点偏置，让 request.x/request.y 能准确落到滑台坐标系。
 */
#define APP_X_INPUT_SCALE_STEPS_PER_UNIT   1.0f  /* 上位机 X 输入到 STEP 的比例系数。 */
#define APP_Y_INPUT_SCALE_STEPS_PER_UNIT   1.0f  /* 上位机 Y 输入到 STEP 的比例系数。 */
#define APP_X_INPUT_OFFSET_STEPS           0.0f  /* 上位机 X 输入换算后的零点偏移，单位 STEP。 */
#define APP_Y_INPUT_OFFSET_STEPS           0.0f  /* 上位机 Y 输入换算后的零点偏移，单位 STEP。 */
#define APP_PICK_USE_CURRENT_XY       1U      /* 视觉居中后抓取时使用当前 X/Y 坐标，不再按像素坐标移动。 */

#define APP_LIFT_Z_STEPS              0L      /* 抓取和搬运时抬升到顶部原点，单位 STEP。 */
#define APP_PICK_Z_AA_STEPS           2300L   /* AA 电池统一抓取下降坐标，单位 STEP。 */
#define APP_PICK_Z_AAA_STEPS          2300L   /* AAA 电池统一抓取下降坐标，单位 STEP。 */
#define APP_PICK_Z_9V_STEPS           2300L   /* 9V 方块电池统一抓取下降坐标，单位 STEP。 */
#define APP_PICK_Z_LI_STEPS           2300L   /* 锂电池统一抓取下降坐标，单位 STEP。 */

/*
 * 夹爪 PWM 标定表，单位 us。
 * 当前机构中 PWM 越小夹爪越张开，PWM 越大夹爪越闭合。
 * 所有类型抓取前均张开到 1000 us；夹紧值使用实测标定，夹紧后不自动回退。
 */
#define APP_GRIPPER_AA_OPEN_US        1420U   /* AA 电池抓取前夹爪开口 PWM，单位 us。 */
#define APP_GRIPPER_AA_GRIP_US        1750U   /* AA 电池夹紧 PWM，单位 us。 */
#define APP_GRIPPER_AAA_OPEN_US       1420U   /* AAA 电池抓取前夹爪开口 PWM，单位 us。 */
#define APP_GRIPPER_AAA_GRIP_US       1740U   /* AAA 电池夹紧 PWM，单位 us。 */
#define APP_GRIPPER_9V_OPEN_US        1270U   /* 9V 方块电池抓取前夹爪开口 PWM，单位 us。 */
#define APP_GRIPPER_9V_GRIP_US        1650U   /* 9V 方块电池夹紧 PWM，单位 us。 */
#define APP_GRIPPER_LI_OPEN_US        1330U   /* 锂电池抓取前夹爪开口 PWM，单位 us。 */
#define APP_GRIPPER_LI_GRIP_US        1700   /* 锂电池夹紧 PWM，单位 us。 */

#define APP_DROP_AA_X_STEPS           2000L  /* AA 电池分类盒 X 轴坐标，单位 STEP。 */
#define APP_DROP_AA_Y_STEPS           0L  /* AA 电池分类盒 Y 轴坐标，单位 STEP。 */
#define APP_DROP_AAA_X_STEPS          75000L  /* AAA 电池分类盒 X 轴坐标，单位 STEP。 */
#define APP_DROP_AAA_Y_STEPS          0L  /* AAA 电池分类盒 Y 轴坐标，单位 STEP。 */
#define APP_DROP_9V_X_STEPS           110000L  /* 9V 方块电池分类盒 X 轴坐标，单位 STEP。 */
#define APP_DROP_9V_Y_STEPS           0L  /* 9V 方块电池分类盒 Y 轴坐标，单位 STEP。 */
#define APP_DROP_LI_X_STEPS           118000L  /* 锂电池分类盒 X 轴坐标，单位 STEP。 */
#define APP_DROP_LI_Y_STEPS           55000L  /* 锂电池分类盒 Y 轴坐标，单位 STEP。 */
#define APP_DROP_Z_STEPS              0L      /* 分类盒投放 Z 轴坐标，单位 STEP。 */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint32_t oled_tick = 0U;
static char oled_buf[17];
static Motion_Status_t motion_status = MOTION_OK;
static App_State_t app_state = APP_STATE_STOPPED;
static uint32_t app_state_tick = 0U;
static App_PickJob_t pick_job = {0};
static App_ControlMove_t control_move = {0};
static App_CalibMove_t calib_move = {0};
static uint8_t conveyor_running = 0U;
static uint8_t conveyor_manual_active = 0U;
static uint8_t conveyor_manual_seq = 0U;
static uint8_t conveyor_manual_restore_accepting = 0U;
static uint32_t conveyor_manual_start_ms = 0U;
static uint8_t app_sorting_enabled = APP_SORTING_BOOT_ENABLED;
static uint8_t pick_prepare_settling = 0U;
static const App_ObjectProfile_t object_profiles[] =
{
  /* type 0: AA 电池。 */
  { APP_PICK_Z_AA_STEPS,  APP_GRIPPER_AA_OPEN_US,  APP_GRIPPER_AA_GRIP_US,  APP_DROP_AA_X_STEPS,  APP_DROP_AA_Y_STEPS,  APP_DROP_Z_STEPS },
  /* type 1: AAA 电池。 */
  { APP_PICK_Z_AAA_STEPS, APP_GRIPPER_AAA_OPEN_US, APP_GRIPPER_AAA_GRIP_US, APP_DROP_AAA_X_STEPS, APP_DROP_AAA_Y_STEPS, APP_DROP_Z_STEPS },
  /* type 2: 9V 方块电池。 */
  { APP_PICK_Z_9V_STEPS,  APP_GRIPPER_9V_OPEN_US,  APP_GRIPPER_9V_GRIP_US,  APP_DROP_9V_X_STEPS,  APP_DROP_9V_Y_STEPS,  APP_DROP_Z_STEPS },
  /* type 3: 锂电池。 */
  { APP_PICK_Z_LI_STEPS,  APP_GRIPPER_LI_OPEN_US,  APP_GRIPPER_LI_GRIP_US,  APP_DROP_LI_X_STEPS,  APP_DROP_LI_Y_STEPS,  APP_DROP_Z_STEPS },
};
static const App_BinFullInput_t bin_full_inputs[APP_BIN_FULL_COUNT] =
{
  /* bit0: AA 仓，测试代码确认 B1=PB1。 */
  { BIN_FULL_1_GPIO_Port, BIN_FULL_1_Pin },
  /* bit1: AAA 仓，测试代码确认 B2=PB0。 */
  { BIN_FULL_2_GPIO_Port, BIN_FULL_2_Pin },
  /* bit2: 9V 仓，测试代码确认 B3=PA4。 */
  { BIN_FULL_3_GPIO_Port, BIN_FULL_3_Pin },
  /* bit3: 锂电仓，测试代码确认 B4=PC2。 */
  { BIN_FULL_4_GPIO_Port, BIN_FULL_4_Pin },
  /* bit4: 危险电池仓，测试代码确认 B5=PC3。 */
  { BIN_FULL_5_GPIO_Port, BIN_FULL_5_Pin },
};
static uint32_t bin_full_sample_tick = 0U;
static uint8_t bin_full_stable_mask = 0U;
static uint8_t bin_full_raw_last_mask = 0U;
static uint32_t bin_full_raw_change_tick[APP_BIN_FULL_COUNT] = {0U};
static uint8_t bin_full_initialized = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void App_SetState(App_State_t state, uint32_t now_ms);
static void App_Task(uint32_t now_ms);
static const char *App_StateText(void);
static uint8_t App_LoadPickJob(const LowerProtocol_PickRequest_t *request);
#if (APP_PICK_USE_CURRENT_XY == 0U)
static uint8_t App_InputToAxisSteps(float input,
                                    float scale,
                                    float offset,
                                    int32_t *steps);
#endif
static uint16_t App_YawToRotatePulse(float yaw_deg);
static const char *App_MotionStatusText(void);
static void App_SetConveyor(uint8_t run);
static void App_StartManualConveyorReverse(uint8_t seq, uint32_t now_ms);
static void App_ManualConveyorTask(uint32_t now_ms);
static void App_FailPick(const char *message, uint32_t now_ms);
static uint8_t App_IsMotionFinishedOk(const char *message, uint32_t now_ms);
static void App_HandleControlRequest(uint32_t now_ms);
static void App_HandleAlignVelocityRequest(uint32_t now_ms);
static void App_FailControl(const char *message, uint32_t now_ms);
static void App_FailCalib(const char *message, uint32_t now_ms);
static uint8_t App_IsAxisTargetInRange(int32_t target_steps);
static uint8_t App_ReadBinFullRawMask(void);
static void App_BinFullMonitorInit(uint32_t now_ms);
static void App_BinFullMonitorTask(uint32_t now_ms);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint8_t App_ReadBinFullRawMask(void)
{
  uint8_t mask = 0U;
  uint8_t i;

  for (i = 0U; i < APP_BIN_FULL_COUNT; ++i)
  {
    if (HAL_GPIO_ReadPin(bin_full_inputs[i].port, bin_full_inputs[i].pin) == APP_BIN_FULL_ACTIVE_STATE)
    {
      mask |= (uint8_t)(1U << i);
    }
  }

  return (uint8_t)(mask & 0x1FU);
}

static void App_BinFullMonitorInit(uint32_t now_ms)
{
  uint8_t i;

  bin_full_stable_mask = App_ReadBinFullRawMask();
  bin_full_raw_last_mask = bin_full_stable_mask;
  bin_full_sample_tick = now_ms;
  bin_full_initialized = 1U;

  for (i = 0U; i < APP_BIN_FULL_COUNT; ++i)
  {
    bin_full_raw_change_tick[i] = now_ms;
  }

  /* 上电主动上报一次初始满仓状态。该帧是异步状态帧，不影响 ACK/DONE。 */
  LowerProtocol_SendBinFullStatus(bin_full_stable_mask);
}

static void App_BinFullMonitorTask(uint32_t now_ms)
{
  uint8_t raw_mask;
  uint8_t changed = 0U;
  uint8_t i;

  if (bin_full_initialized == 0U)
  {
    App_BinFullMonitorInit(now_ms);
    return;
  }

  if ((uint32_t)(now_ms - bin_full_sample_tick) < APP_BIN_FULL_SAMPLE_MS)
  {
    return;
  }
  bin_full_sample_tick = now_ms;

  raw_mask = App_ReadBinFullRawMask();

  for (i = 0U; i < APP_BIN_FULL_COUNT; ++i)
  {
    uint8_t bit = (uint8_t)(1U << i);
    uint8_t raw_bit = (uint8_t)(raw_mask & bit);
    uint8_t last_raw_bit = (uint8_t)(bin_full_raw_last_mask & bit);
    uint8_t stable_bit = (uint8_t)(bin_full_stable_mask & bit);
    uint32_t confirm_ms;

    if (raw_bit != last_raw_bit)
    {
      bin_full_raw_change_tick[i] = now_ms;
      if (raw_bit != 0U)
      {
        bin_full_raw_last_mask |= bit;
      }
      else
      {
        bin_full_raw_last_mask &= (uint8_t)(~bit);
      }
      continue;
    }

    if (raw_bit == stable_bit)
    {
      continue;
    }

    confirm_ms = (raw_bit != 0U) ? APP_BIN_FULL_CONFIRM_MS : APP_BIN_CLEAR_CONFIRM_MS;
    if ((uint32_t)(now_ms - bin_full_raw_change_tick[i]) >= confirm_ms)
    {
      if (raw_bit != 0U)
      {
        bin_full_stable_mask |= bit;
      }
      else
      {
        bin_full_stable_mask &= (uint8_t)(~bit);
      }
      changed = 1U;
    }
  }

  if (changed != 0U)
  {
    LowerProtocol_SendBinFullStatus(bin_full_stable_mask);
  }
}

static void App_SetState(App_State_t state, uint32_t now_ms)
{
  uint8_t accepting;

  app_state = state;
  app_state_tick = now_ms;
  accepting = ((state == APP_STATE_READY) && (app_sorting_enabled != 0U)) ? 1U : 0U;
  LowerProtocol_SetAccepting(accepting);
  App_SetConveyor(accepting);
}

static const char *App_StateText(void)
{
  switch (app_state)
  {
    case APP_STATE_SERVO_OPEN_START:
    case APP_STATE_SERVO_OPEN_WAIT:
      return "OPEN";
    case APP_STATE_SERVO_GRIP_START:
    case APP_STATE_SERVO_GRIP_WAIT:
      return "GRIP";
    case APP_STATE_SERVO_RELEASE_START:
    case APP_STATE_SERVO_RELEASE_WAIT:
      return "REL";
    case APP_STATE_BOOT_ZERO_START:
    case APP_STATE_BOOT_ZERO_WAIT:
      return "BOOT-Z";
    case APP_STATE_MOTION_DEMO_START:
      return "MOVE";
    case APP_STATE_READY:
      return (Motion_IsXYVelocityMode() != 0U) ? "TRACK" : "RUN";
    case APP_STATE_STOPPED:
      return "STOP";
    case APP_STATE_CONTROL_MOVE_START:
    case APP_STATE_CONTROL_MOVE_WAIT:
      if (control_move.align_move != 0U)
      {
        return "ALIGN";
      }
      return (control_move.sorting_after_done != 0U) ? "START" : "RESET";
    case APP_STATE_PICK_PREPARE_START:
    case APP_STATE_PICK_PREPARE_WAIT:
      return "P-PREP";
    case APP_STATE_PICK_DESCEND_START:
    case APP_STATE_PICK_DESCEND_WAIT:
      return "P-Z";
    case APP_STATE_PICK_GRIP_START:
    case APP_STATE_PICK_GRIP_WAIT:
      return "P-GRIP";
    case APP_STATE_PICK_LIFT_START:
    case APP_STATE_PICK_LIFT_WAIT:
      return "P-LIFT";
    case APP_STATE_PICK_DROP_ROTATE_START:
    case APP_STATE_PICK_DROP_ROTATE_WAIT:
      return "P-ROT";
    case APP_STATE_PICK_DROP_MOVE_START:
    case APP_STATE_PICK_DROP_MOVE_WAIT:
      return "P-DROP";
    case APP_STATE_PICK_RELEASE_START:
    case APP_STATE_PICK_RELEASE_WAIT:
      return "P-REL";
    case APP_STATE_PICK_RETURN_START:
    case APP_STATE_PICK_RETURN_WAIT:
      return "P-HOME";
    case APP_STATE_PICK_SERVO_HOME_START:
    case APP_STATE_PICK_SERVO_HOME_WAIT:
      return "P-SERVO";
    case APP_STATE_CALIB_START_MOVE_START:
    case APP_STATE_CALIB_START_MOVE_WAIT:
      return "C-RUN";
    case APP_STATE_CALIB_Z_DOWN_START:
    case APP_STATE_CALIB_Z_DOWN_WAIT:
      return "C-Z";
    case APP_STATE_CALIB_READY:
      return "C-READY";
    case APP_STATE_CALIB_MOVE_START:
    case APP_STATE_CALIB_MOVE_WAIT:
      return "C-MOVE";
    case APP_STATE_ERROR:
    default:
      return "ERR";
  }
}

#if (APP_PICK_USE_CURRENT_XY == 0U)
static uint8_t App_InputToAxisSteps(float input,
                                    float scale,
                                    float offset,
                                    int32_t *steps)
{
  float axis_steps;

  if (steps == NULL)
  {
    return 0U;
  }

  axis_steps = offset + input * scale;
  if ((axis_steps < (float)MOTION_AXIS_MIN_STEPS) ||
      (axis_steps > (float)MOTION_AXIS_MAX_STEPS))
  {
    return 0U;
  }

  *steps = (int32_t)(axis_steps + 0.5f);
  return 1U;
}
#endif

static uint16_t App_YawToRotatePulse(float yaw_deg)
{
  float pulse_us;

  /* 拒绝 NaN/极端异常输入，避免归一化循环失控。 */
  if ((yaw_deg != yaw_deg) || (yaw_deg < -36000.0f) || (yaw_deg > 36000.0f))
  {
    return SERVO_ROTATE_INITIAL_US;
  }

  while (yaw_deg < 0.0f)
  {
    yaw_deg += 180.0f;
  }
  while (yaw_deg >= 180.0f)
  {
    yaw_deg -= 180.0f;
  }

  if (yaw_deg <= 90.0f)
  {
    pulse_us = (float)APP_ROTATE_YAW_0_US +
               yaw_deg * (float)(APP_ROTATE_YAW_90_US - APP_ROTATE_YAW_0_US) / 90.0f;
  }
  else
  {
    pulse_us = (float)APP_ROTATE_YAW_90_US +
               (yaw_deg - 90.0f) *
               (float)(APP_ROTATE_YAW_180_US - APP_ROTATE_YAW_90_US) / 90.0f;
  }

  return (uint16_t)(pulse_us + 0.5f);
}

static const char *App_MotionStatusText(void)
{
  if (Motion_IsBusy() != 0U)
  {
    return "BUSY";
  }

  switch (Motion_GetLastStatus())
  {
    case MOTION_OK:
      return "OK";
    case MOTION_ERR_BUSY:
      return "BUSY";
    case MOTION_ERR_RANGE:
      return "RANGE";
    case MOTION_ERR_LIMIT:
      return "LIMIT";
    case MOTION_ERR_PARAM:
    default:
      return "PARAM";
  }
}

static uint8_t App_IsAxisTargetInRange(int32_t target_steps)
{
  return ((target_steps >= MOTION_AXIS_MIN_STEPS) &&
          (target_steps <= MOTION_AXIS_MAX_STEPS)) ? 1U : 0U;
}

static void App_SetConveyor(uint8_t run)
{
#if (APP_CONVEYOR_AUTO_ENABLED != 0U)
  if (conveyor_manual_active != 0U)
  {
    return;
  }

  if (run != 0U)
  {
    if (conveyor_running == 0U)
    {
      if (Motion_ConveyorRun(APP_CONVEYOR_STEP_HZ, APP_CONVEYOR_DIR) == HAL_OK)
      {
        conveyor_running = 1U;
      }
    }
    return;
  }
#endif

  /* 自动传送带关闭时，任何非手动流程都必须保证传送带停住。
   * 只有 App_StartManualConveyorReverse() 可以启动 conveyor_running。
   */
  (void)run;
  if ((conveyor_manual_active == 0U) && (conveyor_running != 0U))
  {
    Motion_ConveyorStop();
    conveyor_running = 0U;
  }
}

static void App_StartManualConveyorReverse(uint8_t seq, uint32_t now_ms)
{
  uint8_t accepting_before_manual;

  if ((conveyor_manual_active != 0U) ||
      (Motion_IsBusy() != 0U) ||
      (Motion_IsXYVelocityMode() != 0U) ||
      (Servo_IsBusy() != 0U))
  {
    LowerProtocol_SendNack(seq, "busy");
    return;
  }

  accepting_before_manual = ((app_state == APP_STATE_READY) && (app_sorting_enabled != 0U)) ? 1U : 0U;

  LowerProtocol_ClearAlignRequests();
  LowerProtocol_SetAccepting(0U);

  if (conveyor_running != 0U)
  {
    Motion_ConveyorStop();
    conveyor_running = 0U;
  }

  if (Motion_ConveyorRun(APP_CONVEYOR_STEP_HZ, APP_CONVEYOR_MANUAL_DIR) != HAL_OK)
  {
    if (accepting_before_manual != 0U)
    {
      LowerProtocol_SetAccepting(1U);
      App_SetConveyor(1U);
    }
    LowerProtocol_SendNack(seq, "conv");
    return;
  }

  conveyor_manual_active = 1U;
  conveyor_manual_seq = seq;
  conveyor_manual_restore_accepting = accepting_before_manual;
  conveyor_manual_start_ms = now_ms;
  conveyor_running = 1U;
  LowerProtocol_SendAck(seq, "conv_rev");
}

static void App_ManualConveyorTask(uint32_t now_ms)
{
  uint8_t restore_accepting;

  if (conveyor_manual_active == 0U)
  {
    return;
  }

  if ((uint32_t)(now_ms - conveyor_manual_start_ms) < APP_CONVEYOR_MANUAL_MS)
  {
    return;
  }

  Motion_ConveyorStop();
  conveyor_running = 0U;
  restore_accepting = conveyor_manual_restore_accepting;
  conveyor_manual_active = 0U;
  conveyor_manual_restore_accepting = 0U;

  LowerProtocol_SendDone(conveyor_manual_seq, "conv_rev");

  if ((restore_accepting != 0U) &&
      (app_state == APP_STATE_READY) &&
      (app_sorting_enabled != 0U))
  {
    /* 恢复接收视觉分拣命令，但不恢复传送带自动运行。
     * 传送带只能由上位机“分拣”按钮再次触发。
     */
    LowerProtocol_SetAccepting(1U);
  }
}

static void App_FailPick(const char *message, uint32_t now_ms)
{
  if (pick_job.active != 0U)
  {
    LowerProtocol_SendNack(pick_job.seq, message);
  }
  pick_job.active = 0U;
  App_SetState(APP_STATE_ERROR, now_ms);
}

static uint8_t App_IsMotionFinishedOk(const char *message, uint32_t now_ms)
{
  if (Motion_IsBusy() != 0U)
  {
    return 0U;
  }

  if (Motion_GetLastStatus() != MOTION_OK)
  {
    App_FailPick(message, now_ms);
    return 0U;
  }

  return 1U;
}

static void App_FailControl(const char *message, uint32_t now_ms)
{
  LowerProtocol_SendNack(control_move.seq, message);
  app_sorting_enabled = 0U;
  pick_job.active = 0U;
  App_SetState(APP_STATE_ERROR, now_ms);
}

static void App_FailCalib(const char *message, uint32_t now_ms)
{
  LowerProtocol_SendNack(calib_move.seq, message);
  app_sorting_enabled = 0U;
  pick_job.active = 0U;
  App_SetState(APP_STATE_ERROR, now_ms);
}

static void App_HandleControlRequest(uint32_t now_ms)
{
  LowerProtocol_ControlRequest_t request;
  int32_t target_x;
  int32_t target_y;
  int32_t target_z;
  uint32_t step_hz;

  if (LowerProtocol_GetControlRequest(&request) == 0U)
  {
    return;
  }

  if (request.cmd == LOWER_CMD_CONVEYOR_REVERSE)
  {
    App_StartManualConveyorReverse(request.seq, now_ms);
    return;
  }

  if (request.cmd == LOWER_CMD_ALIGN_MOVE)
  {
    if ((app_state != APP_STATE_READY) ||
        (app_sorting_enabled == 0U) ||
        ((Motion_IsBusy() != 0U) && (Motion_IsXYVelocityMode() == 0U)) ||
        (Servo_IsBusy() != 0U))
    {
      LowerProtocol_SendNack(request.seq, "busy");
      return;
    }

    if (Motion_IsXYVelocityMode() != 0U)
    {
      Motion_XYVelocityStop();
    }

    target_x = Motion_GetXPos() + (int32_t)request.dx_steps;
    target_y = Motion_GetYPos() + (int32_t)request.dy_steps;
    if ((App_IsAxisTargetInRange(target_x) == 0U) ||
        (App_IsAxisTargetInRange(target_y) == 0U))
    {
      LowerProtocol_SendNack(request.seq, "range");
      return;
    }

    step_hz = (request.step_hz == 0U) ? APP_ALIGN_STEP_HZ_DEFAULT : (uint32_t)request.step_hz;
    if (step_hz < MOTION_MIN_STEP_HZ)
    {
      step_hz = MOTION_MIN_STEP_HZ;
    }
    if (step_hz > MOTION_MAX_STEP_HZ)
    {
      step_hz = MOTION_MAX_STEP_HZ;
    }
    control_move.seq = request.seq;
    control_move.message = "align";
    control_move.x_steps = target_x;
    control_move.y_steps = target_y;
    control_move.z_steps = Motion_GetZPos();
    control_move.step_hz = step_hz;
    control_move.sorting_after_done = 1U;
    control_move.align_move = 1U;
    control_move.done_state = APP_STATE_READY;
    LowerProtocol_SendAck(request.seq, "align");
    App_SetState(APP_STATE_CONTROL_MOVE_START, now_ms);
    return;
  }

  if (request.cmd == LOWER_CMD_CALIB_START)
  {
    if (Motion_IsXYVelocityMode() != 0U)
    {
      Motion_XYVelocityStop();
    }
    else if (Motion_IsBusy() != 0U)
    {
      Motion_Stop();
    }

    pick_job.active = 0U;
    app_sorting_enabled = 0U;
    LowerProtocol_ClearPickRequest();
    LowerProtocol_ClearAlignRequests();
    Servo_StopTask();

    calib_move.seq = request.seq;
    calib_move.x_steps = APP_CALIB_X_STEPS;
    calib_move.y_steps = APP_CALIB_Y_STEPS;
    calib_move.z_steps = APP_RUN_Z_STEPS;
    calib_move.step_hz = APP_CALIB_STEP_HZ;
    calib_move.message = "calib_ready";
    LowerProtocol_SendAck(request.seq, "calib_start");
    App_SetState(APP_STATE_CALIB_START_MOVE_START, now_ms);
    return;
  }

  if (request.cmd == LOWER_CMD_CALIB_MOVE)
  {
    if ((app_state != APP_STATE_CALIB_READY) ||
        (Motion_IsBusy() != 0U) ||
        (Motion_IsXYVelocityMode() != 0U) ||
        (Servo_IsBusy() != 0U))
    {
      LowerProtocol_SendNack(request.seq, "busy");
      return;
    }

    target_x = Motion_GetXPos() + (int32_t)request.dx_steps;
    target_y = Motion_GetYPos() + (int32_t)request.dy_steps;
    if ((App_IsAxisTargetInRange(target_x) == 0U) ||
        (App_IsAxisTargetInRange(target_y) == 0U))
    {
      LowerProtocol_SendNack(request.seq, "range");
      return;
    }

    step_hz = (request.step_hz == 0U) ? APP_CALIB_STEP_HZ : (uint32_t)request.step_hz;
    if (step_hz < MOTION_MIN_STEP_HZ)
    {
      step_hz = MOTION_MIN_STEP_HZ;
    }
    if (step_hz > MOTION_MAX_STEP_HZ)
    {
      step_hz = MOTION_MAX_STEP_HZ;
    }

    calib_move.seq = request.seq;
    calib_move.x_steps = target_x;
    calib_move.y_steps = target_y;
    calib_move.z_steps = Motion_GetZPos();
    calib_move.step_hz = step_hz;
    calib_move.message = "calib_move";
    LowerProtocol_SendAck(request.seq, "calib_move");
    App_SetState(APP_STATE_CALIB_MOVE_START, now_ms);
    return;
  }

  if (request.cmd == LOWER_CMD_CALIB_Z_TOGGLE)
  {
    if ((app_state != APP_STATE_CALIB_READY) ||
        (Motion_IsBusy() != 0U) ||
        (Motion_IsXYVelocityMode() != 0U) ||
        (Servo_IsBusy() != 0U))
    {
      LowerProtocol_SendNack(request.seq, "busy");
      return;
    }

    target_x = Motion_GetXPos();
    target_y = Motion_GetYPos();
    if (Motion_GetZPos() <= ((APP_CALIB_Z_STEPS + APP_RUN_Z_STEPS) / 2L))
    {
      target_z = APP_CALIB_Z_STEPS;
    }
    else
    {
      target_z = APP_RUN_Z_STEPS;
    }

    if (App_IsAxisTargetInRange(target_z) == 0U)
    {
      LowerProtocol_SendNack(request.seq, "range");
      return;
    }

    calib_move.seq = request.seq;
    calib_move.x_steps = target_x;
    calib_move.y_steps = target_y;
    calib_move.z_steps = target_z;
    calib_move.step_hz = APP_CALIB_STEP_HZ;
    calib_move.message = "calib_z";
    LowerProtocol_SendAck(request.seq, "calib_z");
    App_SetState(APP_STATE_CALIB_MOVE_START, now_ms);
    return;
  }

  if (request.cmd == LOWER_CMD_CALIB_END)
  {
    if (Motion_IsXYVelocityMode() != 0U)
    {
      Motion_XYVelocityStop();
    }
    app_sorting_enabled = 0U;
    LowerProtocol_SendAck(request.seq, "calib_end");
    LowerProtocol_SendDone(request.seq, "calib_end");
    App_SetState(APP_STATE_STOPPED, now_ms);
    return;
  }

  /*
   * 复位/启动按钮属于人工控制命令，优先级高于正在执行的自动分拣。
   * 收到命令后先停止当前动作并清掉未处理的抓取请求，避免旧任务继续执行。
   */
  pick_job.active = 0U;
  LowerProtocol_ClearPickRequest();
  LowerProtocol_ClearAlignRequests();

  /* 复位/启动前停止当前运动，但不能关闭轴使能。
   * 如果处于视觉连续速度模式，使用专门的速度停止函数；
   * 普通插补运动则 Motion_Stop()，其实现已改为保持 X/Y/Z 使能。
   */
  if (Motion_IsXYVelocityMode() != 0U)
  {
    Motion_XYVelocityStop();
  }
  else if (Motion_IsBusy() != 0U)
  {
    Motion_Stop();
  }

  /* 复位过程中不再强制舵机回位；这里只终止夹爪非阻塞任务，保持当前 PWM 输出。 */
  Servo_StopTask();

  if (request.cmd == LOWER_CMD_SORT_RESET)
  {
    control_move.seq = request.seq;
    control_move.message = "reset";
    control_move.x_steps = APP_RESET_X_STEPS;
    control_move.y_steps = APP_RESET_Y_STEPS;
    control_move.z_steps = APP_RESET_Z_STEPS;
    control_move.step_hz = APP_CONTROL_STEP_HZ;
    control_move.sorting_after_done = 0U;
    control_move.align_move = 0U;
    control_move.done_state = APP_STATE_STOPPED;
    app_sorting_enabled = 0U;
    LowerProtocol_SendAck(request.seq, "reset");
    App_SetState(APP_STATE_CONTROL_MOVE_START, now_ms);
    return;
  }

  if (request.cmd == LOWER_CMD_SORT_START)
  {
    control_move.seq = request.seq;
    control_move.message = "start";
    control_move.x_steps = APP_RUN_X_STEPS;
    control_move.y_steps = APP_RUN_Y_STEPS;
    control_move.z_steps = APP_RUN_Z_STEPS;
    control_move.step_hz = APP_CONTROL_STEP_HZ;
    control_move.sorting_after_done = 1U;
    control_move.align_move = 0U;
    control_move.done_state = APP_STATE_READY;
    app_sorting_enabled = 0U;
    LowerProtocol_SendAck(request.seq, "start");
    App_SetState(APP_STATE_CONTROL_MOVE_START, now_ms);
    return;
  }

  LowerProtocol_SendNack(request.seq, "bad_ctrl");
}


static void App_HandleAlignVelocityRequest(uint32_t now_ms)
{
  LowerProtocol_AlignVelRequest_t request;
  uint8_t stop_seq;
  Motion_Status_t status;

  (void)now_ms;

  if (LowerProtocol_GetAlignStopRequest(&stop_seq) != 0U)
  {
    Motion_XYVelocityStop();
    LowerProtocol_SendDone(stop_seq, "align_stop");
    return;
  }

  if (LowerProtocol_GetAlignVelRequest(&request) == 0U)
  {
    return;
  }

  if ((app_state != APP_STATE_READY) ||
      (app_sorting_enabled == 0U) ||
      (Servo_IsBusy() != 0U) ||
      (pick_job.active != 0U))
  {
    LowerProtocol_SendNack(request.seq, "busy");
    return;
  }

  status = Motion_XYVelocity(request.vx_hz, request.vy_hz);
  if (status == MOTION_OK)
  {
    LowerProtocol_SendAck(request.seq, "vel");
  }
  else if (status == MOTION_ERR_LIMIT)
  {
    Motion_XYVelocityStop();
    LowerProtocol_SendNack(request.seq, "limit");
  }
  else if (status == MOTION_ERR_BUSY)
  {
    LowerProtocol_SendNack(request.seq, "busy");
  }
  else
  {
    LowerProtocol_SendNack(request.seq, "vel_err");
  }
}

static uint8_t App_LoadPickJob(const LowerProtocol_PickRequest_t *request)
{
  const App_ObjectProfile_t *profile;

  if ((request == NULL) || (request->object_type > LOWER_OBJ_LI))
  {
    return 0U;
  }

  profile = &object_profiles[request->object_type];

  pick_job.active = 1U;
  pick_job.seq = request->seq;
  pick_job.object_type = request->object_type;
  pick_job.x_input = request->x;
  pick_job.y_input = request->y;
  pick_job.yaw_deg = request->yaw_deg;
#if (APP_PICK_USE_CURRENT_XY != 0U)
  /*
   * 摄像头固定在夹爪附近时，视觉居中完成后当前 X/Y 就是电池上方。
   * 这里不再把像素坐标当成滑台目标，避免居中后又按图像坐标跑偏。
   */
  pick_job.x_steps = Motion_GetXPos();
  pick_job.y_steps = Motion_GetYPos();
#else
  if ((App_InputToAxisSteps(request->x,
                            APP_X_INPUT_SCALE_STEPS_PER_UNIT,
                            APP_X_INPUT_OFFSET_STEPS,
                            &pick_job.x_steps) == 0U) ||
      (App_InputToAxisSteps(request->y,
                            APP_Y_INPUT_SCALE_STEPS_PER_UNIT,
                            APP_Y_INPUT_OFFSET_STEPS,
                            &pick_job.y_steps) == 0U))
  {
    pick_job.active = 0U;
    return 0U;
  }
#endif
  pick_job.pick_z_steps = profile->pick_z_steps;
  pick_job.lift_z_steps = APP_LIFT_Z_STEPS;
  pick_job.drop_x_steps = profile->drop_x_steps;
  pick_job.drop_y_steps = profile->drop_y_steps;
  pick_job.drop_z_steps = profile->drop_z_steps;
  pick_job.rotate_pulse_us = App_YawToRotatePulse(request->yaw_deg);
  pick_job.open_pulse_us = profile->open_pulse_us;
  pick_job.grip_pulse_us = profile->grip_pulse_us;
  pick_prepare_settling = 0U;

  return 1U;
}

static void App_Task(uint32_t now_ms)
{
  HAL_StatusTypeDef servo_status;
  LowerProtocol_PickRequest_t request;

  App_HandleControlRequest(now_ms);
  App_HandleAlignVelocityRequest(now_ms);
  App_ManualConveyorTask(now_ms);

  switch (app_state)
  {
    case APP_STATE_SERVO_OPEN_START:
#if (APP_SERVO_BOOT_TEST_ENABLED == 0U)
      App_SetState(APP_STATE_BOOT_ZERO_START, now_ms);
      break;
#else
      servo_status = Servo_GripperStartRelease();
      if (servo_status == HAL_OK)
      {
        App_SetState(APP_STATE_SERVO_OPEN_WAIT, now_ms);
      }
      else if (servo_status != HAL_BUSY)
      {
        App_SetState(APP_STATE_ERROR, now_ms);
      }
      break;
#endif

    case APP_STATE_SERVO_OPEN_WAIT:
      if ((Servo_IsBusy() == 0U) &&
          ((uint32_t)(now_ms - app_state_tick) >= APP_SERVO_BOOT_DWELL_MS))
      {
        App_SetState(APP_STATE_SERVO_GRIP_START, now_ms);
      }
      break;

    case APP_STATE_SERVO_GRIP_START:
      servo_status = Servo_GripperStartGripSoft();
      if (servo_status == HAL_OK)
      {
        App_SetState(APP_STATE_SERVO_GRIP_WAIT, now_ms);
      }
      else if (servo_status != HAL_BUSY)
      {
        App_SetState(APP_STATE_ERROR, now_ms);
      }
      break;

    case APP_STATE_SERVO_GRIP_WAIT:
      if ((Servo_IsBusy() == 0U) &&
          ((uint32_t)(now_ms - app_state_tick) >= APP_SERVO_BOOT_DWELL_MS))
      {
        App_SetState(APP_STATE_SERVO_RELEASE_START, now_ms);
      }
      break;

    case APP_STATE_SERVO_RELEASE_START:
      servo_status = Servo_GripperStartRelease();
      if (servo_status == HAL_OK)
      {
        App_SetState(APP_STATE_SERVO_RELEASE_WAIT, now_ms);
      }
      else if (servo_status != HAL_BUSY)
      {
        App_SetState(APP_STATE_ERROR, now_ms);
      }
      break;

    case APP_STATE_SERVO_RELEASE_WAIT:
      if ((Servo_IsBusy() == 0U) &&
          ((uint32_t)(now_ms - app_state_tick) >= APP_SERVO_BOOT_DWELL_MS))
      {
        App_SetState(APP_STATE_BOOT_ZERO_START, now_ms);
      }
      break;

    case APP_STATE_BOOT_ZERO_START:
      /*
       * 上电后先把软件 Z 坐标设为 APP_START_Z_STEPS，再真实移动到 0。
       * 这样 OLED 从 600 归零时，Z 轴电机也会同步走 600 step。
       */
      motion_status = Motion_MoveTo(APP_START_X_STEPS,
                                    APP_START_Y_STEPS,
                                    APP_BOOT_ZERO_Z_STEPS,
                                    APP_BOOT_ZERO_STEP_HZ);
      if (motion_status == MOTION_OK)
      {
        App_SetState(APP_STATE_BOOT_ZERO_WAIT, now_ms);
      }
      else
      {
        App_SetState(APP_STATE_ERROR, now_ms);
      }
      break;

    case APP_STATE_BOOT_ZERO_WAIT:
      if (Motion_IsBusy() != 0U)
      {
        break;
      }
      if (Motion_GetLastStatus() != MOTION_OK)
      {
        App_SetState(APP_STATE_ERROR, now_ms);
        break;
      }
      App_SetState(APP_STATE_MOTION_DEMO_START, now_ms);
      break;

    case APP_STATE_MOTION_DEMO_START:
      if (APP_MOTION_BOOT_DEMO_ENABLED != 0U)
      {
        motion_status = Motion_MoveTo(APP_DEMO_X_STEPS,
                                      APP_DEMO_Y_STEPS,
                                      APP_DEMO_Z_STEPS,
                                      APP_DEMO_STEP_HZ);
        if ((motion_status != MOTION_OK) && (motion_status != MOTION_ERR_BUSY))
        {
          App_SetState(APP_STATE_ERROR, now_ms);
          break;
        }
      }
      if (APP_SORTING_BOOT_ENABLED != 0U)
      {
        app_sorting_enabled = 1U;
        App_SetState(APP_STATE_READY, now_ms);
      }
      else
      {
        app_sorting_enabled = 0U;
        App_SetState(APP_STATE_STOPPED, now_ms);
      }
      break;

    case APP_STATE_STOPPED:
      break;

    case APP_STATE_CONTROL_MOVE_START:
      if (control_move.align_move != 0U)
      {
        /*
         * 视觉对中属于连续的小范围修正。
         * 这里使用更高的对中专用加速度，避免每一段都慢慢加减速造成画面卡顿。
         * 复位、启动、抓取等长距离动作仍使用默认加减速，保护机械结构。
         */
        motion_status = Motion_MoveToEx(control_move.x_steps,
                                        control_move.y_steps,
                                        control_move.z_steps,
                                        control_move.step_hz,
                                        APP_ALIGN_ACCEL_HZ_S);
      }
      else
      {
        motion_status = Motion_MoveTo(control_move.x_steps,
                                      control_move.y_steps,
                                      control_move.z_steps,
                                      control_move.step_hz);
      }
      if (motion_status == MOTION_OK)
      {
        App_SetState(APP_STATE_CONTROL_MOVE_WAIT, now_ms);
      }
      else
      {
        App_FailControl(control_move.message, now_ms);
      }
      break;

    case APP_STATE_CONTROL_MOVE_WAIT:
      if (Motion_IsBusy() != 0U)
      {
        break;
      }
      if (Motion_GetLastStatus() != MOTION_OK)
      {
        App_FailControl(control_move.message, now_ms);
        break;
      }
      if ((Motion_GetXPos() != control_move.x_steps) ||
          (Motion_GetYPos() != control_move.y_steps) ||
          (Motion_GetZPos() != control_move.z_steps))
      {
        App_FailControl("pos", now_ms);
        break;
      }
      LowerProtocol_SendDone(control_move.seq, control_move.message);
      app_sorting_enabled = control_move.sorting_after_done;
      App_SetState(control_move.done_state, now_ms);
      break;

    case APP_STATE_READY:
      if (LowerProtocol_GetPickRequest(&request) != 0U)
      {
        Motion_XYVelocityStop();
        LowerProtocol_ClearAlignRequests();

        if (App_LoadPickJob(&request) != 0U)
        {
          LowerProtocol_SendAck(request.seq, "start");
          App_SetState(APP_STATE_PICK_PREPARE_START, now_ms);
        }
        else
        {
          LowerProtocol_SendNack(request.seq, "range");
        }
      }
      break;

    case APP_STATE_PICK_PREPARE_START:
      if ((Motion_IsBusy() != 0U) || (Servo_IsBusy() != 0U))
      {
        break;
      }

      /*
       * 抓取准备阶段并行执行三件事：
       * 1. 夹爪按当前电池类型开到安全开口；
       * 2. 旋转舵机对准视觉识别出的电池短轴方向；
       * 3. 三轴滑台移动到电池正上方。
       * 这些动作互不阻塞，主循环继续轮询串口、舵机任务和 OLED。
       */
      servo_status = Servo_GripperStartMoveToPulse(pick_job.open_pulse_us);
      if (servo_status != HAL_OK)
      {
        App_FailPick("open", now_ms);
        break;
      }

      if (Servo_RotateStartMoveToPulse(pick_job.rotate_pulse_us) != HAL_OK)
      {
        App_FailPick("yaw", now_ms);
        break;
      }

      motion_status = Motion_MoveTo(pick_job.x_steps,
                                    pick_job.y_steps,
                                    pick_job.lift_z_steps,
                                    APP_PICK_STEP_HZ);
      if (motion_status == MOTION_OK)
      {
        pick_prepare_settling = 0U;
        App_SetState(APP_STATE_PICK_PREPARE_WAIT, now_ms);
      }
      else
      {
        App_FailPick("xy", now_ms);
      }
      break;

    case APP_STATE_PICK_PREPARE_WAIT:
      if (App_IsMotionFinishedOk("xy", now_ms) == 0U)
      {
        break;
      }
      if (Servo_IsBusy() != 0U)
      {
        break;
      }
      if (pick_prepare_settling == 0U)
      {
        pick_prepare_settling = 1U;
        app_state_tick = now_ms;
        break;
      }
      if ((uint32_t)(now_ms - app_state_tick) >= APP_PICK_ROTATE_SETTLE_MS)
      {
        App_SetState(APP_STATE_PICK_DESCEND_START, now_ms);
      }
      break;

    case APP_STATE_PICK_DESCEND_START:
      motion_status = Motion_MoveTo(pick_job.x_steps,
                                    pick_job.y_steps,
                                    pick_job.pick_z_steps,
                                    APP_PICK_STEP_HZ);
      if (motion_status == MOTION_OK)
      {
        App_SetState(APP_STATE_PICK_DESCEND_WAIT, now_ms);
      }
      else
      {
        App_FailPick("z", now_ms);
      }
      break;

    case APP_STATE_PICK_DESCEND_WAIT:
      if (App_IsMotionFinishedOk("z", now_ms) != 0U)
      {
        App_SetState(APP_STATE_PICK_GRIP_START, now_ms);
      }
      break;

    case APP_STATE_PICK_GRIP_START:
      servo_status = Servo_GripperStartGripByPulse(pick_job.grip_pulse_us);
      if (servo_status == HAL_OK)
      {
        App_SetState(APP_STATE_PICK_GRIP_WAIT, now_ms);
      }
      else if (servo_status != HAL_BUSY)
      {
        App_FailPick("grip", now_ms);
      }
      break;

    case APP_STATE_PICK_GRIP_WAIT:
      if (Servo_IsBusy() == 0U)
      {
        App_SetState(APP_STATE_PICK_LIFT_START, now_ms);
      }
      break;

    case APP_STATE_PICK_LIFT_START:
      motion_status = Motion_MoveTo(pick_job.x_steps,
                                    pick_job.y_steps,
                                    pick_job.lift_z_steps,
                                    APP_PICK_STEP_HZ);
      if (motion_status == MOTION_OK)
      {
        App_SetState(APP_STATE_PICK_LIFT_WAIT, now_ms);
      }
      else
      {
        App_FailPick("lift", now_ms);
      }
      break;

    case APP_STATE_PICK_LIFT_WAIT:
      if (App_IsMotionFinishedOk("lift", now_ms) != 0U)
      {
        App_SetState(APP_STATE_PICK_DROP_ROTATE_START, now_ms);
      }
      break;

    case APP_STATE_PICK_DROP_ROTATE_START:
      /*
       * 视觉 yaw 只用于夹取前对准电池。夹紧并抬升后，投放前把旋转舵机
       * 固定到归仓姿态，保证电池进入分类仓时方向一致。这里只写一次 PWM。
       */
      if (Servo_RotateStartMoveToPulse(APP_DROP_ROTATE_US) != HAL_OK)
      {
        App_FailPick("drop_rot", now_ms);
        break;
      }
      App_SetState(APP_STATE_PICK_DROP_ROTATE_WAIT, now_ms);
      break;

    case APP_STATE_PICK_DROP_ROTATE_WAIT:
      if (Servo_IsBusy() != 0U)
      {
        break;
      }
      if ((uint32_t)(now_ms - app_state_tick) >= APP_PICK_ROTATE_SETTLE_MS)
      {
        App_SetState(APP_STATE_PICK_DROP_MOVE_START, now_ms);
      }
      break;

    case APP_STATE_PICK_DROP_MOVE_START:
      motion_status = Motion_MoveTo(pick_job.drop_x_steps,
                                    pick_job.drop_y_steps,
                                    pick_job.drop_z_steps,
                                    APP_PICK_STEP_HZ);
      if (motion_status == MOTION_OK)
      {
        App_SetState(APP_STATE_PICK_DROP_MOVE_WAIT, now_ms);
      }
      else
      {
        App_FailPick("drop", now_ms);
      }
      break;

    case APP_STATE_PICK_DROP_MOVE_WAIT:
      if (App_IsMotionFinishedOk("drop", now_ms) != 0U)
      {
        App_SetState(APP_STATE_PICK_RELEASE_START, now_ms);
      }
      break;

    case APP_STATE_PICK_RELEASE_START:
      servo_status = Servo_GripperStartMoveToPulse(pick_job.open_pulse_us);
      if (servo_status == HAL_OK)
      {
        App_SetState(APP_STATE_PICK_RELEASE_WAIT, now_ms);
      }
      else if (servo_status != HAL_BUSY)
      {
        App_FailPick("release", now_ms);
      }
      break;

    case APP_STATE_PICK_RELEASE_WAIT:
      if (Servo_IsBusy() == 0U)
      {
        App_SetState(APP_STATE_PICK_RETURN_START, now_ms);
      }
      break;

    case APP_STATE_PICK_RETURN_START:
      /*
       * 每次完成投放并张开夹爪后，先回到启动按钮对应的待机位置。
       * 回到 APP_RUN_X/Y/Z 后再发送 done，确保上位机收到完成时机构已经准备好下一次识别。
       */
      motion_status = Motion_MoveTo(APP_RUN_X_STEPS,
                                    APP_RUN_Y_STEPS,
                                    APP_RUN_Z_STEPS,
                                    APP_PICK_STEP_HZ);
      if (motion_status == MOTION_OK)
      {
        App_SetState(APP_STATE_PICK_RETURN_WAIT, now_ms);
      }
      else
      {
        App_FailPick("home", now_ms);
      }
      break;

    case APP_STATE_PICK_RETURN_WAIT:
      if (App_IsMotionFinishedOk("home", now_ms) != 0U)
      {
        App_SetState(APP_STATE_PICK_SERVO_HOME_START, now_ms);
      }
      break;

    case APP_STATE_PICK_SERVO_HOME_START:
      /* 回到启动待机位置后，再复位两个舵机。
       * 旋转舵机只写一次 PWM；夹爪舵机走非阻塞任务，完成并稳定后才发送 DONE。
       */
      if (Servo_RotateStartMoveToPulse(APP_HOME_ROTATE_US) != HAL_OK)
      {
        App_FailPick("rot_home", now_ms);
        break;
      }

      servo_status = Servo_GripperStartMoveToPulse(APP_HOME_GRIPPER_US);
      if (servo_status == HAL_OK)
      {
        App_SetState(APP_STATE_PICK_SERVO_HOME_WAIT, now_ms);
      }
      else if (servo_status != HAL_BUSY)
      {
        App_FailPick("grip_home", now_ms);
      }
      break;

    case APP_STATE_PICK_SERVO_HOME_WAIT:
      if (Servo_IsBusy() != 0U)
      {
        break;
      }
      if ((uint32_t)(now_ms - app_state_tick) < APP_HOME_SERVO_SETTLE_MS)
      {
        break;
      }

      LowerProtocol_SendDone(pick_job.seq, "done");
      pick_job.active = 0U;
      App_SetState(APP_STATE_READY, now_ms);
      break;

    case APP_STATE_CALIB_START_MOVE_START:
      motion_status = Motion_MoveTo(APP_CALIB_X_STEPS,
                                    APP_CALIB_Y_STEPS,
                                    APP_RUN_Z_STEPS,
                                    APP_CALIB_STEP_HZ);
      if (motion_status == MOTION_OK)
      {
        App_SetState(APP_STATE_CALIB_START_MOVE_WAIT, now_ms);
      }
      else
      {
        App_FailCalib("calib_run", now_ms);
      }
      break;

    case APP_STATE_CALIB_START_MOVE_WAIT:
      if (Motion_IsBusy() != 0U)
      {
        break;
      }
      if (Motion_GetLastStatus() != MOTION_OK)
      {
        App_FailCalib("calib_run", now_ms);
        break;
      }
      if ((Motion_GetXPos() != APP_CALIB_X_STEPS) ||
          (Motion_GetYPos() != APP_CALIB_Y_STEPS) ||
          (Motion_GetZPos() != APP_RUN_Z_STEPS))
      {
        App_FailCalib("calib_pos", now_ms);
        break;
      }
      App_SetState(APP_STATE_CALIB_Z_DOWN_START, now_ms);
      break;

    case APP_STATE_CALIB_Z_DOWN_START:
      motion_status = Motion_MoveTo(Motion_GetXPos(),
                                    Motion_GetYPos(),
                                    APP_CALIB_Z_STEPS,
                                    APP_CALIB_STEP_HZ);
      if (motion_status == MOTION_OK)
      {
        App_SetState(APP_STATE_CALIB_Z_DOWN_WAIT, now_ms);
      }
      else
      {
        App_FailCalib("calib_z", now_ms);
      }
      break;

    case APP_STATE_CALIB_Z_DOWN_WAIT:
      if (Motion_IsBusy() != 0U)
      {
        break;
      }
      if (Motion_GetLastStatus() != MOTION_OK)
      {
        App_FailCalib("calib_z", now_ms);
        break;
      }
      if (Motion_GetZPos() != APP_CALIB_Z_STEPS)
      {
        App_FailCalib("calib_zpos", now_ms);
        break;
      }
      LowerProtocol_SendDone(calib_move.seq, "calib_ready");
      App_SetState(APP_STATE_CALIB_READY, now_ms);
      break;

    case APP_STATE_CALIB_READY:
      /*
       * 标定 READY：Z 保持在 APP_CALIB_Z_STEPS，等待上位机方向按钮发送
       * CALIB_MOVE。这里不允许自动分拣，也不接收 PICK_SEQUENCE。
       */
      break;

    case APP_STATE_CALIB_MOVE_START:
      motion_status = Motion_MoveTo(calib_move.x_steps,
                                    calib_move.y_steps,
                                    calib_move.z_steps,
                                    calib_move.step_hz);
      if (motion_status == MOTION_OK)
      {
        App_SetState(APP_STATE_CALIB_MOVE_WAIT, now_ms);
      }
      else
      {
        App_FailCalib("calib_move", now_ms);
      }
      break;

    case APP_STATE_CALIB_MOVE_WAIT:
      if (Motion_IsBusy() != 0U)
      {
        break;
      }
      if (Motion_GetLastStatus() != MOTION_OK)
      {
        App_FailCalib("calib_move", now_ms);
        break;
      }
      if ((Motion_GetXPos() != calib_move.x_steps) ||
          (Motion_GetYPos() != calib_move.y_steps) ||
          (Motion_GetZPos() != calib_move.z_steps))
      {
        App_FailCalib("calib_mpos", now_ms);
        break;
      }
      LowerProtocol_SendDone(calib_move.seq, calib_move.message);
      App_SetState(APP_STATE_CALIB_READY, now_ms);
      break;

    case APP_STATE_ERROR:
    default:
      break;
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM9_Init();
  MX_TIM11_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM8_Init();
  /* USER CODE BEGIN 2 */
  Servo_Init();
  if (Servo_StartAllAtInitial() != HAL_OK)
  {
    Error_Handler();
  }
  HAL_Delay(APP_SERVO_BOOT_SETTLE_MS);
  LowerProtocol_Init(&huart3);
  App_BinFullMonitorInit(HAL_GetTick());

  Motion_Init();
  Motion_SetPosition(APP_START_X_STEPS, APP_START_Y_STEPS, APP_START_Z_STEPS);
  OLED_Init();
  snprintf(oled_buf, sizeof(oled_buf), "X:%-14ld", (long)Motion_GetXPos());
  OLED_ShowString(0, 0, (u8 *)oled_buf);
  snprintf(oled_buf, sizeof(oled_buf), "Y:%-14ld", (long)Motion_GetYPos());
  OLED_ShowString(0, 2, (u8 *)oled_buf);
  snprintf(oled_buf, sizeof(oled_buf), "Z:%-14ld", (long)Motion_GetZPos());
  OLED_ShowString(0, 4, (u8 *)oled_buf);
  OLED_ShowString(0, 6, (u8 *)"STOP            ");
	//motion_status = Motion_MoveTo(0, 0, 32000, 10000U);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now_ms = HAL_GetTick();

    Servo_Task(now_ms);
    LowerProtocol_Task();
    App_BinFullMonitorTask(now_ms);
    App_Task(now_ms);

    if (now_ms - oled_tick >= 100U)
    {
      oled_tick = now_ms;

      snprintf(oled_buf, sizeof(oled_buf), "X:%-14ld", (long)Motion_GetXPos());
      OLED_ShowString(0, 0, (u8 *)oled_buf);

      snprintf(oled_buf, sizeof(oled_buf), "Y:%-14ld", (long)Motion_GetYPos());
      OLED_ShowString(0, 2, (u8 *)oled_buf);

      snprintf(oled_buf, sizeof(oled_buf), "Z:%-14ld", (long)Motion_GetZPos());
      OLED_ShowString(0, 4, (u8 *)oled_buf);

      snprintf(oled_buf,
               sizeof(oled_buf),
               "%-8s %-7s",
               App_StateText(),
               App_MotionStatusText());
      OLED_ShowString(0, 6, (u8 *)oled_buf);
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
