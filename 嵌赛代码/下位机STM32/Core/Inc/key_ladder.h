#ifndef __KEY_LADDER_H__
#define __KEY_LADDER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/**
  * @brief 梯形按键识别结果。
  */
typedef enum
{
  KEY_LADDER_NONE = 0,
  KEY_LADDER_1,
  KEY_LADDER_2,
  KEY_LADDER_3,
  KEY_LADDER_4
} KeyLadder_Key_t;

/**
  * @brief ADC 读取无效时返回的占位值。
  */
#define KEY_LADDER_ADC_INVALID_VALUE    0xFFFFU

/**
  * @brief  初始化梯形按键模块。
  * @param  hadc 按键使用的 ADC 句柄。
  */
void KeyLadder_Init(ADC_HandleTypeDef *hadc);

/**
  * @brief  周期任务，建议在主循环中持续调用。
  * @param  now_ms 当前 HAL_GetTick() 毫秒计数。
  */
void KeyLadder_Task(uint32_t now_ms);

/**
  * @brief  获取一次按下事件，读取后事件会自动清除。
  * @retval KEY_LADDER_NONE 表示当前没有新的按下事件。
  */
KeyLadder_Key_t KeyLadder_GetPressedEvent(void);

/**
  * @brief  获取消抖后的稳定按键状态。
  */
KeyLadder_Key_t KeyLadder_GetStableKey(void);

/**
  * @brief  获取未消抖的瞬时按键识别结果。
  */
KeyLadder_Key_t KeyLadder_GetRawKey(void);

/**
  * @brief  获取最近一次滤波后的 ADC 原始值。
  * @retval KEY_LADDER_ADC_INVALID_VALUE 表示最近一次 ADC 读取失败。
  */
uint16_t KeyLadder_GetAdcValue(void);

#ifdef __cplusplus
}
#endif

#endif /* __KEY_LADDER_H__ */
