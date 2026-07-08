#ifndef __STEPPER_H__
#define __STEPPER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ZDT_X42S En 参数设为 L 时：低电平使能，高电平失能。 */
#define STEPPER_X_EN_ACTIVE_STATE      GPIO_PIN_RESET
#define STEPPER_X_EN_INACTIVE_STATE    GPIO_PIN_SET

#define STEPPER_X_Freq_HZ         6000U  // STEP 脉冲频率
#define STEPPER_X_Pulse_Count     3200U  //本次运动输出多少个 STEP 脉冲
//频率限幅1-20000hz
#define STEPPER_X_MIN_Freq_HZ          1U
#define STEPPER_X_MAX_Freq_HZ          20000U

void Stepper_X_Init(void);
void Stepper_X_PWM_Set(uint32_t freq_hz);
HAL_StatusTypeDef Stepper_X_PWM_Start(void);
void Stepper_X_PWM_Stop(void);
HAL_StatusTypeDef Stepper_X_MovePulse_DMA(uint32_t pulse_count, uint32_t freq_hz, uint8_t course_mod);
void Stepper_X_Enable(void);
void Stepper_X_Disable(void);
void Stepper_X_Course(uint8_t course_mod);
void Stepper_X_PollLimit(void);
uint32_t Stepper_X_GetCurrentPulse(void);

#ifdef __cplusplus
}
#endif

#endif /* __STEPPER_H__ */
