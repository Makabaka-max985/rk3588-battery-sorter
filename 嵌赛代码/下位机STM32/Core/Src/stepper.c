#include "stepper.h"
#include "tim.h"

#define STEPPER_X_TIM                  htim8
#define STEPPER_X_TIM_CHANNEL          TIM_CHANNEL_1
#define STEPPER_X_TIMER_CLK_HZ         1000000U
#define STEPPER_X_DMA_BUF_LEN          3200U

DMA_HandleTypeDef hdma_tim8_ch1;

static uint32_t stepper_x_dma_buf[STEPPER_X_DMA_BUF_LEN];
static volatile uint32_t stepper_x_dma_remain = 0U;
static volatile uint32_t stepper_x_dma_total = 0U;
static volatile uint8_t stepper_x_dma_busy = 0U;
static uint8_t stepper_x_dma_inited = 0U;
static uint32_t stepper_x_pwm_pulse = 500U;
static uint8_t stepper_x_running = 0U;

static uint8_t Stepper_X_IsLimitActive(void)
{
  GPIO_PinState min_state = HAL_GPIO_ReadPin(LIM_X_MIN_GPIO_Port, LIM_X_MIN_Pin);
  GPIO_PinState max_state = HAL_GPIO_ReadPin(LIM_X_MAX_GPIO_Port, LIM_X_MAX_Pin);

  return (min_state == GPIO_PIN_RESET) || (max_state == GPIO_PIN_RESET);
}

static void Stepper_X_DMA_Init(void)
{
  if (stepper_x_dma_inited != 0U)
  {
    return;
  }

  __HAL_RCC_DMA2_CLK_ENABLE();

  hdma_tim8_ch1.Instance = DMA2_Stream2;
  hdma_tim8_ch1.Init.Channel = DMA_CHANNEL_0;
  hdma_tim8_ch1.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_tim8_ch1.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_tim8_ch1.Init.MemInc = DMA_MINC_ENABLE;
  hdma_tim8_ch1.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
  hdma_tim8_ch1.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
  hdma_tim8_ch1.Init.Mode = DMA_NORMAL;
  hdma_tim8_ch1.Init.Priority = DMA_PRIORITY_HIGH;
  hdma_tim8_ch1.Init.FIFOMode = DMA_FIFOMODE_DISABLE;

  if (HAL_DMA_Init(&hdma_tim8_ch1) != HAL_OK)
  {
    Error_Handler();
  }

  __HAL_LINKDMA(&STEPPER_X_TIM, hdma[TIM_DMA_ID_CC1], hdma_tim8_ch1);

  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);

  stepper_x_dma_inited = 1U;
}

static uint16_t Stepper_X_DMA_LoadPulseBuf(void)
{
  uint16_t len;
  uint16_t i;

  if (stepper_x_dma_remain > STEPPER_X_DMA_BUF_LEN)
  {
    len = STEPPER_X_DMA_BUF_LEN;
  }
  else
  {
    len = (uint16_t)stepper_x_dma_remain;
  }

  for (i = 0U; i < len; i++)
  {
    stepper_x_dma_buf[i] = stepper_x_pwm_pulse;
  }

  stepper_x_dma_remain -= len;
  return len;
}

void Stepper_X_Init(void)
{
  Stepper_X_DMA_Init();
  Stepper_X_PWM_Stop();
  Stepper_X_Disable();
  Stepper_X_Course(1U);
  Stepper_X_PWM_Set(STEPPER_X_Freq_HZ);
}

void Stepper_X_PWM_Set(uint32_t freq_hz)
{
  uint32_t period;

  if (freq_hz < STEPPER_X_MIN_Freq_HZ)
  {
    freq_hz = STEPPER_X_MIN_Freq_HZ;
  }
  else if (freq_hz > STEPPER_X_MAX_Freq_HZ)
  {
    freq_hz = STEPPER_X_MAX_Freq_HZ;
  }

  period = (STEPPER_X_TIMER_CLK_HZ / freq_hz) - 1U;
  stepper_x_pwm_pulse = (period + 1U) / 2U;

  HAL_TIM_PWM_Stop(&STEPPER_X_TIM, STEPPER_X_TIM_CHANNEL);
  __HAL_TIM_SET_AUTORELOAD(&STEPPER_X_TIM, period);
  __HAL_TIM_SET_COMPARE(&STEPPER_X_TIM, STEPPER_X_TIM_CHANNEL, stepper_x_pwm_pulse);
  __HAL_TIM_SET_COUNTER(&STEPPER_X_TIM, 0U);

  if (stepper_x_running != 0U)
  {
    if (HAL_TIM_PWM_Start(&STEPPER_X_TIM, STEPPER_X_TIM_CHANNEL) != HAL_OK)
    {
      stepper_x_running = 0U;
    }
  }
}

HAL_StatusTypeDef Stepper_X_PWM_Start(void)
{
  if (Stepper_X_IsLimitActive() != 0U)
  {
    Stepper_X_PWM_Stop();
    Stepper_X_Disable();
    return HAL_ERROR;
  }

  if (HAL_TIM_PWM_Start(&STEPPER_X_TIM, STEPPER_X_TIM_CHANNEL) == HAL_OK)
  {
    stepper_x_running = 1U;
    return HAL_OK;
  }

  stepper_x_running = 0U;
  Stepper_X_Disable();
  return HAL_ERROR;
}

void Stepper_X_PWM_Stop(void)
{
  if (stepper_x_dma_busy != 0U)
  {
    HAL_TIM_PWM_Stop_DMA(&STEPPER_X_TIM, STEPPER_X_TIM_CHANNEL);
  }
  else
  {
    HAL_TIM_PWM_Stop(&STEPPER_X_TIM, STEPPER_X_TIM_CHANNEL);
  }

  __HAL_TIM_SET_COMPARE(&STEPPER_X_TIM, STEPPER_X_TIM_CHANNEL, 0U);
  stepper_x_dma_remain = 0U;
  stepper_x_dma_busy = 0U;
  stepper_x_running = 0U;
}

HAL_StatusTypeDef Stepper_X_MovePulse_DMA(uint32_t pulse_count, uint32_t freq_hz, uint8_t course_mod)
{
  uint16_t dma_len;

  if (pulse_count == 0U)
  {
    return HAL_OK;
  }

  if (Stepper_X_IsLimitActive() != 0U)
  {
    Stepper_X_PWM_Stop();
    Stepper_X_Disable();
    return HAL_ERROR;
  }

  Stepper_X_PWM_Stop();
  Stepper_X_PWM_Set(freq_hz);
  Stepper_X_Course(course_mod);
  Stepper_X_Enable();

  stepper_x_dma_remain = pulse_count;
  stepper_x_dma_busy = 1U;
  stepper_x_dma_total = pulse_count;
  dma_len = Stepper_X_DMA_LoadPulseBuf();

  if (HAL_TIM_PWM_Start_DMA(&STEPPER_X_TIM, STEPPER_X_TIM_CHANNEL, stepper_x_dma_buf, dma_len) == HAL_OK)
  {
    stepper_x_running = 1U;
    return HAL_OK;
  }

  Stepper_X_PWM_Stop();
  Stepper_X_Disable();
  return HAL_ERROR;
}

void Stepper_X_Enable(void)
{
  HAL_GPIO_WritePin(X_EN_GPIO_Port, X_EN_Pin, STEPPER_X_EN_ACTIVE_STATE);
}

void Stepper_X_Disable(void)
{
  HAL_GPIO_WritePin(X_EN_GPIO_Port, X_EN_Pin, STEPPER_X_EN_INACTIVE_STATE);
}

void Stepper_X_Course(uint8_t course_mod)
{
  if (course_mod == 1U)
  {
    HAL_GPIO_WritePin(X_DIR_GPIO_Port, X_DIR_Pin, GPIO_PIN_SET);
  }
  else
  {
    HAL_GPIO_WritePin(X_DIR_GPIO_Port, X_DIR_Pin, GPIO_PIN_RESET);
  }
}

void Stepper_X_PollLimit(void)
{
  if ((stepper_x_running != 0U) && (Stepper_X_IsLimitActive() != 0U))
  {
    Stepper_X_PWM_Stop();
    Stepper_X_Disable();
  }
}

void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
  uint16_t dma_len;

  if ((htim->Instance != TIM8) || (stepper_x_dma_busy == 0U))
  {
    return;
  }

  HAL_TIM_PWM_Stop_DMA(&STEPPER_X_TIM, STEPPER_X_TIM_CHANNEL);

  if (stepper_x_dma_remain == 0U)
  {
    __HAL_TIM_SET_COMPARE(&STEPPER_X_TIM, STEPPER_X_TIM_CHANNEL, 0U);
    stepper_x_dma_busy = 0U;
    stepper_x_running = 0U;
    return;
  }

  if (Stepper_X_IsLimitActive() != 0U)
  {
    __HAL_TIM_SET_COMPARE(&STEPPER_X_TIM, STEPPER_X_TIM_CHANNEL, 0U);
    stepper_x_dma_remain = 0U;
    stepper_x_dma_busy = 0U;
    stepper_x_running = 0U;
    Stepper_X_Disable();
    return;
  }

  dma_len = Stepper_X_DMA_LoadPulseBuf();
  __HAL_TIM_SET_COUNTER(&STEPPER_X_TIM, 0U);

  if (HAL_TIM_PWM_Start_DMA(&STEPPER_X_TIM, STEPPER_X_TIM_CHANNEL, stepper_x_dma_buf, dma_len) != HAL_OK)
  {
    Stepper_X_PWM_Stop();
    Stepper_X_Disable();
  }
}

uint32_t Stepper_X_GetCurrentPulse(void)
{
  uint32_t dma_remain = 0U;
  uint32_t done;

  if (stepper_x_dma_busy != 0U)
  {
    dma_remain = __HAL_DMA_GET_COUNTER(&hdma_tim8_ch1);
  }

  done = stepper_x_dma_total - stepper_x_dma_remain - dma_remain;

  if (done > stepper_x_dma_total)
  {
    done = stepper_x_dma_total;
  }

  return done;
}
