#include "key_ladder.h"

#define KEY_LADDER_SCAN_PERIOD_MS       10U
#define KEY_LADDER_DEBOUNCE_MS          30U
#define KEY_LADDER_ADC_TIMEOUT_MS       10U
#define KEY_LADDER_FILTER_SAMPLES       5U
#define KEY_LADDER_WARMUP_SAMPLES       3U
#define KEY_LADDER_ADC_CHANNEL          ADC_CHANNEL_5
#define KEY_LADDER_ADC_RANK             1U

/*
 * 硬件电阻梯形：
 * SW1 = 33k  -> K1，ADC 理论值约 3140
 * SW2 = 10k  -> K2，ADC 理论值约 2048
 * SW3 = 3.3k -> K3，ADC 理论值约 1024
 * SW4 = 0R   -> K4，ADC 理论值约 0
 * 松开        -> ADC 理论值约 4095
 *
 * 阈值取相邻档位理论值的中点附近，并保留足够噪声余量。
 */
#define KEY_LADDER_K4_MAX_ADC           500U
#define KEY_LADDER_K3_K2_MID_ADC        1530U
#define KEY_LADDER_K2_K1_MID_ADC        2600U
#define KEY_LADDER_RELEASE_MIN_ADC      3600U

#if ((KEY_LADDER_FILTER_SAMPLES % 2U) == 0U)
#error "KEY_LADDER_FILTER_SAMPLES must be an odd number."
#endif

static ADC_HandleTypeDef *key_adc = NULL;
static uint32_t last_scan_ms = 0U;
static uint32_t candidate_tick_ms = 0U;
static uint16_t last_adc_value = KEY_LADDER_ADC_INVALID_VALUE;
static KeyLadder_Key_t raw_candidate = KEY_LADDER_NONE;
static KeyLadder_Key_t raw_key_now = KEY_LADDER_NONE;
static KeyLadder_Key_t stable_key = KEY_LADDER_NONE;
static KeyLadder_Key_t press_event = KEY_LADDER_NONE;
static uint8_t adc_ready = 0U;

static uint8_t KeyLadder_TimeReached(uint32_t now_ms, uint32_t target_ms)
{
  return ((int32_t)(now_ms - target_ms) >= 0) ? 1U : 0U;
}

/**
  * @brief  配置 PA5 对应的 ADC1 通道 5。
  * @retval 1 配置成功；0 配置失败。
  */
static uint8_t KeyLadder_ConfigAdcChannel(void)
{
  ADC_ChannelConfTypeDef config = {0};

  if (key_adc == NULL)
  {
    return 0U;
  }

  /* 确保 ADC 处于停止状态后再配置规则通道。 */
  (void)HAL_ADC_Stop(key_adc);

  config.Channel = KEY_LADDER_ADC_CHANNEL;
  config.Rank = KEY_LADDER_ADC_RANK;
  config.SamplingTime = ADC_SAMPLETIME_480CYCLES;

  return (HAL_ADC_ConfigChannel(key_adc, &config) == HAL_OK) ? 1U : 0U;
}

/**
  * @brief  启动一次软件触发转换并读取一个全新的 ADC 结果。
  * @param  value 用于保存 12 位 ADC 结果。
  * @retval 1 读取成功；0 读取失败。
  */
static uint8_t KeyLadder_ReadAdcOnce(uint16_t *value)
{
  HAL_StatusTypeDef status;

  if ((adc_ready == 0U) || (key_adc == NULL) || (value == NULL))
  {
    return 0U;
  }

  status = HAL_ADC_Start(key_adc);
  if (status != HAL_OK)
  {
    (void)HAL_ADC_Stop(key_adc);
    return 0U;
  }

  status = HAL_ADC_PollForConversion(key_adc, KEY_LADDER_ADC_TIMEOUT_MS);
  if (status != HAL_OK)
  {
    (void)HAL_ADC_Stop(key_adc);
    return 0U;
  }

  *value = (uint16_t)HAL_ADC_GetValue(key_adc);
  (void)HAL_ADC_Stop(key_adc);

  return 1U;
}

/**
  * @brief  对 ADC 进行中值滤波。
  * @note   每轮先丢弃第一次转换，避免通道切换或采样保持电容残留影响；
  *         随后读取 5 次并取中值，不再把旧值和新值直接做平均。
  * @param  value 用于保存滤波后的 ADC 结果。
  * @retval 1 读取成功；0 读取失败。
  */
static uint8_t KeyLadder_ReadAdcFiltered(uint16_t *value)
{
  uint16_t samples[KEY_LADDER_FILTER_SAMPLES];
  uint16_t discard_value;
  uint16_t temp;
  uint8_t i;
  uint8_t j;

  if (value == NULL)
  {
    return 0U;
  }

  /* 丢弃本轮第一次转换，保证后续结果来自当前 PA5 电压。 */
  if (KeyLadder_ReadAdcOnce(&discard_value) == 0U)
  {
    return 0U;
  }

  for (i = 0U; i < KEY_LADDER_FILTER_SAMPLES; ++i)
  {
    if (KeyLadder_ReadAdcOnce(&samples[i]) == 0U)
    {
      return 0U;
    }
  }

  /* 样本数量很少，使用简单插入排序后取中间值。 */
  for (i = 1U; i < KEY_LADDER_FILTER_SAMPLES; ++i)
  {
    temp = samples[i];
    j = i;

    while ((j > 0U) && (samples[j - 1U] > temp))
    {
      samples[j] = samples[j - 1U];
      --j;
    }

    samples[j] = temp;
  }

  *value = samples[KEY_LADDER_FILTER_SAMPLES / 2U];
  return 1U;
}

static KeyLadder_Key_t KeyLadder_Decode(uint16_t adc_value)
{
  if (adc_value >= KEY_LADDER_RELEASE_MIN_ADC)
  {
    return KEY_LADDER_NONE;
  }

  if (adc_value <= KEY_LADDER_K4_MAX_ADC)
  {
    return KEY_LADDER_4;
  }

  if (adc_value < KEY_LADDER_K3_K2_MID_ADC)
  {
    return KEY_LADDER_3;
  }

  if (adc_value < KEY_LADDER_K2_K1_MID_ADC)
  {
    return KEY_LADDER_2;
  }

  return KEY_LADDER_1;
}

void KeyLadder_Init(ADC_HandleTypeDef *hadc)
{
  GPIO_InitTypeDef gpio = {0};
  uint16_t discard_value;
  uint8_t i;

  key_adc = hadc;

  /* PA5 必须保持模拟输入、无上下拉。 */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  gpio.Pin = ADC_5V_Pin;
  gpio.Mode = GPIO_MODE_ANALOG;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ADC_5V_GPIO_Port, &gpio);

  last_scan_ms = 0U;
  candidate_tick_ms = 0U;
  last_adc_value = KEY_LADDER_ADC_INVALID_VALUE;
  raw_candidate = KEY_LADDER_NONE;
  raw_key_now = KEY_LADDER_NONE;
  stable_key = KEY_LADDER_NONE;
  press_event = KEY_LADDER_NONE;
  adc_ready = KeyLadder_ConfigAdcChannel();

  /* 上电后进行几次预转换，清除首次采样可能出现的残留值。 */
  if (adc_ready != 0U)
  {
    for (i = 0U; i < KEY_LADDER_WARMUP_SAMPLES; ++i)
    {
      if (KeyLadder_ReadAdcOnce(&discard_value) == 0U)
      {
        adc_ready = 0U;
        break;
      }
    }
  }
}

void KeyLadder_Task(uint32_t now_ms)
{
  uint16_t adc_value;
  KeyLadder_Key_t raw_key;
  KeyLadder_Key_t old_stable_key;

  if (KeyLadder_TimeReached(now_ms,
                            last_scan_ms + KEY_LADDER_SCAN_PERIOD_MS) == 0U)
  {
    return;
  }
  last_scan_ms = now_ms;

  if (KeyLadder_ReadAdcFiltered(&adc_value) == 0U)
  {
    /* 读取失败时显示 0xFFFF，并且绝不生成虚假按键事件。 */
    last_adc_value = KEY_LADDER_ADC_INVALID_VALUE;
    raw_key_now = KEY_LADDER_NONE;
    return;
  }

  last_adc_value = adc_value;
  raw_key = KeyLadder_Decode(adc_value);
  raw_key_now = raw_key;

  if (raw_key != raw_candidate)
  {
    raw_candidate = raw_key;
    candidate_tick_ms = now_ms;
    return;
  }

  if (KeyLadder_TimeReached(now_ms,
                            candidate_tick_ms + KEY_LADDER_DEBOUNCE_MS) == 0U)
  {
    return;
  }

  if (stable_key != raw_candidate)
  {
    old_stable_key = stable_key;
    stable_key = raw_candidate;

    /* 每次从“松开”进入“按下”状态时只产生一个事件。 */
    if ((old_stable_key == KEY_LADDER_NONE) &&
        (stable_key != KEY_LADDER_NONE))
    {
      press_event = stable_key;
    }
  }
}

KeyLadder_Key_t KeyLadder_GetPressedEvent(void)
{
  KeyLadder_Key_t event = press_event;

  press_event = KEY_LADDER_NONE;
  return event;
}

KeyLadder_Key_t KeyLadder_GetStableKey(void)
{
  return stable_key;
}

KeyLadder_Key_t KeyLadder_GetRawKey(void)
{
  return raw_key_now;
}

uint16_t KeyLadder_GetAdcValue(void)
{
  return last_adc_value;
}
