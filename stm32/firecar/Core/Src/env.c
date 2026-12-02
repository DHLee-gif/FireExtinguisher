/* env.c: 화재 확인용 환경 센서 — 온습도 DHT11(A5 = PC0) + 일산화탄소 MQ-7(A4 = PC1, ADC1_IN11)
 *
 * DHT11: 선 하나로 마이크로초 단위 타이밍을 맞춰 40비트(습도·온도·체크섬)를 받음
 *        → TIM7을 1us 시계로 써서 HIGH가 얼마나 긴지 잼 (짧으면 0, 길면 1)
 *        → 한 번 읽는 데 약 23ms 동안 다른 일을 못 하므로, 자이로가 중요한 "움직이는 중"에는 읽지 않음
 * MQ-7 : 아날로그 전압 → ADC 0~4095. CO가 많을수록 값이 커짐 (켜고 몇 분 예열해야 안정)
 * 센서 팀원 코드(stm32/sensor)의 읽기 순서를 그대로 따름 */
#include <stdio.h>
#include "env.h"
#include "adc.h"
#include "tim.h"

#define ENV_USE_DHT11      0             /* 1: 온습도(DHT11)도 읽기, 0: 끄고 CO만 (배선 뺀 상태) */
#define ENV_PERIOD_MS      2000          /* DHT11은 1초에 한 번 넘게 읽으면 안 됨 → 2초마다 */
#define ADC_MAX            4095U
#define VREF_MV            3300U

/* ---- 상태 ---- */
static uint8_t  has_temp = 0;
static int      temp_c = 0, humidity = 0;
static uint32_t temp_tick = 0;
#if ENV_USE_DHT11
static uint32_t dht_err = 0;             /* 읽기 실패 횟수 (배선·잡음 확인용) */
#endif
static uint32_t dht_next = 0;

static uint8_t  has_co = 0;
static uint16_t co_raw = 0;
static uint32_t co_next = 0;

/* ---------------- DHT11 ---------------- */
#if ENV_USE_DHT11

/* TIM7 카운터 = 1us마다 1씩 증가 (16MHz ÷ (15+1)). 16비트라 65ms 안의 시간만 재면 됨 */
static uint16_t us_now(void) { return (uint16_t)__HAL_TIM_GET_COUNTER(&htim7); }

static void delay_us(uint16_t us)
{
  uint16_t t0 = us_now();
  while ((uint16_t)(us_now() - t0) < us) { }
}

static void dht_pin_output(void)
{
  GPIO_InitTypeDef g = {0};
  g.Pin = DHT11_Pin;
  g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(DHT11_GPIO_Port, &g);
}

static void dht_pin_input(void)
{
  GPIO_InitTypeDef g = {0};
  g.Pin = DHT11_Pin;
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(DHT11_GPIO_Port, &g);
}

/* 핀이 state가 될 때까지 기다림. timeout_us 안에 되면 1 */
static uint8_t dht_wait(GPIO_PinState state, uint16_t timeout_us)
{
  uint16_t t0 = us_now();
  while (HAL_GPIO_ReadPin(DHT11_GPIO_Port, DHT11_Pin) != state) {
    if ((uint16_t)(us_now() - t0) >= timeout_us) return 0;
  }
  return 1;
}

/* 한 번 읽기 (약 23ms). 성공하면 1 */
static uint8_t dht_read(int *t, int *h)
{
  uint8_t raw[5] = {0};

  /* 1) 시작 신호: 18ms LOW → 30us HIGH */
  dht_pin_output();
  HAL_GPIO_WritePin(DHT11_GPIO_Port, DHT11_Pin, GPIO_PIN_RESET);
  HAL_Delay(18);
  HAL_GPIO_WritePin(DHT11_GPIO_Port, DHT11_Pin, GPIO_PIN_SET);
  delay_us(30);

  /* 2) 센서 응답: 약 80us LOW → 약 80us HIGH → 첫 비트 시작 LOW */
  dht_pin_input();
  if (!dht_wait(GPIO_PIN_RESET, 100)) return 0;
  if (!dht_wait(GPIO_PIN_SET, 100))   return 0;
  if (!dht_wait(GPIO_PIN_RESET, 100)) return 0;

  /* 3) 40비트: 50us LOW 뒤 HIGH가 약 27us면 0, 약 70us면 1 → HIGH 시작 40us 뒤에도 HIGH면 1 */
  for (int i = 0; i < 40; i++) {
    if (!dht_wait(GPIO_PIN_SET, 100)) return 0;
    delay_us(40);
    if (HAL_GPIO_ReadPin(DHT11_GPIO_Port, DHT11_Pin) == GPIO_PIN_SET) {
      raw[i / 8] |= (uint8_t)(1U << (7 - (i % 8)));
      if (!dht_wait(GPIO_PIN_RESET, 100)) return 0;
    }
  }

  /* 4) 체크섬: 앞 4바이트의 합 = 5번째 바이트 (인터럽트 때문에 시간이 밀려 틀리면 다음에 다시) */
  if ((uint8_t)(raw[0] + raw[1] + raw[2] + raw[3]) != raw[4]) return 0;
  *h = raw[0];
  *t = raw[2];
  return 1;
}
#endif /* ENV_USE_DHT11 */

/* ---------------- MQ-7 (ADC) ---------------- */

static uint8_t co_read(uint16_t *out)
{
  if (HAL_ADC_Start(&hadc1) != HAL_OK) return 0;
  if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK) { HAL_ADC_Stop(&hadc1); return 0; }
  *out = (uint16_t)HAL_ADC_GetValue(&hadc1);
  HAL_ADC_Stop(&hadc1);
  return 1;
}

/* ---------------- 다른 파일에서 부르는 함수 ---------------- */

void env_init(void)
{
#if ENV_USE_DHT11
  HAL_TIM_Base_Start(&htim7);              /* 1us 시계 시작 (인터럽트 없이 카운터만 씀) */
#endif

  /* 샘플링 시간을 84클럭으로: 센서 출력 저항이 커도 값이 정확하게 (CubeMX는 3클럭으로 저장돼 있음) */
  ADC_ChannelConfTypeDef c = {0};
  c.Channel = ADC_CHANNEL_11;
  c.Rank = 1;
  c.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  HAL_ADC_ConfigChannel(&hadc1, &c);

#if ENV_USE_DHT11
  dht_pin_input();                          /* 평소에는 입력(풀업)으로 두어 선을 HIGH로 유지 */
#endif
  dht_next = co_next = HAL_GetTick() + 1000; /* DHT11은 전원 켜고 1초 뒤부터 읽을 수 있음 */
}

void env_update(uint8_t still)
{
  uint32_t now = HAL_GetTick();

  if ((int32_t)(now - co_next) >= 0) {      /* CO: ADC는 수 us면 끝나서 언제든 읽어도 됨 */
    co_next = now + ENV_PERIOD_MS;
    uint16_t v;
    if (co_read(&v)) { co_raw = v; has_co = 1; }
  }

#if ENV_USE_DHT11
  if (still && (int32_t)(now - dht_next) >= 0) {   /* DHT11: 멈춰 있을 때만 (약 23ms 걸림) */
    dht_next = now + ENV_PERIOD_MS;
    int t, h;
    if (dht_read(&t, &h)) { temp_c = t; humidity = h; temp_tick = HAL_GetTick(); has_temp = 1; }
    else dht_err++;
    dht_pin_input();
  }
#else
  (void)still;                              /* DHT11을 안 쓰면 멈춤 여부는 필요 없음 */
#endif
}

uint8_t  env_has_temp(void)    { return has_temp; }
int      env_temp_c(void)      { return temp_c; }
int      env_humidity(void)    { return humidity; }
uint32_t env_temp_age_ms(void) { return HAL_GetTick() - temp_tick; }
uint8_t  env_has_co(void)      { return has_co; }
uint16_t env_co_raw(void)      { return co_raw; }

void env_print_status(void)
{
#if ENV_USE_DHT11
  if (has_temp) printf("env temp=%dC hum=%d%% (%lus ago)", temp_c, humidity,
                       (unsigned long)(env_temp_age_ms() / 1000));
  else          printf("env temp=-- (DHT11 reads only while stopped)");
#else
  printf("env temp=off");
#endif
  if (has_co)   printf(" | co raw=%u (%lumV)", co_raw, (unsigned long)co_raw * VREF_MV / ADC_MAX);
  else          printf(" | co=--");
#if ENV_USE_DHT11
  printf(" | dht err=%lu", (unsigned long)dht_err);
#endif
  printf("\r\n");
}
