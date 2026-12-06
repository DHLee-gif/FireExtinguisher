/* pump.c: 물 펌프(MOSFET 모듈, PB3) + 수위 센서(XKC-Y26, PC2)
 *
 * 펌프: PB3 → 릴레이 모듈 IN → 릴레이 접점(COM-NO)이 붙으면 5V가 펌프로 흐름
 *       (MOSFET 모듈 IRF520은 3.3V로 반쯤만 열려 펌프가 약하게 돌아서 릴레이로 바꿈)
 * 물 양: 기본은 "남은 분사 시간"으로 셈 (WATER_SENSOR 0)
 *       가득 채우면 WATER_CAPACITY_MS, 뿌린 만큼 빼다가 0이 되면 "EMPTY"
 *       → 실측: 위 표시선까지 채우고 3초 × 6번(18초)부터 공기를 먹어 약해짐 → 여유를 두고 12초
 *       물을 채운 뒤 C 명령(pump_refill)으로 다시 가득 참
 *       (수위 센서 XKC-Y26은 통 벽 너머 물을 감지하면 HIGH, WATER_SENSOR 1로 다시 쓸 수 있음) */
#include <stdio.h>
#include "pump.h"
#include "console.h"
#include "usart.h"

/* ---- 설정 ---- */
#define PUMP_ACTIVE_HIGH     0          	/* 1: IN에 HIGH를 주면 켜지는 릴레이 (High level trigger)
                                              0: IN에 LOW를 주면 켜지는 릴레이 (Low level trigger)
                                                 → 오픈 드레인 출력으로 바꿔서, 끌 때는 선을 놓아 모듈 풀업(5V)으로 확실히 끔 */
#define WATER_SENSOR         0             /* 1: 수위 센서(PC2)로 판단, 0: 남은 분사 시간으로 판단 (센서 없이) */
#define WATER_CAPACITY_MS    12000         /* 가득 채웠을 때 시원하게 쏠 수 있는 총 시간 */
#define PUMP_REQUIRE_WATER   1             /* 1: 물이 없으면 펌프를 켜지 않음 (공회전 방지)
                                              0: 수위 센서 없이 펌프만 시험할 때 */
#define WATER_PRESENT_LEVEL  GPIO_PIN_SET  /* 물이 있을 때 센서 출력 (HIGH) */
#define WATER_DEBOUNCE_MS    100           /* 이 시간 동안 같은 값이어야 바뀐 걸로 인정 (출렁임 무시) */

/* ---- 상태 ---- */
static uint8_t  pumping = 0;
static uint32_t pump_start_tick = 0;
static uint32_t pump_duration_ms = 0;
static uint32_t pump_sum_ms = 0;           /* 지금까지 뿌린 시간 합 */

static uint8_t  water_ok = 0;              /* 디바운스된 수위 상태 */
static uint8_t  water_raw = 0;             /* 마지막으로 읽은 그대로의 값 */
static uint32_t water_raw_tick = 0;        /* water_raw가 마지막으로 바뀐 시각 */
static uint32_t water_left_ms = WATER_CAPACITY_MS;   /* 남은 분사 시간 (켤 때는 가득 찬 것으로 가정) */
static uint32_t left_at_start = 0;         /* 이번 분사를 시작할 때 남아 있던 시간 */

/* 지금 남은 분사 시간 (뿌리는 중이면 실시간으로 줄어듦) */
static uint32_t water_left_now(void)
{
  if (!pumping) return water_left_ms;
  uint32_t ran = HAL_GetTick() - pump_start_tick;
  return (ran < left_at_start) ? left_at_start - ran : 0;
}

static uint8_t has_water(void)
{
#if WATER_SENSOR
  return water_ok;
#else
  return water_left_now() > 0;
#endif
}

static uint8_t read_water(void)
{
  return HAL_GPIO_ReadPin(WATER_GPIO_Port, WATER_Pin) == WATER_PRESENT_LEVEL;
}

static void pump_pin(uint8_t on)
{
#if PUMP_ACTIVE_HIGH
  HAL_GPIO_WritePin(PUMP_GPIO_Port, PUMP_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
  HAL_GPIO_WritePin(PUMP_GPIO_Port, PUMP_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);   /* 오픈 드레인: SET = 선을 놓음 */
#endif
}

/* 펌프를 끄고 결과를 명령이 들어온 통로로 알림 */
static void pump_finish(const char *result)
{
  uint32_t ran = HAL_GetTick() - pump_start_tick;
  water_left_ms = water_left_now();         /* pumping이 1일 때 계산해야 하므로 끄기 전에 */
  pump_pin(0);
  pumping = 0;
  pump_sum_ms += ran;

  UART_HandleTypeDef *prev_out = console_get();
  console_set(console_reply_uart());
  printf("%s W ran=%lums total=%lums water=%s (%lums left)\r\n", result, (unsigned long)ran,
         (unsigned long)pump_sum_ms, has_water() ? "OK" : "EMPTY", (unsigned long)water_left_ms);
  console_set(prev_out);
}

void pump_init(void)
{
#if !PUMP_ACTIVE_HIGH
  /* LOW에서 켜지는 릴레이: 3.3V HIGH로는 덜 꺼질 수 있어(모듈 안 LED에 전류가 조금 흐름) 오픈 드레인으로
   * → LOW = GND로 당김(켜짐), HIGH = 선을 놓음 → 모듈 풀업이 5V로 올려 확실히 꺼짐 (PB3는 5V 견딤 핀) */
  HAL_GPIO_WritePin(PUMP_GPIO_Port, PUMP_Pin, GPIO_PIN_SET);
  GPIO_InitTypeDef g = {0};
  g.Pin = PUMP_Pin;
  g.Mode = GPIO_MODE_OUTPUT_OD;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(PUMP_GPIO_Port, &g);
#endif
  pump_pin(0);
  pumping = 0;
  water_raw = read_water();
  water_ok = water_raw;
  water_raw_tick = HAL_GetTick();
}

void pump_update(void)
{
  uint32_t now = HAL_GetTick();

  /* 수위 디바운스: 값이 바뀌고 100ms 동안 그대로여야 인정 */
  uint8_t raw = read_water();
  if (raw != water_raw) {
    water_raw = raw;
    water_raw_tick = now;
  }
  if (water_ok != water_raw && (now - water_raw_tick) >= WATER_DEBOUNCE_MS) {
    water_ok = water_raw;
  }

  if (!pumping) return;

#if PUMP_REQUIRE_WATER
  if (!has_water()) { pump_finish("EMPTY"); return; }   /* 뿌리는 중에 물이 떨어짐 → 공회전 방지 */
#endif
  if (now - pump_start_tick >= pump_duration_ms) pump_finish("DONE");
}

int pump_spray(uint32_t ms)
{
#if PUMP_REQUIRE_WATER
  if (!has_water()) return -1;
#endif
  if (ms > PUMP_MAX_MS) ms = PUMP_MAX_MS;
  if (pumping) {                            /* 뿌리는 중에 다시 오면 지금까지 쓴 만큼 정리하고 시간만 새로 */
    water_left_ms = water_left_now();
    pump_sum_ms += HAL_GetTick() - pump_start_tick;
  }
  left_at_start = water_left_ms;
  pump_start_tick = HAL_GetTick();
  pump_duration_ms = ms;
  pumping = 1;
  pump_pin(1);
  return 0;
}

void pump_stop(void)
{
  if (pumping) pump_finish("STOP");
}

uint8_t  pump_is_on(void)     { return pumping; }
uint8_t  pump_has_water(void) { return has_water(); }

/* C 명령: 물을 가득 채웠음 → 남은 분사 시간을 다시 가득 */
void pump_refill(void)
{
  if (pumping) { water_left_ms = water_left_now(); pump_sum_ms += HAL_GetTick() - pump_start_tick; }
  water_left_ms = WATER_CAPACITY_MS;
  left_at_start = water_left_ms;
  if (pumping) pump_start_tick = HAL_GetTick();
}
uint32_t pump_total_ms(void)  { return pump_sum_ms; }
uint32_t pump_water_left_ms(void)     { return water_left_now(); }   /* LCD용: 남은 분사 시간 */
uint32_t pump_water_capacity_ms(void) { return WATER_CAPACITY_MS; }  /* LCD용: 가득 찼을 때 분사 시간 */

void pump_print_status(void)
{
#if WATER_SENSOR
  printf("water %s (sensor)", water_ok ? "OK" : "EMPTY");
#else
  printf("water %s (%lums left / %lums, C = refilled)", has_water() ? "OK" : "EMPTY",
         (unsigned long)water_left_now(), (unsigned long)WATER_CAPACITY_MS);
#endif
  if (pumping) {
    uint32_t ran = HAL_GetTick() - pump_start_tick;
    uint32_t left = (ran < pump_duration_ms) ? pump_duration_ms - ran : 0;
    printf(" | pump ON (%lums left)", (unsigned long)left);
  } else {
    printf(" | pump OFF");
  }
  printf(" | sprayed total %lums\r\n", (unsigned long)pump_sum_ms);
}
