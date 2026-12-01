/* pump.c: 물 펌프(MOSFET 모듈, PB3) + 수위 센서(XKC-Y26, PC2)
 *
 * 펌프: PB3 HIGH → MOSFET 열림 → 5V가 펌프로 흐름. LOW → 멈춤
 * 수위: XKC-Y26은 통 벽 너머 물을 감지하면 출력 HIGH (센서 팀원 코드와 같은 기준)
 *       → 센서 높이까지 물이 있으면 "OK", 그 아래로 내려가면 "EMPTY" */
#include <stdio.h>
#include "pump.h"
#include "console.h"
#include "usart.h"

/* ---- 설정 ---- */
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

static uint8_t read_water(void)
{
  return HAL_GPIO_ReadPin(WATER_GPIO_Port, WATER_Pin) == WATER_PRESENT_LEVEL;
}

static void pump_pin(uint8_t on)
{
  HAL_GPIO_WritePin(PUMP_GPIO_Port, PUMP_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* 펌프를 끄고 결과를 명령이 들어온 통로로 알림 */
static void pump_finish(const char *result)
{
  uint32_t ran = HAL_GetTick() - pump_start_tick;
  pump_pin(0);
  pumping = 0;
  pump_sum_ms += ran;

  UART_HandleTypeDef *prev_out = console_get();
  console_set(console_reply_uart());
  printf("%s W ran=%lums total=%lums water=%s\r\n", result, (unsigned long)ran,
         (unsigned long)pump_sum_ms, water_ok ? "OK" : "EMPTY");
  console_set(prev_out);
}

void pump_init(void)
{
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
  if (!water_ok) { pump_finish("EMPTY"); return; }   /* 뿌리는 중에 물이 떨어짐 → 공회전 방지 */
#endif
  if (now - pump_start_tick >= pump_duration_ms) pump_finish("DONE");
}

int pump_spray(uint32_t ms)
{
#if PUMP_REQUIRE_WATER
  if (!water_ok) return -1;
#endif
  if (ms > PUMP_MAX_MS) ms = PUMP_MAX_MS;
  if (pumping) pump_sum_ms += HAL_GetTick() - pump_start_tick;   /* 뿌리는 중에 다시 오면 시간만 새로 */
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
uint8_t  pump_has_water(void) { return water_ok; }
uint32_t pump_total_ms(void)  { return pump_sum_ms; }

void pump_print_status(void)
{
  if (pumping) {
    uint32_t ran = HAL_GetTick() - pump_start_tick;
    uint32_t left = (ran < pump_duration_ms) ? pump_duration_ms - ran : 0;
    printf("water %s | pump ON (%lums left) | sprayed total %lums\r\n",
           water_ok ? "OK" : "EMPTY", (unsigned long)left, (unsigned long)pump_sum_ms);
  } else {
    printf("water %s | pump OFF | sprayed total %lums\r\n",
           water_ok ? "OK" : "EMPTY", (unsigned long)pump_sum_ms);
  }
}
