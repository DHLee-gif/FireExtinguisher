/* lcd.c: 16x2 I2C LCD에 지금 차(AMR) 상태 표시
 *
 * 화면 예시
 *   EXPLORE   W 75%      ← 1줄: 미션 단계 + 물 잔량
 *   Exploring...         ← 2줄: 지금 하는 일 (사람이 읽는 문장)
 *
 * 왜 조금씩 쓰나: LCD 글자 1개 = I2C 4바이트. 화면 전체(32글자)를 한 번에 쓰면 메인 루프가
 * 수 ms 멈추고, 그동안 장애물 정지·IMU 읽기가 늦어진다. 그래서 화면에 보일 글을 0.3초마다
 * 정해 두고, 메인 루프 한 바퀴에 바뀐 글자 2개씩만 쓴다 (바뀐 게 없으면 I2C를 아예 안 씀).
 *
 * 프로토콜은 수업 라이브러리(My_Lib/i2c_lcd)와 같음: PCF8574 4비트 모드, 바이트 하나를
 * 위 4비트·아래 4비트로 나눠 EN을 1→0으로 바꾸며 보냄 */

#include <stdio.h>
#include <string.h>
#include "lcd.h"
#include "i2c.h"
#include "mission.h"
#include "pump.h"

#define LCD_COLS           16
#define LCD_REFRESH_MS     300    /* 보여줄 글을 다시 정하는 간격 */
#define LCD_CHARS_PER_LOOP 2      /* 메인 루프 한 바퀴에 쓰는 글자 수 (1글자 ≈ 0.1~0.4ms) */
#define LCD_MAX_ERRORS     5      /* I2C 실패가 연속으로 이만큼 나면 LCD 끔 (IMU가 같은 선을 쓰므로 방해하지 않게) */
#define LCD_TIMEOUT_MS     5

/* PCF8574 핀: P0=RS, P1=RW, P2=EN, P3=백라이트, P4~P7=데이터 */
#define PIN_RS  0x01
#define PIN_EN  0x04
#define PIN_BL  0x08

static uint16_t lcd_addr = 0;          /* 찾은 주소 (<<1 된 값), 0이면 LCD 없음 */
static uint8_t  lcd_ok = 0;
static uint8_t  lcd_errors = 0;
static char     want[2][LCD_COLS + 1];     /* 보여주고 싶은 글 */
static char     shown[2][LCD_COLS + 1];    /* 지금 화면에 있는 글 */
static int8_t   cur_row = -1, cur_col = -1;  /* LCD 커서 위치 (-1: 모름) */
static uint32_t last_compose = 0;

/* 바이트 하나 보내기 (rs 0 = 명령, 1 = 글자) */
static void lcd_send(uint8_t value, uint8_t rs)
{
  if (!lcd_ok) return;
  uint8_t hi = value & 0xF0, lo = (uint8_t)(value << 4) & 0xF0, f = PIN_BL | (rs ? PIN_RS : 0);
  uint8_t d[4] = { hi | f | PIN_EN, hi | f, lo | f | PIN_EN, lo | f };
  if (HAL_I2C_Master_Transmit(&hi2c1, lcd_addr, d, 4, LCD_TIMEOUT_MS) == HAL_OK) {
    lcd_errors = 0;                    /* 연속 실패만 셈 */
  } else {
    cur_row = cur_col = -1;            /* 커서 위치를 모르게 됨 → 다음에 다시 지정 */
    if (++lcd_errors >= LCD_MAX_ERRORS) {
      lcd_ok = 0;
      printf("LCD off (I2C errors)\r\n");
    }
  }
}

static void fill(char *dst, const char *src)   /* 16칸에 맞춰 넣고 남는 칸은 공백 */
{
  size_t n = strlen(src);
  if (n > LCD_COLS) n = LCD_COLS;
  memset(dst, ' ', LCD_COLS);
  memcpy(dst, src, n);
  dst[LCD_COLS] = '\0';
}

void lcd_init(void)
{
  static const uint8_t candidates[] = { 0x27, 0x3F, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26,
                                        0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E };
  lcd_ok = 0;
  lcd_errors = 0;
  for (unsigned i = 0; i < sizeof candidates; i++) {
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(candidates[i] << 1), 2, LCD_TIMEOUT_MS) == HAL_OK) {
      lcd_addr = (uint16_t)(candidates[i] << 1);
      lcd_ok = 1;
      break;
    }
  }
  if (!lcd_ok) { printf("LCD: not found (running without it)\r\n"); return; }
  printf("LCD: found at 0x%02X\r\n", lcd_addr >> 1);

  /* HD44780 4비트 모드 시작 순서 (전원 켠 뒤 40ms 이상 기다린 다음) */
  HAL_Delay(50);
  lcd_send(0x30, 0); HAL_Delay(5);
  lcd_send(0x30, 0); HAL_Delay(1);
  lcd_send(0x30, 0); HAL_Delay(1);
  lcd_send(0x20, 0); HAL_Delay(1);     /* 4비트 모드 */
  lcd_send(0x28, 0); HAL_Delay(1);     /* 2줄, 5x8 글꼴 */
  lcd_send(0x08, 0); HAL_Delay(1);     /* 화면 끔 */
  lcd_send(0x01, 0); HAL_Delay(2);     /* 지우기 (1.5ms 걸림) */
  lcd_send(0x06, 0); HAL_Delay(1);     /* 글자 쓰면 커서 오른쪽으로 */
  lcd_send(0x0C, 0); HAL_Delay(1);     /* 화면 켬, 커서 안 보임 */

  for (int r = 0; r < 2; r++) { fill(shown[r], ""); fill(want[r], ""); }
  cur_row = cur_col = -1;
  lcd_message("FireBot AMR", "Booting...");
}

void lcd_message(const char *line1, const char *line2)
{
  fill(want[0], line1);
  fill(want[1], line2);
  /* 부팅 중에는 메인 루프가 아직 안 돌아서 바로 다 씀 (32글자, 한 번뿐) */
  for (int r = 0; r < 2 && lcd_ok; r++) {
    lcd_send((uint8_t)(0x80 | (r ? 0x40 : 0)), 0);
    for (int c = 0; c < LCD_COLS; c++) { lcd_send((uint8_t)want[r][c], 1); shown[r][c] = want[r][c]; }
  }
  cur_row = cur_col = -1;
}

/* 지금 상태로 보여줄 글 정하기 */
static void compose(void)
{
  const char *state = mission_state_name();
  const char *what;

  if      (!strcmp(state, "OFF"))      what = pump_is_on() ? "Spraying water" : "Ready (manual)";
  else if (!strcmp(state, "LOOK"))     what = "Looking around";
  else if (!strcmp(state, "EXPLORE"))  what = "Exploring...";
  else if (!strcmp(state, "TURN"))     what = "Choosing a path";
  else if (!strcmp(state, "AIM"))      what = "FIRE! Aiming";
  else if (!strcmp(state, "APPROACH")) what = "Approaching fire";
  else if (!strcmp(state, "CONFIRM"))  what = "Confirming fire";
  else if (!strcmp(state, "SPRAY"))    what = pump_is_on() ? "Spraying water" : "Turning nozzle";
  else if (!strcmp(state, "CHECK"))    what = "Is it out?";
  else if (!strcmp(state, "GOTO"))     what = mission_going_home() ? "Going home" : "Back to fire";
  else if (!strcmp(state, "FACE"))     what = "Facing the fire";
  else if (!strcmp(state, "REFILL"))   what = "Refill + send C";
  else if (!strcmp(state, "PAUSE"))    what = "Pi link lost";
  else if (!strcmp(state, "DONE"))     what = "Mission done";
  else                                 what = "";

  uint32_t cap = pump_water_capacity_ms();
  unsigned pct = cap ? (unsigned)((pump_water_left_ms() * 100U + cap / 2) / cap) : 0;
  char line[LCD_COLS + 8];
  snprintf(line, sizeof line, "%-10.10s W%3u%%", !strcmp(state, "OFF") ? "READY" : state, pct);
  fill(want[0], line);
  fill(want[1], what);
}

void lcd_update(void)
{
  if (!lcd_ok) return;
  uint32_t now = HAL_GetTick();
  if (now - last_compose >= LCD_REFRESH_MS) {
    last_compose = now;
    compose();
  }

  /* 화면과 다른 글자를 앞에서부터 찾아 LCD_CHARS_PER_LOOP개만 씀 */
  int written = 0;
  for (int r = 0; r < 2 && written < LCD_CHARS_PER_LOOP; r++) {
    for (int c = 0; c < LCD_COLS && written < LCD_CHARS_PER_LOOP; c++) {
      if (want[r][c] == shown[r][c]) continue;
      if (cur_row != r || cur_col != c) lcd_send((uint8_t)(0x80 | (r ? 0x40 : 0) | c), 0);
      lcd_send((uint8_t)want[r][c], 1);
      if (!lcd_ok) return;
      shown[r][c] = want[r][c];
      cur_row = (int8_t)r;
      cur_col = (int8_t)(c + 1);
      written++;
    }
  }
}
