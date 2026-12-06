/* cmd.c: 명령 통로 (PC USART2 + 블루투스 USART1): 수신, 명령 해석, HC-05 AT 모드
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */

#include <stdio.h>
#include <stdlib.h>   /* atoi */
#include <ctype.h>    /* toupper */
#include "cmd.h"
#include "console.h"
#include "imu.h"
#include "nav.h"
#include "pi_link.h"
#include "pump.h"
#include "env.h"
#include "mission.h"
#include "speed_ctrl.h"
#include "usart.h"

/* ---- 명령 인터페이스 ----
 * 명령에 숫자를 안 붙이면 쓰는 기본 속도, 그리고 허용 최대 속도 [cnt/10ms]
 * (바퀴 띄우고 PWM 100%여도 대략 60 정도라 여유 있게 40으로 제한) */
#define CMD_DEFAULT_SPEED  20
#define CMD_MAX_SPEED      40
#define CMD_LINE_MAX       32     /* 명령 한 줄 최대 글자 수 */
#define RX_RING_SIZE       256    /* 수신 링버퍼 크기 (2의 거듭제곱). Pi 패킷이 한꺼번에 와도 안 넘치게 64 → 256 */

/* 안전장치: 마지막 명령 후 이 시간(ms) 동안 새 명령이 없으면 자동 정지
 * 지금은 손으로 명령 보내는 테스트라 2초, 라즈베리파이가 계속 보내게 되면 500 정도로 줄이기 */
#define CMD_TIMEOUT_MS     2000

/* HC-05 통신 속도: 평소(데이터 모드) 9600, AT 설정 모드는 38400으로 고정 */
#define BT_BAUD_DATA       9600
#define BT_BAUD_AT         38400

/* 명령을 받는 통로 하나(UART 하나)에 필요한 것들을 묶은 구조체
 * PC(USART2, USB)와 블루투스(USART1, HC-05) 두 개를 똑같은 코드로 처리하기 위해 */
typedef struct {
  UART_HandleTypeDef *huart;               /* 어느 UART인지 */
  uint8_t interactive;                     /* 1: 에코·프롬프트 출력(PC 터미널), 0: 안 함(폰 앱은 자기가 보여줌) */
  uint8_t rx_byte;                         /* HAL이 1글자 받아 넣는 자리 */
  volatile uint8_t ring[RX_RING_SIZE];     /* 받은 글자 저장소 (원형) */
  volatile uint16_t head;                  /* 인터럽트가 쓰는 위치 */
  uint16_t tail;                           /* 메인 루프가 읽는 위치 */
  char line[CMD_LINE_MAX];                 /* 조립 중인 명령 한 줄 */
  uint8_t len;
  uint8_t junk;                            /* 1: 이 줄에 글자가 아닌 바이트가 섞임 → Enter가 와도 실행 안 하고 버림 */
  pkt_rx_t pkt;                            /* 조립 중인 Pi 패킷 (바이너리) */
} cmd_port_t;

static cmd_port_t port_pc = { .huart = &huart2, .interactive = 1 };
static cmd_port_t port_bt = { .huart = &huart1, .interactive = 0 };

/* AT 중계 모드: 1이면 PC 터미널 ↔ HC-05를 그대로 이어줌 (HC-05 설정 확인·변경용) */
static uint8_t at_bridge = 0;

/* 앞에서 쓰는 함수 미리 알림 */
static void at_bridge_enter(void);

/* 사용법 출력 */
void cmd_print_help(void)
{
  printf("\r\nCommands (speed: 0~%d cnt/10ms, default %d)\r\n", CMD_MAX_SPEED, CMD_DEFAULT_SPEED);
  printf("  F n : forward      B n : backward\r\n");
  printf("  L n : turn left    R n : turn right\r\n");
  printf("  S   : stop         ?   : status\r\n");
  printf("  O   : set home here (x=y=0, yaw=0)   (Z = same as O)\r\n");
  printf("  I   : I2C scan + IMU re-init (also sets home)\r\n");
  printf("  G   : go home (turn to home, drive straight, repeat up to %d times)\r\n", HOME_MAX_TRIES);
  printf("  T n : turn n deg in place (+ left, - right, e.g. T 90, T -90)\r\n");
  printf("  D n : drive n cm straight (+ forward, - backward, e.g. D 50, D -30)\r\n");
  printf("  P   : show latest Raspberry Pi packets (line / lidar / fire)\r\n");
  printf("  W n : water pump n seconds (1~%d), W 0 = stop. Refused if no water\r\n", PUMP_MAX_MS / 1000);
  printf("  C   : tank refilled (water time back to full)\r\n");
  printf("  M   : autonomous firefighting ON/OFF (M 1 / M 0). Start point = home (water base)\r\n");
  printf("  ATMODE : HC-05 AT setting mode (PC terminal only)\r\n> ");
}

/* 현재 상태 출력 (? 명령): 각 파일이 자기 줄을 출력 */
static void print_status(void)
{
  speed_print_status();
  imu_print_status();
  nav_print_status();
  pi_link_print_status();
  pump_print_status();
  env_print_status();
  mission_print_status();
}

/* 대소문자 무시하고 두 문자열이 같은지 */
static int str_eq_nocase(const char *a, const char *b)
{
  while (*a && *b) {
    if (toupper((unsigned char)*a) != toupper((unsigned char)*b)) return 0;
    a++; b++;
  }
  return (*a == '\0' && *b == '\0');
}

/* 명령 한 줄 해석·실행. 예: "F 20", "r15", "s", "?" */
static void process_command(char *line)
{
  while (*line == ' ') line++;              /* 앞 공백 건너뛰기 */
  if (*line == '\0') return;                /* 빈 줄은 무시 */

  /* ATMODE: 한 글자 명령보다 먼저 검사 (안 그러면 'A'로 시작하는 다른 명령처럼 해석됨)
   * HC-05 자신을 설정하는 모드라 PC 터미널에서만 허용 */
  if (str_eq_nocase(line, "ATMODE")) {
    if (console_get() == &huart2) at_bridge_enter();
    else printf("ERR ATMODE: PC only\r\n");
    return;
  }

  /* 무슨 명령이든 들어왔다 = 아직 연결이 살아 있다 → 타임아웃 시계 다시 시작 */
  console_keepalive();
  console_set_reply(console_get());

  char cmd = (char)toupper((unsigned char)line[0]);

  /* 자율주행 중에 사람이 움직이는 명령(F, S, T, G ...)을 보내면 자율주행 끄기 → 사람 명령이 우선 */
  if (cmd != '?' && cmd != 'P' && cmd != 'W' && cmd != 'M' && cmd != 'H' && cmd != 'C') mission_stop("manual command");

  /* C: 물 보충 완료 (Charge). 자율주행 중 집에서 기다릴 때 이걸 보내면 다시 불로 출동 */
  if (cmd == 'C') { pump_refill(); printf("OK C (water full)\r\n"); return; }

  /* M: 자율 화재 진압 켜기/끄기 (숫자 없으면 켜져 있으면 끄고, 꺼져 있으면 켬) */
  if (cmd == 'M') {
    char *p = line + 1;
    while (*p == ' ') p++;
    int on = (*p == '\0') ? !mission_active() : (atoi(p) != 0);
    if (on) mission_start();
    else if (mission_active()) mission_stop("M 0");
    else printf("OK M 0 (mission is off)\r\n");
    return;
  }

  /* 회전 중에 다른 명령(상태 조회 ? 제외)이 오면 회전 취소 → 그 명령이 우선 */
  /* 펌프(W)는 회전·이동과 같이 쓸 수 있으므로 취소하지 않음 */
  if (cmd != '?' && cmd != 'P' && cmd != 'W') nav_cancel();

  /* T: 각도는 음수(오른쪽)도 있고 범위도 속도와 달라서 따로 처리 */
  if (cmd == 'T') {
    char *p = line + 1;
    while (*p == ' ') p++;
    if (!(isdigit((unsigned char)*p) || ((*p == '-' || *p == '+') && isdigit((unsigned char)p[1])))) {
      printf("ERR T needs angle (e.g. T 90, T -90)\r\n");
      return;
    }
    int ang = atoi(p);
    if (ang > 360 || ang < -360) { printf("ERR T range -360~360\r\n"); return; }
    nav_turn(ang);
    return;
  }


  /* W: 펌프 n초 (0이면 끄기) */
  if (cmd == 'W') {
    char *p = line + 1;
    while (*p == ' ') p++;
    if (!isdigit((unsigned char)*p)) { printf("ERR W needs seconds (e.g. W 3, W 0)\r\n"); return; }
    int sec = atoi(p);
    if (sec == 0) { pump_stop(); printf("OK W 0\r\n"); return; }
    if (sec > PUMP_MAX_MS / 1000) { printf("ERR W max %d s\r\n", PUMP_MAX_MS / 1000); return; }
    if (pump_spray((uint32_t)sec * 1000U) != 0) { printf("ERR W: no water (EMPTY) - refill and send C\r\n"); return; }
    printf("OK W %d\r\n", sec);
    return;
  }
  /* D: 거리(cm), 음수는 후진 */
  if (cmd == 'D') {
    char *p = line + 1;
    while (*p == ' ') p++;
    if (!(isdigit((unsigned char)*p) || ((*p == '-' || *p == '+') && isdigit((unsigned char)p[1])))) {
      printf("ERR D needs cm (e.g. D 50, D -30)\r\n");
      return;
    }
    int cm = atoi(p);
    if (cm > DRIVE_MAX_CM || cm < -DRIVE_MAX_CM) { printf("ERR D range -%d~%d\r\n", DRIVE_MAX_CM, DRIVE_MAX_CM); return; }
    nav_drive(cm);
    return;
  }

  /* 숫자 부분: 없으면 기본 속도 */
  int v = CMD_DEFAULT_SPEED;
  char *num = line + 1;
  while (*num == ' ') num++;
  if (*num != '\0') {
    if (!isdigit((unsigned char)*num)) { printf("ERR bad number\r\n"); return; }
    v = atoi(num);
  }
  if (v > CMD_MAX_SPEED) { printf("ERR max %d\r\n", CMD_MAX_SPEED); return; }

  switch (cmd) {
    case 'F': set_speed( v,  v); printf("OK F %d\r\n", v); break;
    case 'B': set_speed(-v, -v); printf("OK B %d\r\n", v); break;
    case 'L': set_speed(-v,  v); printf("OK L %d\r\n", v); break;   /* 왼쪽 뒤로, 오른쪽 앞으로 */
    case 'R': set_speed( v, -v); printf("OK R %d\r\n", v); break;   /* 왼쪽 앞으로, 오른쪽 뒤로 */
    case 'S': set_speed( 0,  0); pump_stop(); printf("OK S\r\n"); break;   /* S = 모터와 펌프 모두 정지 */
    case '?': print_status();                                  break;
    case 'P': pi_link_print_packets();                         break;
    case 'H': cmd_print_help();                                    return;
    case 'G': printf("OK G (going home)\r\n"); mission_go_home(); break;
    case 'O':
    case 'Z': nav_set_home(); mission_clear_path(); printf("OK O (home set here)\r\n"); break;
    case 'I': imu_reset_counters();
              i2c_scan(); imu_init(); nav_set_home(); mission_clear_path();
              printf("home set here\r\n");                  break;
    default:  printf("ERR unknown '%c' (H: help)\r\n", line[0]); break;
  }
}

/* 한 통로의 링버퍼에서 글자를 꺼내 한 줄로 모으고, Enter가 오면 실행
 * 답장은 그 명령이 들어온 통로로 보냄 */
static void port_poll(cmd_port_t *p)
{
  console_set(p->huart);
  while (p->tail != p->head) {
    uint8_t b = p->ring[p->tail & (RX_RING_SIZE - 1)];
    p->tail++;

    /* Pi 패킷: 0xC3으로 시작하거나 이미 조립 중이면 바이너리로 처리 (에코·명령 해석 안 함) */
    if (p->pkt.len > 0 || b == PKT_SYNC) {
      if (p->pkt.len == 0) {   /* 새 패킷 시작: Pi는 명령 줄 중간에 패킷을 끼워 보내지 않으므로, 모으던 줄은 깨진 찌꺼기 → 버림 */
        p->len = 0;
        p->junk = 0;
      }
      uint32_t errors = pi_link_errors();
      pi_link_feed(&p->pkt, b);
      if (pi_link_errors() != errors) p->junk = 1;   /* 깨진 패킷 → 다음 패킷 전까지 오는 바이트는 명령이 아님 */
      continue;
    }
    char c = (char)b;

    /* 깨진 패킷 방어: 바이트가 하나 빠지면 패킷 경계가 어긋나서 패킷 안의 숫자가 글자로 들어온다.
     * 그 안에 0x0A가 있으면 "B..." 같은 엉뚱한 명령이 실행되므로(실제로 미션이 꺼졌음),
     * 사람이 칠 수 없는 바이트(제어 문자, 0x80 이상)가 섞인 줄은 통째로 버린다. */
    if (b >= 0x80 || (b < 0x20 && c != '\r' && c != '\n' && c != '\b')) {
      p->junk = 1;
      continue;
    }

    if (c == '\r' || c == '\n') {            /* Enter: 한 줄 완성 (CR+LF면 두 번째는 빈 줄이라 무시됨) */
      if (p->junk) {                         /* 깨진 줄: 실행하지 않고 버림 */
        p->junk = 0;
        p->len = 0;
        continue;
      }
      if (p->len > 0) {
        if (p->interactive) printf("\r\n");
        p->line[p->len] = '\0';
        process_command(p->line);
        p->len = 0;
        if (p->interactive) printf("> ");
      }
    } else if (c == '\b' || c == 0x7F) {      /* 백스페이스: 한 글자 지우기 */
      if (p->len > 0) {
        p->len--;
        if (p->interactive) printf("\b \b");
      }
    } else if (p->len < CMD_LINE_MAX - 1) {
      p->line[p->len++] = c;
      if (p->interactive && !p->junk) HAL_UART_Transmit(p->huart, (uint8_t *)&c, 1, HAL_MAX_DELAY);  /* 에코 */
    }
  }
  console_set(&huart2);
}

/* 두 통로 모두 확인 */
static void uart_poll_commands(void)
{
  port_poll(&port_pc);
  port_poll(&port_bt);
}

/* 안전장치: 움직이는 중인데 CMD_TIMEOUT_MS 동안 명령이 없으면 정지 */
void cmd_check_timeout(void)
{
  if (speed_has_target() &&
      (console_idle_ms() > CMD_TIMEOUT_MS)) {
    set_speed(0, 0);
    console_set(console_reply_uart());
    printf("STOP (timeout)\r\n");
    console_set(&huart2);
  }
}

/* HC-05 쪽 UART(USART1) 속도를 바꿈: 받던 걸 멈추고 → 새 속도로 다시 설정 → 다시 받기 시작 */
static void bt_set_baud(uint32_t baud)
{
  HAL_UART_AbortReceive_IT(&huart1);
  huart1.Init.BaudRate = baud;
  if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
  port_bt.tail = port_bt.head;   /* 이전 속도로 받은 깨진 글자 버리기 */
  port_bt.len  = 0;
  HAL_UART_Receive_IT(&huart1, &port_bt.rx_byte, 1);
}

/* AT 중계 모드 시작: 모터 멈추고 HC-05 쪽을 38400으로 */
static void at_bridge_enter(void)
{
  set_speed(0, 0);
  bt_set_baud(BT_BAUD_AT);
  at_bridge = 1;
  printf("=== HC-05 AT mode (%d bps) ===\r\n", BT_BAUD_AT);
  printf("1) Unplug HC-05 VCC\r\n");
  printf("2) Hold the button on HC-05 and plug VCC back in\r\n");
  printf("3) LED blinks slowly (2s on / 2s off) -> release button\r\n");
  printf("Type AT commands (AT, AT+PSWD?, AT+UART? ...). EXIT to quit.\r\n> ");
}

/* AT 중계 모드 끝: HC-05 쪽을 평소 속도(9600)로 되돌림 */
static void at_bridge_exit(void)
{
  at_bridge = 0;
  bt_set_baud(BT_BAUD_DATA);
  printf("=== AT mode off. Unplug/replug HC-05 VCC (without button) ===\r\n> ");
}

/* AT 중계 모드 동작
 * - HC-05가 보낸 글자 → 그대로 PC 터미널에 출력
 * - PC에서 친 줄 → Enter 치면 끝에 CR+LF 붙여서 HC-05로 전송 (AT 명령은 CR+LF로 끝나야 함) */
void cmd_at_poll(void)
{
  /* HC-05 → PC */
  while (port_bt.tail != port_bt.head) {
    uint8_t c = port_bt.ring[port_bt.tail & (RX_RING_SIZE - 1)];
    port_bt.tail++;
    HAL_UART_Transmit(&huart2, &c, 1, HAL_MAX_DELAY);
  }

  /* PC → HC-05 (한 줄씩) */
  cmd_port_t *p = &port_pc;
  while (p->tail != p->head) {
    char c = (char)p->ring[p->tail & (RX_RING_SIZE - 1)];
    p->tail++;

    if (c == '\r' || c == '\n') {
      if (p->len > 0) {
        p->line[p->len] = '\0';
        printf("\r\n");
        if (str_eq_nocase(p->line, "EXIT")) {
          p->len = 0;
          at_bridge_exit();
          return;
        }
        HAL_UART_Transmit(&huart1, (uint8_t *)p->line, p->len, HAL_MAX_DELAY);
        HAL_UART_Transmit(&huart1, (uint8_t *)"\r\n", 2, HAL_MAX_DELAY);
        p->len = 0;
      }
    } else if (c == '\b' || c == 0x7F) {
      if (p->len > 0) { p->len--; printf("\b \b"); }
    } else if (p->len < CMD_LINE_MAX - 1) {
      p->line[p->len++] = c;
      HAL_UART_Transmit(&huart2, (uint8_t *)&c, 1, HAL_MAX_DELAY);  /* 에코 */
    }
  }
}

/* 수신 인터럽트에서 부름: 받은 1글자를 링버퍼에 넣고 다음 1글자 수신을 다시 걸어둠 */
static void port_rx_isr(cmd_port_t *p)
{
  p->ring[p->head & (RX_RING_SIZE - 1)] = p->rx_byte;
  p->head++;
  HAL_UART_Receive_IT(p->huart, &p->rx_byte, 1);
}

/* ---------------- 다른 파일에서 부르는 함수 ---------------- */

/* UART 1글자 수신 인터럽트 시작 (PC, 블루투스 둘 다)
 * → 글자가 오면 HAL_UART_RxCpltCallback 호출 */
void cmd_start_rx(void)
{
  HAL_UART_Receive_IT(port_pc.huart, &port_pc.rx_byte, 1);
  HAL_UART_Receive_IT(port_bt.huart, &port_bt.rx_byte, 1);
}

void cmd_poll(void) { uart_poll_commands(); }
uint8_t cmd_in_at_mode(void) { return at_bridge; }

/* UART 1글자 수신 완료: 어느 UART인지 보고 그 통로의 링버퍼에 넣음
 * (HAL_UART_Receive_IT는 1번 받으면 끝나므로 port_rx_isr에서 매번 다시 호출) */
void cmd_uart_rx_done(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)      port_rx_isr(&port_pc);
  else if (huart->Instance == USART1) port_rx_isr(&port_bt);
}

/* 수신 에러(오버런 등)가 나면 HAL이 수신을 멈추므로 다시 시작 */
void cmd_uart_error(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)      HAL_UART_Receive_IT(&huart2, &port_pc.rx_byte, 1);
  else if (huart->Instance == USART1) HAL_UART_Receive_IT(&huart1, &port_bt.rx_byte, 1);
}
