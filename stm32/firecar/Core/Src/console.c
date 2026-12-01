/* console.c: printf 출력 UART와 "마지막 명령" 정보
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */

#include "console.h"
#include "usart.h"

/* printf가 출력할 UART: 명령이 들어온 쪽으로 답하기 위해 잠깐씩 바꿔 씀 */
static UART_HandleTypeDef *out_uart = &huart2;

/* 타임아웃 안전장치용: 마지막으로 명령을 받은 시각과 통로 */
static uint32_t last_cmd_tick = 0;
static UART_HandleTypeDef *last_cmd_uart = &huart2;

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* printf 출력을 out_uart로 보냄
 * 기본은 USART2(PC 터미널, 115200bps), 블루투스 명령에 답할 때는 USART1(HC-05, 9600bps) */
int _write(int file, char *ptr, int len)
{
  (void)file;
  HAL_UART_Transmit(out_uart, (uint8_t *)ptr, len, HAL_MAX_DELAY);
  return len;
}

void console_set(UART_HandleTypeDef *huart) { out_uart = huart; }
UART_HandleTypeDef *console_get(void)       { return out_uart; }

/* 명령 결과를 보낼 곳 = 마지막 명령이 들어온 UART */
void console_set_reply(UART_HandleTypeDef *huart) { last_cmd_uart = huart; }
UART_HandleTypeDef *console_reply_uart(void)      { return last_cmd_uart; }

/* "아직 연결이 살아 있다" 표시: 명령 타임아웃 시계를 다시 시작 */
void console_keepalive(void) { last_cmd_tick = HAL_GetTick(); }
uint32_t console_idle_ms(void) { return HAL_GetTick() - last_cmd_tick; }
