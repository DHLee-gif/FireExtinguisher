/* console.h: printf 출력 UART와 "마지막 명령" 정보
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */
#ifndef CONSOLE_H
#define CONSOLE_H

#include "main.h"

void console_set(UART_HandleTypeDef *huart);         /* printf를 이 UART로 */
UART_HandleTypeDef *console_get(void);
void console_set_reply(UART_HandleTypeDef *huart);   /* 결과를 돌려줄 UART 기억 */
UART_HandleTypeDef *console_reply_uart(void);
void console_keepalive(void);                        /* 명령 타임아웃 시계 다시 시작 */
uint32_t console_idle_ms(void);                      /* 마지막 명령 뒤 지난 시간 [ms] */

#endif /* CONSOLE_H */
