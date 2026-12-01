/* cmd.h: 명령 통로 (PC USART2 + 블루투스 USART1): 수신, 명령 해석, HC-05 AT 모드
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */
#ifndef CMD_H
#define CMD_H

#include "main.h"

void    cmd_start_rx(void);                        /* 두 UART 1글자 수신 인터럽트 시작 */
void    cmd_print_help(void);
void    cmd_poll(void);                            /* 받은 글자 처리 (PC, 블루투스 둘 다) */
void    cmd_check_timeout(void);                   /* 움직이는데 명령이 끊기면 정지 */
uint8_t cmd_in_at_mode(void);                      /* HC-05 AT 중계 모드인지 */
void    cmd_at_poll(void);                         /* AT 중계 모드 동작 */
void    cmd_uart_rx_done(UART_HandleTypeDef *huart);   /* HAL_UART_RxCpltCallback에서 */
void    cmd_uart_error(UART_HandleTypeDef *huart);     /* HAL_UART_ErrorCallback에서 */

#endif /* CMD_H */
