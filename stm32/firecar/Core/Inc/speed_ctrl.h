/* speed_ctrl.h: ③ 속도 PI 제어 (TIM6 10ms)
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */
#ifndef SPEED_CTRL_H
#define SPEED_CTRL_H

#include "main.h"

void set_speed(int left, int right);   /* 목표 속도 [cnt/10ms]: set_speed(20, 20) 전진, set_speed(0, 0) 정지 */
void speed_ctrl_tick(void);            /* TIM6 인터럽트에서 10ms마다: 속도 측정 → PI → PWM */
uint8_t speed_is_stopped(void);        /* 목표 0 + 실제 속도 0 (바퀴 완전히 멈춤) */
uint8_t speed_has_target(void);        /* 움직이라는 명령이 있는지 */
uint8_t speed_moving_forward(void);    /* 두 바퀴 모두 앞으로 가라는 명령인지 (앞 장애물 검사용) */
void speed_print_status(void);         /* ? 명령의 첫 줄 */

#endif /* SPEED_CTRL_H */
