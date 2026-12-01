/* encoder.h: ② 엔코더 (TIM2·TIM3 엔코더 모드)
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */
#ifndef ENCODER_H
#define ENCODER_H

#include "main.h"

void    encoder_init(void);         /* 엔코더 카운트 시작 */
void    encoder_update(void);       /* 지난번 뒤로 늘어난 칸을 누적 (TIM6 인터럽트에서 10ms마다) */
int32_t encoder_left_total(void);   /* 차 왼쪽 누적 카운트, 앞으로 가면 + */
int32_t encoder_right_total(void);

#endif /* ENCODER_H */
