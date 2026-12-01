/* motor.h: ① 모터 구동 (TB6612FNG + TIM1 PWM)
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */
#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"

/* PWM 최대값: CubeMX TIM1 Period(ARR)와 같은 값이어야 함 */
#define PWM_MAX        1599

/* 실제로 허용하는 PWM 최대값
 * 18650 3개 직렬(완충 12.6V)로 6V 모터를 돌리므로 6 / 12.6 ≈ 48% → 1599 × 0.48 ≈ 760
 * (AA 4개 6V로 돌릴 때는 PWM_MAX로 바꿔도 됨) */
#define PWM_LIMIT      760

/* ---- 하드웨어 채널 ↔ 차의 실제 좌우 연결 ----
 * 채널 A = PWMA·AIN1·AIN2(AO1/AO2) + TIM2 엔코더 → L1·L2 라벨 모터
 * 채널 B = PWMB·BIN1·BIN2(BO1/BO2) + TIM3 엔코더 → R1·R2 라벨 모터
 * 차를 뒤집어 조립하면서 실제 위치가 바뀜 (앞 = TB6612 쪽 기준):
 *   L1·L2 모터(채널 A)가 오른쪽, R1·R2 모터(채널 B)가 왼쪽 */
#define SWAP_LR        1      /* 1: 채널 A를 오른쪽, 채널 B를 왼쪽으로 사용 */

/* 채널에 + 명령을 줬을 때 차를 앞으로 밀면 1, 뒤로 밀면 -1 */
#define MOTOR_A_DIR    (1)    /* F 20에서 채널 A(오른쪽)는 앞으로 돌았음 */
#define MOTOR_B_DIR    (-1)   /* F 20에서 채널 B(왼쪽)는 뒤로 돌았음 → 뒤집기 */

/* 채널에 + 명령을 줬을 때 엔코더 카운트가 늘면 1, 줄면 -1 (모터 자체 기준, 위와 별개)
 * 지금까지 테스트에서 두 채널 모두 +명령 → 카운트 증가였음 */
#define ENC_A_DIR      (1)
#define ENC_B_DIR      (1)

void motor_start_pwm(void);                   /* TIM1 PWM 출력 시작 (값 0) */
void motor_enable(void);                      /* TB6612 깨우기 (STBY = HIGH) */
void drive_pwm(int left_pwm, int right_pwm);  /* 차의 왼쪽/오른쪽 PWM, + = 앞으로 */
void drive(int left, int right);              /* 퍼센트로 구동 (PI 없이) */
void motor_stop(void);

#endif /* MOTOR_H */
