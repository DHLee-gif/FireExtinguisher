/* speed_ctrl.c: ③ 속도 PI 제어 (TIM6 10ms)
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */

#include <stdio.h>
#include "speed_ctrl.h"
#include "encoder.h"
#include "motor.h"

/* ---- 속도 PI 제어 (TIM6 10ms마다 실행) ----
 * 속도 단위: 10ms 동안 늘어난 엔코더 카운트 (cnt/10ms)
 * 참고: 바퀴 띄우고 60%(PWM 960)일 때 약 37 cnt/10ms 나왔음 → 1 cnt/10ms ≈ PWM 26
 * KF: 목표 속도에 맞는 PWM을 미리 대충 넣어주는 값 (피드포워드)
 * KP: 지금 오차만큼 바로 보정
 * KI: 오차가 계속 남아 있으면 조금씩 쌓아서 보정 (뻑뻑한 쪽을 끝까지 따라잡게 함) */
#define KF             12.0f   /* 6V 때 22 → 전압 2배라 절반 정도로 */
#define KP             8.0f    /* 6V 때 15 */
#define KI             1.0f    /* 6V 때 2 */

/* PI 제어 변수 (인터럽트와 main이 같이 보므로 volatile) */
static volatile int target_l = 0, target_r = 0;   /* 목표 속도 [cnt/10ms] */
static volatile int speed_l  = 0, speed_r  = 0;   /* 측정 속도 [cnt/10ms] */
static volatile int pwm_l    = 0, pwm_r    = 0;   /* 출력 PWM (-1599 ~ 1599) */
static float integ_l = 0.0f, integ_r = 0.0f;      /* 오차 누적값 (I항) */

/* 목표 속도 지정 [cnt/10ms]: set_speed(20, 20) 전진, set_speed(0, 0) 정지 */
void set_speed(int left, int right)
{
  target_l = left;
  target_r = right;
}

/* 바퀴 하나의 PI 계산 → PWM 반환 */
static int pi_calc(int target, int speed, float *integ)
{
  if (target == 0) {          /* 정지 명령이면 누적값도 비우고 PWM 0 */
    *integ = 0.0f;
    return 0;
  }

  float err = (float)(target - speed);
  *integ += err;

  /* 안티 와인드업: I항만으로 PWM_LIMIT를 넘지 않게 누적값 제한
   * (바퀴를 손으로 오래 잡고 있어도 누적값이 끝없이 커지지 않게) */
  float i_max = (float)PWM_LIMIT / KI;
  if (*integ >  i_max) *integ =  i_max;
  if (*integ < -i_max) *integ = -i_max;

  float out = KF * target + KP * err + KI * (*integ);
  if (out >  PWM_LIMIT) out =  PWM_LIMIT;
  if (out < -PWM_LIMIT) out = -PWM_LIMIT;
  return (int)out;
}

/* 10ms마다 실행: 속도 측정 → PI 계산 → PWM 출력 */
void speed_ctrl_tick(void)
{
  int32_t prev_l = encoder_left_total();
  int32_t prev_r = encoder_right_total();
  encoder_update();
  speed_l = (int)(encoder_left_total()  - prev_l);
  speed_r = (int)(encoder_right_total() - prev_r);

  pwm_l = pi_calc(target_l, speed_l, &integ_l);
  pwm_r = pi_calc(target_r, speed_r, &integ_r);
  drive_pwm(pwm_l, pwm_r);
}

uint8_t speed_is_stopped(void)
{
  return target_l == 0 && target_r == 0 && speed_l == 0 && speed_r == 0;
}

uint8_t speed_has_target(void)
{
  return target_l != 0 || target_r != 0;
}

/* 전진 중인지: 두 바퀴 목표가 모두 + (제자리 회전은 좌우가 반대라 해당 안 됨) */
uint8_t speed_moving_forward(void)
{
  return target_l > 0 && target_r > 0;
}

/* 현재 상태 한 줄 출력 (? 명령) */
void speed_print_status(void)
{
  printf("tgt L=%d R=%d | spd L=%d R=%d | pwm L=%d R=%d | enc L=%ld R=%ld\r\n",
         target_l, target_r, speed_l, speed_r, pwm_l, pwm_r,
         (long)encoder_left_total(), (long)encoder_right_total());
}
