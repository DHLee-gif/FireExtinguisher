/* encoder.c: ② 엔코더 (TIM2·TIM3 엔코더 모드)
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */

#include "encoder.h"
#include "motor.h"   /* SWAP_LR, MOTOR_x_DIR, ENC_x_DIR (모터와 같은 좌우·방향 기준) */
#include "tim.h"

/* 엔코더 누적 카운트 (전원 켠 뒤부터 계속 더해짐)
 * 이제 TIM6 인터럽트에서만 갱신하므로 volatile */
static volatile int32_t enc_left_total  = 0;
static volatile int32_t enc_right_total = 0;
/* 직전에 읽은 타이머 카운터 값 (16비트) */
static uint16_t enc_left_prev  = 0;
static uint16_t enc_right_prev = 0;

/* 엔코더 카운트 시작 (A상·B상 둘 다 사용) */
void encoder_init(void)
{
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  enc_left_prev  = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
  enc_right_prev = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
}

/* 엔코더 읽기: 16비트 카운터가 넘어가도(65535 → 0) 차이를 int16_t로 계산하면
 * 증가/감소량이 올바르게 나옴. 이제 TIM6 인터럽트에서 10ms마다 호출 */
void encoder_update(void)
{
  uint16_t now_a = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);   /* 채널 A 모터 엔코더 */
  uint16_t now_b = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);   /* 채널 B 모터 엔코더 */

  /* 각 채널의 증가량을 "차가 앞으로 가면 +" 기준으로 바꿈
   * (모터 방향을 뒤집은 채널은 엔코더도 같이 뒤집어야 PI가 반대로 폭주하지 않음) */
  int32_t d_a = ENC_A_DIR * MOTOR_A_DIR * (int16_t)(now_a - enc_left_prev);
  int32_t d_b = ENC_B_DIR * MOTOR_B_DIR * (int16_t)(now_b - enc_right_prev);

  /* 차의 실제 왼쪽/오른쪽에 더하기 */
  enc_left_total  += SWAP_LR ? d_b : d_a;
  enc_right_total += SWAP_LR ? d_a : d_b;

  enc_left_prev  = now_a;   /* 변수 이름과 달리 prev는 TIM2(A)/TIM3(B) 원래 값 저장용 */
  enc_right_prev = now_b;
}

int32_t encoder_left_total(void)  { return enc_left_total; }
int32_t encoder_right_total(void) { return enc_right_total; }
