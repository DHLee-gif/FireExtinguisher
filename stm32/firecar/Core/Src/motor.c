/* motor.c: ① 모터 구동 (TB6612FNG + TIM1 PWM)
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */

#include "motor.h"
#include "tim.h"

/* PWM 출력 시작: CubeMX는 설정만 해두고, 실제 출력은 여기서 켜야 함 */
void motor_start_pwm(void)
{
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
}

/* TB6612 깨우기 (STBY = HIGH). 정지 상태를 만든 뒤에 부를 것 */
void motor_enable(void)
{
  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);
}

/* 모터 한 쌍 제어: pwm = -PWM_MAX ~ +PWM_MAX
 * 양수면 IN1=HIGH, IN2=LOW (정방향), 음수면 반대 (역방향)
 * 크기(절댓값)가 PWM 듀티 → 속도 */
static void motor_set(uint32_t channel,
                      GPIO_TypeDef *in1_port, uint16_t in1_pin,
                      GPIO_TypeDef *in2_port, uint16_t in2_pin,
                      int pwm)
{
  if (pwm >  PWM_LIMIT) pwm =  PWM_LIMIT;   /* 모터 정격(6V) 보호 */
  if (pwm < -PWM_LIMIT) pwm = -PWM_LIMIT;

  if (pwm >= 0) {
    HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
  } else {
    HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_SET);
    pwm = -pwm;
  }
  __HAL_TIM_SET_COMPARE(&htim1, channel, (uint32_t)pwm);
}

/* PWM 값으로 직접 구동 (PI 제어가 사용)
 * left/right는 "차의 실제 왼쪽/오른쪽", +는 "차를 앞으로" 기준
 * → SWAP_LR, MOTOR_x_DIR로 하드웨어 채널과 방향에 맞게 바꿔서 출력 */
void drive_pwm(int left_pwm, int right_pwm)
{
  int a = SWAP_LR ? right_pwm : left_pwm;   /* 채널 A에 줄 값 */
  int b = SWAP_LR ? left_pwm  : right_pwm;  /* 채널 B에 줄 값 */
  motor_set(TIM_CHANNEL_1, AIN1_GPIO_Port, AIN1_Pin, AIN2_GPIO_Port, AIN2_Pin, MOTOR_A_DIR * a);  /* L1 + L2 라벨 모터 */
  motor_set(TIM_CHANNEL_2, BIN1_GPIO_Port, BIN1_Pin, BIN2_GPIO_Port, BIN2_Pin, MOTOR_B_DIR * b);  /* R1 + R2 라벨 모터 */
}

/* 퍼센트로 구동: drive(60, 60) 전진, drive(-60, -60) 후진 (PI 없이 직접 돌릴 때) */
void drive(int left, int right)
{
  drive_pwm(PWM_MAX * left / 100, PWM_MAX * right / 100);
}

/* 정지: PWM 0, 방향 핀 모두 LOW */
void motor_stop(void)
{
  drive_pwm(0, 0);
  HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
}
