/* app.c: 부팅 순서, 메인 루프, 인터럽트 입구(HAL 콜백)
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */

#include <stdio.h>
#include "app.h"
#include "cmd.h"
#include "console.h"
#include "encoder.h"
#include "imu.h"
#include "motor.h"
#include "nav.h"
#include "pump.h"
#include "env.h"
#include "mission.h"
#include "lcd.h"
#include "speed_ctrl.h"
#include "tim.h"
#include "usart.h"

#define BOOT_WAIT_MS       5000          /* 전원 넣고 손 뗄 시간 (이 뒤에 영점을 잡음) */

/* 시작할 때 한 번: 출력 시작 → 정지 상태 → 영점 → 인터럽트 시작 */
void app_init(void)
{
  pump_init();      /* 가장 먼저: 펌프 끈 상태로 (릴레이가 LOW에서 켜지는 타입이면 켜자마자 돌 수 있어서) */

  /* 1) PWM 출력 시작: CubeMX는 설정만 해두고, 실제 출력은 여기서 켜야 함 */
  motor_start_pwm();

  /* 2) 엔코더 카운트 시작 (A상·B상 둘 다 사용) */
  encoder_init();

  /* 3) 정지 상태로 시작한 뒤 TB6612 깨우기 (STBY = HIGH) */
  motor_stop();
  motor_enable();
  env_init();       /* 온습도·CO 센서 준비 (TIM7 1us 시계) */

  printf("\r\n=== firecar command mode ===\r\n");
  printf("Hands off: calibrating in %d s...\r\n", BOOT_WAIT_MS / 1000);
  lcd_init();       /* LCD 찾아서 "Booting..." 표시 (없으면 그냥 넘어감) */
  lcd_message("FireBot AMR", "Hands off: calib");
  HAL_Delay(BOOT_WAIT_MS);   /* 전원 넣고 손 뗄 시간 → 그다음 자이로 영점을 잡으므로 차를 건드리지 않기 */

  /* 3-1) I2C 센서 확인 + MPU6050 영점 잡기 (약 1초, 이때 차를 건드리지 않기) */
  i2c_scan();
  imu_init();
  nav_set_home();   /* 켠 자리 = 집(출발점) */

  /* 4) 10ms 제어 타이머 시작 → 이때부터 HAL_TIM_PeriodElapsedCallback이 10ms마다 불림 */
  HAL_TIM_Base_Start_IT(&htim6);

  /* 5) UART 1글자 수신 인터럽트 시작 (PC, 블루투스 둘 다)
   *    → 글자가 오면 HAL_UART_RxCpltCallback 호출 */
  cmd_start_rx();
  cmd_print_help();

  console_set(&huart1);
  printf("firecar BT ready (H: help)\r\n");   /* 폰이 연결돼 있으면 보임 */
  console_set(&huart2);
}

/* 메인 루프 한 바퀴 (속도 PI 제어는 TIM6 인터럽트에서 따로 돌고 있음) */
void app_loop(void)
{
  pump_update();            /* 수위 확인 + 정해진 시간 지나면 펌프 끄기 (AT 모드에서도 항상) */

  /* 받은 글자가 있으면 명령으로 처리 (PID는 TIM6 인터럽트에서 따로 돌고 있음) */
  if (cmd_in_at_mode()) {
    cmd_at_poll();           /* HC-05 설정 중: PC ↔ HC-05 중계만 */
  } else {
    cmd_poll();              /* 평소: 명령 처리 */
    uint8_t still = speed_is_stopped() && !nav_busy();   /* 바퀴가 완전히 멈춰 있는지 */
    imu_update(still);       /* 자이로 읽어서 각도 누적 */
    env_update(still);       /* CO 2초마다, 온습도는 멈춰 있을 때만 2초마다 */
    nav_update();            /* T 회전, D 이동, 위치 (x, y), G 귀소 갱신 */
    mission_update();        /* M 자율 화재 진압: 단계별 판단 → nav에 회전·이동을 시킴 */
    mission_guard_update();  /* 전진 중 앞이 20cm보다 가까우면 정지 (수동 명령도) */
    lcd_update();            /* LCD: 바뀐 글자만 조금씩 (우선순위 가장 낮음) */
    cmd_check_timeout();
  }
}

/* ---------------- 인터럽트 입구 (HAL 콜백은 프로젝트에 하나씩만 있어야 해서 여기에 모음) ---------------- */

/* 타이머 주기 인터럽트 콜백: HAL이 TIM6 업데이트 인터럽트마다(10ms) 불러줌 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6) {
    speed_ctrl_tick();
  }
}

/* UART 1글자 수신 완료 콜백: 어느 UART인지 보고 그 통로의 링버퍼에 넣음
 * (HAL_UART_Receive_IT는 1번 받으면 끝나므로 cmd.c에서 매번 다시 호출) */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  cmd_uart_rx_done(huart);
}

/* 수신 에러(오버런 등)가 나면 HAL이 수신을 멈추므로 다시 시작 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  cmd_uart_error(huart);
}
