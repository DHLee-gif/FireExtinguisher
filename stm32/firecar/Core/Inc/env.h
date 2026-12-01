/* env.h: 화재 확인용 환경 센서 — 온습도 DHT11(A5 = PC0) + 일산화탄소 MQ-7(A4 = PC1, ADC1_IN11)
 * 카메라가 "저쪽에 불"을 찾으면, 가까이 갔을 때 온도·CO가 올랐는지로 진짜 불인지 확인하는 용도 */
#ifndef ENV_H
#define ENV_H

#include "main.h"

void     env_init(void);                 /* TIM7(1us 시계) 시작, ADC 샘플링 시간 설정 */
void     env_update(uint8_t still);      /* 메인 루프에서 계속: CO는 2초마다, DHT11은 2초마다 + 차가 멈춰 있을 때만 */

uint8_t  env_has_temp(void);             /* DHT11을 한 번이라도 읽었는지 */
int      env_temp_c(void);               /* 마지막 온도 [°C] */
int      env_humidity(void);             /* 마지막 습도 [%] */
uint32_t env_temp_age_ms(void);          /* 마지막 온도를 읽은 지 몇 ms */
uint8_t  env_has_co(void);
uint16_t env_co_raw(void);               /* MQ-7 ADC 값 0~4095 (높을수록 CO 많음) */
void     env_print_status(void);         /* ? 명령의 env 줄 */

#endif /* ENV_H */
