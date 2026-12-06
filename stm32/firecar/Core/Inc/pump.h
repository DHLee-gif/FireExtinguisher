/* pump.h: 물 펌프(MOSFET 모듈, PB3) + 수위 센서(XKC-Y26, PC2)
 * 펌프는 켜기/끄기만 하면 되므로 PWM 없이 GPIO 출력으로 제어 */
#ifndef PUMP_H
#define PUMP_H

#include "main.h"

#define PUMP_MAX_MS        10000         /* 한 번에 최대 10초 (안전 제한) */

void     pump_init(void);                /* 시작할 때: 펌프 끔, 수위 첫 값 읽기 */
void     pump_update(void);              /* 메인 루프에서 계속: 수위 디바운스, 시간 다 되면 끔 */
int      pump_spray(uint32_t ms);        /* ms 동안 뿌리기. 0 성공, -1 물 없음 */
void     pump_stop(void);                /* 바로 끔 */
uint8_t  pump_is_on(void);
void     pump_refill(void);              /* C: 물을 가득 채웠음 (남은 분사 시간 초기화) */
uint8_t  pump_has_water(void);           /* 수위 센서가 물을 감지하고 있는지 (디바운스된 값) */
uint32_t pump_total_ms(void);            /* 지금까지 뿌린 시간 합 (물 사용량 추정용) */
uint32_t pump_water_left_ms(void);       /* 남은 분사 시간 [ms] (물 잔량) */
uint32_t pump_water_capacity_ms(void);   /* 가득 찼을 때 분사 시간 [ms] */
void     pump_print_status(void);        /* ? 명령의 water/pump 줄 */

#endif /* PUMP_H */
