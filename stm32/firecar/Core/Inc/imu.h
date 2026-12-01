/* imu.h: ④ 자이로 (MPU6500, I2C1)
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */
#ifndef IMU_H
#define IMU_H

#include "main.h"

#define IMU_STALE_MS       50            /* 자이로를 이 시간 넘게 못 읽으면 "각도 못 믿음" → 회전 중이면 즉시 정지 */

void     i2c_scan(void);                     /* I2C 주소 1~127에 누가 있는지 출력 */
void     imu_init(void);                     /* 센서 설정 + 영점 잡기 (약 1초, 차를 건드리지 않기) */
void     imu_update(uint8_t wheels_still);   /* 메인 루프에서 계속: 5ms마다 yaw 적분 */
uint8_t  imu_is_ok(void);
float    imu_get_yaw(void);                  /* 누적 회전 각도 [°], 왼쪽 + */
void     imu_reset_yaw(void);                /* 지금 방향을 0°로 */
uint32_t imu_last_ok_tick(void);             /* 마지막으로 읽기에 성공한 시각 [ms] */
uint32_t imu_get_err_count(void);
void     imu_reset_counters(void);           /* I2C 실패·복구 횟수 0으로 */
void     imu_print_status(void);             /* ? 명령의 imu 줄 */

#endif /* IMU_H */
