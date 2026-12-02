/* imu.c: ④ 자이로 (I2C1) — 칩 2종 지원, 아래 IMU_CHIP 스위치로 선택
 *   LSM6DS3TR-C : NUCODE NU-IMU-LSM6DS3TR 모듈 (ST 정품 칩, 지금 사용)
 *   MPU6050/6500: GY-521 계열 모듈 (예전에 쓰던 것)
 * 칩마다 다른 건 "주소·레지스터 번호·값 크기"뿐이고, 영점 잡기·각도 누적·I2C 복구는 공통 */

#include <stdio.h>
#include <stdlib.h>   /* abs */
#include "imu.h"
#include "i2c.h"

/* ---- I2C 센서 (I2C1: D15=SCL/PB8, D14=SDA/PB9) ----
 * HAL 함수에는 7비트 주소를 왼쪽으로 1칸 민 값(<<1)을 넘겨야 함 */

/* ======== 칩 선택 스위치 ======== */
#define IMU_CHIP_MPU6500   1
#define IMU_CHIP_LSM6DS3   2
#define IMU_CHIP           IMU_CHIP_LSM6DS3   /* 예전 GY-521 모듈로 돌아가려면 IMU_CHIP_MPU6500 */

/* 회전 방향 부호: T 90(왼쪽 90°)을 줬는데 차가 오른쪽으로 돌거나 멈추지 않으면 -1로 바꿈
 * (칩을 뒤집어 달면 Z축 방향이 반대가 됨) */
#define IMU_Z_SIGN         (+1)

#if IMU_CHIP == IMU_CHIP_LSM6DS3
/* LSM6DS3TR-C: SDO(SA0) 핀에 따라 주소가 0x6A 또는 0x6B → 시작할 때 둘 다 물어봐서 대답한 쪽 사용 */
#define IMU_ADDR_A         (0x6A << 1)
#define IMU_ADDR_B         (0x6B << 1)
#define IMU_WHO_AM_I       0x0F          /* 칩 확인용, LSM6DS3TR-C는 0x6A를 돌려줌 */
#define IMU_WHO_EXPECT     0x6A
#define LSM_CTRL2_G        0x11          /* 자이로: 측정 속도(ODR) + 측정 범위를 한 번에 설정 */
#define LSM_CTRL3_C        0x12          /* 공통 설정: 리셋, 여러 바이트 연속 읽기, 값 묶어 갱신(BDU) */
#define LSM_OUTZ_L_G       0x26          /* 자이로 Z축 값 (하위 바이트, 다음 주소가 상위) */
#define GYRO_LSB_PER_DPS   57.14f        /* ±500°/s 범위일 때 1°/s = 1 / 0.0175 = 57.14 (데이터시트 17.5 mdps/LSB) */
#define IMU_NAME           "LSM6DS3TR-C"
#else
#define IMU_ADDR_A         (0x68 << 1)   /* MPU6050 (AD0 핀 비움 = 0x68) */
#define IMU_ADDR_B         (0x69 << 1)   /* AD0 핀을 3.3V에 연결한 경우 */
#define IMU_WHO_AM_I       0x75          /* 칩 확인용, 정품 MPU6050은 0x68 (호환칩 MPU6500은 0x70) */
#define IMU_WHO_EXPECT     0x68
#define MPU_PWR_MGMT_1     0x6B          /* 전원 켜면 잠든 상태 → 여기에 써서 깨움 */
#define MPU_CONFIG         0x1A          /* 디지털 저역통과필터(떨림 줄이기) */
#define MPU_GYRO_CONFIG    0x1B          /* 자이로 측정 범위 */
#define MPU_GYRO_ZOUT_H    0x47          /* 자이로 Z축 값 (상위 바이트, 다음 주소가 하위) */
#define GYRO_LSB_PER_DPS   65.5f         /* ±500°/s 범위일 때 1°/s = 65.5 */
#define IMU_NAME           "MPU6050/6500"
#endif
#define IMU_PERIOD_MS      5             /* 자이로 읽는 주기 */
#define GYRO_CAL_SAMPLES   200           /* 시작할 때 영점 잡기용 샘플 수 (5ms × 200 = 1초) */
#define IMU_RECOVER_MS     200           /* I2C 복구 시도 간격 */

/* 자동 영점 보정: 바퀴가 멈춰 있고 회전이 이 값보다 작으면 "가만히 있는 중"으로 보고
 * 영점을 아주 조금씩(GYRO_BIAS_ALPHA 비율만큼) 지금 값 쪽으로 옮김 */
#define GYRO_STILL_DPS     3.0f
#define GYRO_BIAS_ALPHA    0.002f        /* 5ms마다 0.2%씩 → 약 2.5초에 걸쳐 따라감 */

/* 오래 멈춰 있을 때(바퀴가 STILL_LONG_MS 이상 완전히 정지)의 강한 보정
 * 바퀴가 안 도는데 차가 스스로 돌 수는 없으므로, 큰 오차(최대 STILL_LONG_DPS)도 영점 오차로 보고 빠르게 따라감
 * 이때는 각도도 더하지 않음(정지 중 각도 고정) → 영점이 틀어져 있어도 가만히 있는 동안 각도가 안 흘러감 */
#define STILL_LONG_MS      1000
#define STILL_LONG_DPS     20.0f
#define GYRO_BIAS_ALPHA_LONG 0.01f       /* 5ms마다 1%씩 → 약 0.5초에 따라감 */

/* 시작할 때 영점 잡기 검사: 1초 동안 값의 (최대-최소)가 이보다 크면 "움직였다"고 보고 다시 잡음 */
#define GYRO_CAL_MAX_SPREAD ((int)(1.5f * GYRO_LSB_PER_DPS))   /* 1.5°/s를 칩의 값 크기로 환산 */
#define GYRO_CAL_RETRY      5

/* IMU 상태 */
static uint16_t imu_addr = IMU_ADDR_A; /* 실제로 대답한 주소 (<<1 된 값) */
static uint8_t  imu_ok = 0;          /* 1: 자이로 초기화 성공 */
static float    gyro_bias_z = 0.0f;  /* 가만히 있을 때의 자이로 Z 값 (영점) */
static float    gyro_rate_z = 0.0f;  /* 현재 회전 속도 [°/s], 위에서 봤을 때 반시계(왼쪽)가 + */
static float    yaw_deg = 0.0f;      /* 누적 회전 각도 [°] */
static uint32_t imu_t_prev = 0;      /* 마지막으로 자이로를 읽은 시각 [ms] */
static uint32_t imu_last_ok = 0;     /* 마지막으로 읽기에 성공한 시각 [ms] */
static uint32_t still_since = 0;     /* 바퀴가 완전히 멈춘 시각 (0이면 움직이는 중) */
static uint32_t imu_err_count = 0;   /* 읽기 실패 횟수 (모터 잡음 등으로 I2C가 깨진 횟수) */
static uint32_t imu_recover_count = 0; /* I2C 버스 복구를 한 횟수 */
static uint32_t imu_recover_tick = 0;  /* 마지막 복구 시도 시각 */

/* I2C 주소 1~127에 하나씩 "있어요?" 하고 물어봐서 대답한 주소를 출력
 * 0x6A/0x6B = LSM6DS3TR-C, 0x68 = MPU6050/6500, 0x2C·0x0D·0x1E = 나침반 */
void i2c_scan(void)
{
  int found = 0;
  printf("I2C scan:");
  for (uint16_t addr = 1; addr < 128; addr++) {
    if (HAL_I2C_IsDeviceReady(&hi2c1, addr << 1, 1, 2) == HAL_OK) {
      printf(" 0x%02X", addr);
      found++;
    }
  }
  printf(found ? "\r\n" : " none (check wiring)\r\n");
}

/* 레지스터 1개 쓰기 */
static HAL_StatusTypeDef imu_write(uint8_t reg, uint8_t val)
{
  return HAL_I2C_Mem_Write(&hi2c1, imu_addr, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 10);
}

/* 자이로 Z축 원시값 읽기 (16비트, 부호 있음) */
static HAL_StatusTypeDef imu_read_gz(int16_t *gz)
{
  uint8_t b[2];
#if IMU_CHIP == IMU_CHIP_LSM6DS3
  HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, imu_addr, LSM_OUTZ_L_G, I2C_MEMADD_SIZE_8BIT, b, 2, 10);
  if (st == HAL_OK) *gz = (int16_t)(IMU_Z_SIGN * (int16_t)((b[1] << 8) | b[0]));   /* ST 칩은 하위 바이트가 먼저 */
#else
  HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, imu_addr, MPU_GYRO_ZOUT_H, I2C_MEMADD_SIZE_8BIT, b, 2, 10);
  if (st == HAL_OK) *gz = (int16_t)(IMU_Z_SIGN * (int16_t)((b[0] << 8) | b[1]));   /* MPU는 상위 바이트가 먼저 */
#endif
  return st;
}

/* 자이로 켜기 + 측정 속도·범위 설정 (복구 후에도 다시 부름) */
static void imu_chip_config(void)
{
#if IMU_CHIP == IMU_CHIP_LSM6DS3
  imu_write(LSM_CTRL3_C, 0x01);      /* 소프트웨어 리셋: 이전 설정을 지우고 기본값으로 */
  HAL_Delay(20);
  imu_write(LSM_CTRL3_C, 0x44);      /* BDU=1: 상위·하위 바이트를 읽는 도중에 값이 바뀌지 않게 묶음
                                        IF_INC=1: 2바이트를 한 번에 연속으로 읽을 수 있게 */
  imu_write(LSM_CTRL2_G, 0x54);      /* 0101 01 00 → 208Hz로 측정(5ms 읽기 주기와 맞춤), ±500°/s 범위
                                        (전원만 켜면 자이로가 꺼진 상태라, 이 값을 써야 측정 시작) */
  HAL_Delay(100);                    /* 자이로가 켜지고 값이 안정될 때까지 */
#else
  imu_write(MPU_PWR_MGMT_1, 0x01);   /* 잠 깨우기 + 자이로 X축 클럭을 기준으로 사용(더 안정적) */
  HAL_Delay(100);
  imu_write(MPU_CONFIG, 0x03);       /* 저역통과필터 약 44Hz: 모터 진동 같은 빠른 떨림을 걸러냄 */
  imu_write(MPU_GYRO_CONFIG, 0x08);  /* ±500°/s 범위: 제자리 회전도 넘치지 않을 만큼 넉넉함 */
  HAL_Delay(50);
#endif
}

/* I2C 버스 복구
 * 모터 잡음 때문에 통신 도중 신호가 깨지면, 센서가 SDA를 LOW로 붙잡은 채 멈추거나
 * STM32 I2C가 "바쁨(BUSY)" 상태에 갇혀서 그 뒤 읽기가 전부 실패함.
 * → I2C를 끄고, SCL을 손으로 9번 흔들어 센서가 하던 전송을 끝내게 한 뒤, STOP 신호를 만들고, I2C를 리셋·재시작 */
static void i2c_bus_recover(void)
{
  GPIO_InitTypeDef g = {0};

  HAL_I2C_DeInit(&hi2c1);                       /* I2C 끄기 (핀도 해제) */

  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
  g.Pin   = GPIO_PIN_8 | GPIO_PIN_9;            /* PB8 = SCL, PB9 = SDA 를 일반 출력(오픈 드레인)으로 */
  g.Mode  = GPIO_MODE_OUTPUT_OD;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &g);

  for (int i = 0; i < 9; i++) {                 /* SCL 클럭 9번 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET); HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);   HAL_Delay(1);
  }
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET); HAL_Delay(1);   /* STOP: SCL이 HIGH일 때 SDA LOW→HIGH */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);   HAL_Delay(1);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);   HAL_Delay(1);

  __HAL_RCC_I2C1_FORCE_RESET();                 /* I2C 하드웨어 자체를 리셋 → 갇힌 BUSY 해제 */
  __HAL_RCC_I2C1_RELEASE_RESET();
  MX_I2C1_Init();                               /* CubeMX 설정 그대로 다시 켜기 (핀도 다시 I2C로) */
  imu_recover_count++;
}

/* 칩을 찾아 설정한 뒤, 1초 동안 가만히 있을 때 값을 평균 내서 영점 잡기
 * → 이 1초 동안 차를 건드리면 영점이 틀어져서 가만히 있어도 각도가 흘러감 */
void imu_init(void)
{
  uint8_t who = 0;
  imu_ok = 0;

  /* 가능한 주소 두 개에 차례로 물어봐서 대답한 주소를 씀 */
  imu_addr = IMU_ADDR_A;
  if (HAL_I2C_Mem_Read(&hi2c1, imu_addr, IMU_WHO_AM_I, I2C_MEMADD_SIZE_8BIT, &who, 1, 10) != HAL_OK) {
    imu_addr = IMU_ADDR_B;
    if (HAL_I2C_Mem_Read(&hi2c1, imu_addr, IMU_WHO_AM_I, I2C_MEMADD_SIZE_8BIT, &who, 1, 10) != HAL_OK) {
      printf("IMU: no " IMU_NAME " at 0x%02X/0x%02X (check SCL=D15, SDA=D14, 3.3V, GND, IMU_CHIP in imu.c)\r\n",
             IMU_ADDR_A >> 1, IMU_ADDR_B >> 1);
      return;
    }
  }
  printf("IMU: " IMU_NAME " at 0x%02X, WHO_AM_I = 0x%02X %s\r\n", imu_addr >> 1, who,
         (who == IMU_WHO_EXPECT) ? "(OK)" : "(unexpected value: clone chip? continuing)");

  imu_chip_config();

  /* 1초 동안 평균을 내되, 그동안 값이 크게 흔들렸으면(=차가 움직였으면) 다시 잡음 */
  for (int tryno = 1; tryno <= GYRO_CAL_RETRY; tryno++) {
    printf("IMU: calibrating, keep the car still... (%d/%d)\r\n", tryno, GYRO_CAL_RETRY);
    int32_t sum = 0;
    int16_t gz, gmin = 32767, gmax = -32768;
    for (int i = 0; i < GYRO_CAL_SAMPLES; i++) {
      if (imu_read_gz(&gz) != HAL_OK) { printf("IMU: read error\r\n"); return; }
      sum += gz;
      if (gz < gmin) gmin = gz;
      if (gz > gmax) gmax = gz;
      HAL_Delay(IMU_PERIOD_MS);
    }
    gyro_bias_z = (float)sum / GYRO_CAL_SAMPLES;
    if (gmax - gmin <= GYRO_CAL_MAX_SPREAD) break;      /* 충분히 가만히 있었음 → 확정 */
    printf("IMU: moved during calibration (spread=%d), retrying\r\n", gmax - gmin);
    if (tryno == GYRO_CAL_RETRY) printf("IMU: WARNING still moving, using last value (send I later)\r\n");
  }
  yaw_deg = 0.0f;
  imu_t_prev = HAL_GetTick();
  imu_last_ok = imu_t_prev;
  imu_ok = 1;
  printf("IMU: ready (bias=%d raw)\r\n", (int)gyro_bias_z);
}

/* 메인 루프에서 계속 호출: 5ms마다 자이로를 읽어 회전 속도 × 지난 시간을 각도에 더함
 * 각도 = Σ(각속도 × 시간). 지난 시간(dt)을 실제로 재서 곱하므로, 출력 때문에 주기가 조금 밀려도 맞게 쌓임
 * wheels_still: 바퀴가 완전히 멈춰 있는지 (명령 0 + 엔코더 변화 0 + 회전·이동·귀소 중 아님) → app.c가 계산해서 넘김 */
void imu_update(uint8_t wheels_still)
{
  if (!imu_ok) return;
  uint32_t now = HAL_GetTick();
  if (now - imu_t_prev < IMU_PERIOD_MS) return;

  int16_t gz;
  if (imu_read_gz(&gz) != HAL_OK) {
    /* 읽기 실패: 각도를 더하지 않고, 실패가 계속되면 버스 복구 시도 */
    imu_err_count++;
    if (now - imu_last_ok > IMU_STALE_MS && now - imu_recover_tick > IMU_RECOVER_MS) {
      imu_recover_tick = now;
      i2c_bus_recover();
      imu_chip_config();
    }
    return;
  }

  float dt = (now - imu_t_prev) / 1000.0f;
  imu_t_prev = now;
  imu_last_ok = now;
  /* 실패로 한참 못 읽다가 다시 읽힌 경우, 그 사이 회전은 알 수 없으므로 더하지 않음
   * (지금 속도 × 긴 시간을 더하면 엉뚱한 값이 됨) */
  if (dt > (IMU_STALE_MS / 1000.0f)) return;

  gyro_rate_z = ((float)gz - gyro_bias_z) / GYRO_LSB_PER_DPS;

  if (!wheels_still)        still_since = 0;
  else if (still_since == 0) still_since = now;
  uint8_t still_long = wheels_still && (now - still_since >= STILL_LONG_MS);
  float   a = (gyro_rate_z < 0) ? -gyro_rate_z : gyro_rate_z;

  if (still_long && a < STILL_LONG_DPS) {
    /* 1초 넘게 바퀴가 멈춰 있음 → 남은 회전값은 영점 오차
     * 각도는 더하지 않고(고정), 영점을 빠르게 지금 값 쪽으로 옮김 */
    gyro_bias_z += GYRO_BIAS_ALPHA_LONG * ((float)gz - gyro_bias_z);
    return;
  }

  yaw_deg += gyro_rate_z * dt;

  /* 막 멈춘 직후(1초 안)에는 작은 오차만 천천히 보정 (기존 방식) */
  if (wheels_still && a < GYRO_STILL_DPS) {
    gyro_bias_z += GYRO_BIAS_ALPHA * ((float)gz - gyro_bias_z);
  }
}

uint8_t  imu_is_ok(void)          { return imu_ok; }
float    imu_get_yaw(void)        { return yaw_deg; }
void     imu_reset_yaw(void)      { yaw_deg = 0.0f; }
uint32_t imu_last_ok_tick(void)   { return imu_last_ok; }
uint32_t imu_get_err_count(void)  { return imu_err_count; }
void     imu_reset_counters(void) { imu_err_count = 0; imu_recover_count = 0; }

/* imu 상태 한 줄 출력 (? 명령) */
void imu_print_status(void)
{
  /* 실수 printf는 기본 설정에서 안 나오므로 0.1° 단위 정수로 출력 */
  int yaw10  = (int)(yaw_deg * 10.0f);
  int rate10 = (int)(gyro_rate_z * 10.0f);
  printf("imu %s | yaw=%s%d.%d deg | gz=%s%d.%d deg/s | i2c err=%lu recover=%lu last_ok=%lums ago\r\n",
         imu_ok ? "OK" : "NONE",
         yaw10 < 0 ? "-" : "", abs(yaw10) / 10, abs(yaw10) % 10,
         rate10 < 0 ? "-" : "", abs(rate10) / 10, abs(rate10) % 10,
         (unsigned long)imu_err_count, (unsigned long)imu_recover_count,
         (unsigned long)(HAL_GetTick() - imu_last_ok));
}
