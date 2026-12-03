/* nav.c: ⑤ 판단 명령(T 회전, D 이동, G 귀소) + 오도메트리
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */

#include <stdio.h>
#include <stdlib.h>   /* abs */
#include <math.h>     /* cosf, sinf, atan2f, sqrtf (오도메트리) */
#include "nav.h"
#include "console.h"
#include "encoder.h"
#include "imu.h"
#include "speed_ctrl.h"
#include "usart.h"

/* ---- 각도 회전 명령 T ---- */
#define TURN_TOL_DEG       2.0f          /* 목표와 이만큼 가까우면 도착으로 봄 */
#define TURN_KP            0.4f          /* 남은 각도 1°당 속도 0.4 → 남은 각도가 줄수록 느려짐 */
#define TURN_MIN_SPD       6             /* 이보다 느리면 바퀴가 출발을 못 함 */
#define TURN_MAX_SPD       18            /* 너무 빠르면 관성으로 멀리 지나침 */
#define TURN_TIMEOUT_MS    6000          /* 이 시간 안에 못 끝내면 멈춤 (바퀴가 걸렸을 때 대비) */

/* ---- 거리 이동 명령 D ---- */
#define CNT_PER_CM         170.0f        /* 1cm 이동 = 엔코더 약 170카운트 (F 15로 18cm 간 실측: 약 3065카운트) */
#define DRIVE_TOL_CM       0.5f          /* 남은 거리가 이보다 작으면 도착 */
#define DRIVE_KP           1.0f          /* 남은 거리 1cm당 속도 1 → 마지막 20cm부터 서서히 느려짐 */
#define DRIVE_MIN_SPD      6
#define DRIVE_MAX_SPD      20
#define HEAD_KP            0.5f          /* 방향 오차 1°당 좌우 속도 차이 0.5 → 휘면 반대쪽으로 살짝 꺾어 직진 유지 */
#define HEAD_MAX_CORR      5             /* 방향 보정 최대값 (너무 세면 지그재그로 감) */

#define DEG2RAD            0.01745329f   /* π / 180 */

/* ---- 귀소 명령 G ---- */
#define HOME_TOL_CM        5.0f          /* 집까지 이만큼 가까우면 도착 */
#define RAD2DEG            57.2957795f   /* 180 / π */

/* T 명령(각도 회전) 상태 */
static uint8_t  turning = 0;         /* 1: 회전 중 */
static float    turn_target = 0.0f;  /* 도착해야 할 yaw [°] */
static int8_t   turn_dir = 0;        /* 처음 출발 방향: +1 왼쪽, -1 오른쪽 */
static uint32_t turn_t0 = 0;         /* 회전 시작 시각 */

/* D 명령(거리 이동) 상태 */
static uint8_t  driving = 0;         /* 1: 이동 중 */
static int8_t   drive_dir = 0;       /* +1 전진, -1 후진 */
static int32_t  drive_start = 0;     /* 출발할 때 좌우 엔코더 평균 */
static int32_t  drive_goal = 0;      /* 가야 할 카운트 (항상 양수) */
static float    drive_heading = 0.0f;/* 출발할 때 yaw = 유지할 방향 */
static uint32_t drive_t0 = 0;
static uint32_t drive_timeout = 0;   /* 거리에 따라 정해지는 제한 시간 [ms] */

/* 오도메트리: 출발점(집)을 (0,0), 그때 바라본 방향을 0°로 둔 좌표
 * x = 출발 방향으로 간 거리, y = 출발 방향 기준 왼쪽으로 간 거리 [cm] */
static float   pos_x = 0.0f;
static float   pos_y = 0.0f;
static int32_t odom_enc_prev = 0;    /* 지난번에 읽은 좌우 엔코더 평균 */

/* 각 동작의 결과 (귀소가 다음 단계로 넘어갈지 판단할 때 씀): 0 진행/없음, 1 성공, 2 실패 */
static uint8_t turn_result = 0;
static uint8_t drive_result = 0;

/* G 명령(귀소) 상태: 0 꺼짐, 1 목표 방향으로 회전 중, 2 목표로 직진 중, 3 마지막 방향 맞추기
 * 목표 = 집(0,0)이 기본. nav_go_to()로 다른 지점(불 난 자리)도 같은 방법으로 감 */
static uint8_t homing = 0;
static float   goal_x = 0.0f, goal_y = 0.0f;   /* 가려는 지점 [cm] */
static uint8_t goal_is_home = 1;               /* 1이면 도착 후 출발 방향(0°)으로 돌아섬 */
static float   goal_tol = HOME_TOL_CM;         /* 이만큼 가까우면 도착 (중간 경유지는 느슨하게) */
static uint8_t home_tries = 0;
static const char *home_result = "DONE";   /* 마지막 정렬 회전 뒤에 보낼 결과 문구 */

/* 앞에서 쓰는 함수 미리 알림 */
static void turn_start(int angle);
static void drive_start_cmd(int cm);

/* ---------------- T 명령: 자이로로 정확히 n도 돌기 ---------------- */

/* 회전 시작: 목표 yaw = 지금 yaw + angle (왼쪽 +, 오른쪽 -) */
static void turn_start(int angle)
{
  if (!imu_is_ok()) { printf("ERR T: IMU not ready (send I)\r\n"); return; }
  if (angle == 0) { printf("OK T 0\r\n"); return; }
  turn_target = imu_get_yaw() + (float)angle;
  turn_dir = (angle > 0) ? 1 : -1;
  turn_t0 = HAL_GetTick();
  turning = 1;
  turn_result = 0;
  printf("OK T %d\r\n", angle);
}

/* 메인 루프에서 계속 호출: 남은 각도에 비례해서 회전 속도를 정하고, 도착하면 멈춤
 * - 멀리 남았으면 빠르게, 가까워질수록 천천히 → 관성으로 지나치는 걸 줄임
 * - 목표를 지나쳤으면(남은 각도 부호가 바뀜) 되돌아가지 않고 바로 멈춤 → 왔다갔다 떨지 않음 */
static void turn_update(void)
{
  if (!turning) return;

  /* 자이로를 못 읽고 있으면 각도를 믿을 수 없으므로 바로 멈춤
   * (이걸 안 하면 각도가 멈춘 채로 목표에 영영 못 가서, 차가 계속 빙빙 돎) */
  if (HAL_GetTick() - imu_last_ok_tick() > IMU_STALE_MS) {
    set_speed(0, 0);
    turning = 0;
    console_set(console_reply_uart());
    printf("ERR T: IMU read failed (i2c err=%lu) - stopped\r\n", (unsigned long)imu_get_err_count());
    turn_result = 2;
    console_set(&huart2);
    return;
  }

  float err = turn_target - imu_get_yaw();          /* 남은 각도, +면 아직 왼쪽으로 더 돌아야 함 */
  uint8_t passed = (turn_dir > 0) ? (err < 0) : (err > 0);
  uint8_t timeout = (HAL_GetTick() - turn_t0) > TURN_TIMEOUT_MS;

  if (passed || (err < TURN_TOL_DEG && err > -TURN_TOL_DEG) || timeout) {
    set_speed(0, 0);
    turning = 0;
    int y10 = (int)(imu_get_yaw() * 10.0f);
    console_set(console_reply_uart());
    printf("%s T yaw=%s%d.%d deg\r\n", timeout ? "ERR timeout" : "DONE",
           y10 < 0 ? "-" : "", abs(y10) / 10, abs(y10) % 10);
    turn_result = timeout ? 2 : 1;
    console_set(&huart2);
    return;
  }

  float a = (err > 0) ? err : -err;
  int spd = (int)(TURN_KP * a);
  if (spd < TURN_MIN_SPD) spd = TURN_MIN_SPD;
  if (spd > TURN_MAX_SPD) spd = TURN_MAX_SPD;

  if (err > 0) set_speed(-spd,  spd);   /* 왼쪽으로 돌기 */
  else         set_speed( spd, -spd);   /* 오른쪽으로 돌기 */

  console_keepalive();         /* 회전 중에는 명령 타임아웃으로 멈추지 않게 (회전 자체 타임아웃이 있음) */
}

/* ---------------- D 명령: 엔코더로 정확히 n cm 가기 + 자이로로 직진 유지 ---------------- */

/* 좌우 엔코더 평균 = 차 중심이 간 거리 (카운트) */
static int32_t enc_avg(void)
{
  return (encoder_left_total() + encoder_right_total()) / 2;
}

static void drive_start_cmd(int cm)
{
  if (cm == 0) { printf("OK D 0\r\n"); return; }
  drive_dir     = (cm > 0) ? 1 : -1;
  drive_goal    = (int32_t)((cm > 0 ? cm : -cm) * CNT_PER_CM);
  drive_start   = enc_avg();
  drive_heading = imu_get_yaw();                      /* 지금 바라보는 방향을 그대로 유지 */
  drive_t0      = HAL_GetTick();
  /* 제한 시간: 기본 3초 + 1cm당 0.2초 (느린 속도로도 넉넉히 도착할 시간) */
  drive_timeout = 3000 + (uint32_t)(cm > 0 ? cm : -cm) * 200;
  driving = 1;
  drive_result = 0;
  printf("OK D %d\r\n", cm);
}

/* 메인 루프에서 계속 호출
 * 1) 남은 거리 = 목표 카운트 - 지금까지 간 카운트
 * 2) 속도 = 남은 거리에 비례 (가까워지면 느리게) → 정확히 멈춤
 * 3) 방향 보정: 출발 때 yaw와 지금 yaw 차이만큼 좌우 속도를 다르게 → 똑바로 감 */
static void drive_update(void)
{
  if (!driving) return;

  int32_t traveled = drive_dir * (enc_avg() - drive_start);   /* 가려는 방향으로 간 카운트 */
  int32_t remain   = drive_goal - traveled;
  float   remain_cm = remain / CNT_PER_CM;
  uint8_t timeout  = (HAL_GetTick() - drive_t0) > drive_timeout;

  if (remain_cm < DRIVE_TOL_CM || timeout) {   /* 도착 (지나친 경우 remain이 음수라 여기 포함) */
    set_speed(0, 0);
    driving = 0;
    int d10 = (int)(traveled * 10 / CNT_PER_CM);
    int y10 = (int)(imu_get_yaw() * 10.0f);
    console_set(console_reply_uart());
    printf("%s D moved=%d.%d cm yaw=%s%d.%d deg\r\n", timeout ? "ERR timeout" : "DONE",
           d10 / 10, abs(d10 % 10), y10 < 0 ? "-" : "", abs(y10) / 10, abs(y10) % 10);
    drive_result = timeout ? 2 : 1;
    console_set(&huart2);
    return;
  }

  int base = (int)(DRIVE_KP * remain_cm);
  if (base < DRIVE_MIN_SPD) base = DRIVE_MIN_SPD;
  if (base > DRIVE_MAX_SPD) base = DRIVE_MAX_SPD;

  /* 방향 보정: yaw가 줄었다(오른쪽으로 휨) → herr > 0 → 오른쪽 바퀴를 빠르게, 왼쪽을 느리게 → 왼쪽으로 돌아옴
   * 차가 도는 방향은 (오른쪽 속도 - 왼쪽 속도)로 정해지므로 전진/후진 모두 같은 식 */
  int corr = 0;
  if (imu_is_ok() && (HAL_GetTick() - imu_last_ok_tick()) <= IMU_STALE_MS) {
    float herr = drive_heading - imu_get_yaw();
    corr = (int)(HEAD_KP * herr);
    if (corr >  HEAD_MAX_CORR) corr =  HEAD_MAX_CORR;
    if (corr < -HEAD_MAX_CORR) corr = -HEAD_MAX_CORR;
  }

  set_speed(drive_dir * base - corr, drive_dir * base + corr);
  console_keepalive();      /* 이동 중에는 명령 타임아웃으로 멈추지 않게 (자체 제한 시간 있음) */
}

/* ---------------- 오도메트리: 엔코더 거리 + 자이로 방향으로 현재 위치 계산 ---------------- */

/* 지금 자리를 집(원점)으로 정함: 위치 0, 방향 0 */
static void odom_reset(void)
{
  pos_x = 0.0f;
  pos_y = 0.0f;
  imu_reset_yaw();
  odom_enc_prev = enc_avg();
}

/* 메인 루프에서 계속 호출
 * 짧은 시간 동안 간 거리 d와 지금 방향 θ로 위치를 조금씩 더함
 *   x += d·cosθ,  y += d·sinθ
 * 아주 짧은 직선 조각들을 이어 붙이는 방식이라, 어떤 길로 돌아다녀도 지금 위치가 나옴
 * (제자리 회전은 좌우 엔코더가 반대로 움직여 평균 변화가 0 → 위치는 그대로, 방향만 바뀜) */
static void odom_update(void)
{
  int32_t now = enc_avg();
  int32_t d = now - odom_enc_prev;
  if (d == 0) return;
  odom_enc_prev = now;

  float d_cm = (float)d / CNT_PER_CM;
  float th = imu_get_yaw() * DEG2RAD;
  pos_x += d_cm * cosf(th);
  pos_y += d_cm * sinf(th);
}

/* ---------------- G 명령: 집(O로 정한 자리)으로 돌아가기 ---------------- */

/* 귀소 끝: 결과를 명령 보낸 쪽으로 알림 */
static void home_finish(const char *result)
{
  homing = 0;
  set_speed(0, 0);
  UART_HandleTypeDef *prev_out = console_get();
  console_set(console_reply_uart());
  printf("%s G pos x=%d y=%d cm (goal x=%d y=%d, dist %d cm) yaw=%d deg\r\n", result,
         (int)pos_x, (int)pos_y, (int)goal_x, (int)goal_y, (int)nav_goal_dist(), (int)imu_get_yaw());
  console_set(prev_out);
}

/* 집에 도착한 뒤 마지막 단계: 출발할 때 바라보던 방향(yaw 0°)으로 돌아서기
 * → 급수대 앞에서 항상 같은 방향을 보고 서 있게 됨 (카메라 도킹·물 보충 정렬에 필요) */
static void home_face_start(const char *result)
{
  home_result = result;
  float angle = 0.0f - imu_get_yaw();
  while (angle >  180.0f) angle -= 360.0f;
  while (angle < -180.0f) angle += 360.0f;

  if (angle > 3.0f || angle < -3.0f) {
    UART_HandleTypeDef *prev_out = console_get();
    console_set(console_reply_uart());
    printf("G face home direction: turn %d deg\r\n", (int)angle);
    turn_start((int)(angle > 0 ? angle + 0.5f : angle - 0.5f));
    console_set(prev_out);
    homing = 3;
  } else {
    home_finish(result);
  }
}

/* 한 구간 시작: 지금 위치에서 집 방향을 계산해 그쪽으로 회전
 * - 집 방향 = atan2(-y, -x)  (지금 위치에서 원점을 가리키는 방향)
 * - 돌 각도 = 집 방향 - 지금 yaw 를 -180~180으로 맞춤 → 더 짧은 쪽으로 돎
 * 직진이 끝나면 다시 이 함수를 불러서 남은 오차를 한 번 더 조준 (최대 HOME_MAX_TRIES번) */
static void home_leg(void)
{
  float dist = nav_goal_dist();
  if (dist < goal_tol || home_tries >= HOME_MAX_TRIES) {
    const char *r = (dist < goal_tol) ? "DONE" : "DONE (best effort)";
    if (goal_is_home) home_face_start(r);   /* 집이면 출발 방향으로 돌아서기 */
    else              home_finish(r);       /* 다른 지점이면 그대로 끝 (도착 뒤 둘러보기는 mission이 함) */
    return;
  }
  if (!imu_is_ok())                     { home_finish("ERR IMU not ready");  return; }
  home_tries++;

  float target = atan2f(goal_y - pos_y, goal_x - pos_x) * RAD2DEG;   /* 지금 위치에서 목표를 가리키는 방향 */
  float angle  = target - imu_get_yaw();
  while (angle >  180.0f) angle -= 360.0f;
  while (angle < -180.0f) angle += 360.0f;

  UART_HandleTypeDef *prev_out = console_get();   /* 명령 처리 중에 불릴 수도 있어서 원래 출력 대상을 기억 */
  console_set(console_reply_uart());
  printf("G leg %d: turn %d deg, then %d cm\r\n", home_tries, (int)angle, (int)(dist + 0.5f));
  if (angle > 3.0f || angle < -3.0f) {
    turn_start((int)(angle > 0 ? angle + 0.5f : angle - 0.5f));   /* 반올림 */
  } else {
    turn_result = 1;               /* 이미 거의 집 쪽을 보고 있으면 회전 생략 */
  }
  console_set(prev_out);
  homing = 1;
}

/* 메인 루프에서 계속 호출: 회전이 끝나면 직진 시작, 직진이 끝나면 다음 구간 */
static void homing_update(void)
{
  if (!homing) return;

  if (homing == 1 && !turning) {
    if (turn_result == 2) { home_finish("ERR (turn failed)"); return; }
    float dist = nav_goal_dist();                        /* 회전 중 위치는 거의 안 변하지만 다시 계산 */
    int cm = (int)(dist + 0.5f);
    if (cm > DRIVE_MAX_CM) cm = DRIVE_MAX_CM;
    console_set(console_reply_uart());
    drive_start_cmd(cm);
    console_set(&huart2);
    homing = 2;
  }
  else if (homing == 2 && !driving) {
    if (drive_result == 2) { home_finish("ERR (drive failed)"); return; }
    home_leg();                    /* 남은 오차가 있으면 다시 조준해서 한 번 더 */
  }
  else if (homing == 3 && !turning) {
    home_finish(turn_result == 2 ? "ERR (final turn failed)" : home_result);
  }
}

/* ---------------- 다른 파일에서 부르는 함수 ---------------- */

void nav_turn(int angle) { turn_start(angle); }
void nav_drive(int cm)   { drive_start_cmd(cm); }
void nav_set_home(void)  { odom_reset(); }
void nav_go_home(void)   { goal_x = 0.0f; goal_y = 0.0f; goal_is_home = 1; goal_tol = HOME_TOL_CM; home_tries = 0; home_leg(); }
void nav_go_to(float x, float y) { nav_go_to_tol(x, y, HOME_TOL_CM); }
void nav_go_to_tol(float x, float y, float tol_cm)
{
  goal_x = x; goal_y = y; goal_is_home = 0; goal_tol = tol_cm; home_tries = 0; home_leg();
}
void nav_get_pos(float *x, float *y) { *x = pos_x; *y = pos_y; }
float nav_goal_dist(void)
{
  float dx = goal_x - pos_x, dy = goal_y - pos_y;
  return sqrtf(dx * dx + dy * dy);
}
void nav_cancel(void)    { turning = 0; driving = 0; homing = 0; }
uint8_t nav_busy(void)   { return turning || driving || homing; }

void nav_update(void)
{
  turn_update();           /* T 명령 회전 중이면 속도 조절·도착 판단 */
  drive_update();          /* D 명령 이동 중이면 속도·방향 조절, 도착 판단 */
  odom_update();           /* 엔코더 + 자이로로 현재 위치 (x, y) 갱신 */
  homing_update();         /* G 귀소 중이면 다음 단계로 진행 */
}

/* 위치 한 줄 출력 (? 명령) */
void nav_print_status(void)
{
  /* 집까지 거리와 집이 있는 방향 (G 명령이 쓸 값) */
  float home_dist = sqrtf(pos_x * pos_x + pos_y * pos_y);
  float home_dir  = atan2f(-pos_y, -pos_x) * RAD2DEG;
  printf("pos x=%d y=%d cm | home %d cm, direction %d deg\r\n",
         (int)pos_x, (int)pos_y, (int)home_dist, (int)home_dir);
}
