/* mission.c: ⑥ 자율 화재 진압 (M 명령)
 *
 * 역할 나누기: Pi = 눈(카메라 불 위치, LiDAR 거리), STM32 = 판단 + 몸(이 파일이 판단)
 * 이 파일은 "지금 무슨 단계인지(상태)"만 기억하고, 실제 회전·이동은 nav.c(T, D, G)에 맡김
 *
 *   LOOK     멈춘 채로 잠깐 정면 카메라로 불 찾기 (회전한 뒤마다 = 새 방향을 한 번 봄)
 *   EXPLORE  앞으로 최대 1.5m (앞이 막히거나 다 가면 TURN). 가는 도중 정면에 불이 보이면 바로 AIM
 *   TURN     제자리 둘러보기 없이 LiDAR만 보고 갈 방향을 골라 한 번만 회전 (앞이 제일 좋으면 그대로 직진)
 *            점수 = 뚫린 거리 - (최근에 지나간 곳 쪽이면 감점) - (바로 뒤면 감점)
 *            → 왔던 길로 되돌아가지 않고 새 공간으로 나감 (복도에서 왔다갔다 방지)
 *   AIM      화면에서 불이 가운데 오도록 회전 (화면 왼쪽에 있으면 왼쪽으로)
 *   APPROACH 조금씩 다가가기 (한 번 갈 때마다 다시 AIM) → 도착하면 멈춤
 *            도착 판단 1순위 = 카메라: 화면 속 불이 FIRE_CLOSE_SIZE만큼 커지면 (태블릿이 낮아 LiDAR가 못 봐도 됨)
 *            2순위 = LiDAR: 앞이 SPRAY_DIST_MM 안 (받침대·상자가 LiDAR 높이에 있을 때)
 *   CONFIRM  가까이서 카메라가 FIRE라고 확실히 말하는지 확인 (SUSPECT만 나오면 오탐으로 보고 떠남)
 *   SPRAY    노즐이 불을 향하도록 몸을 돌림(NOZZLE_TURN_DEG) → 펌프로 물 뿌리기 → 다시 카메라가 불을 보게 되돌림
 *            (노즐이 차 뒤쪽에 있어서 거북선처럼 몸을 돌려 쏨)
 *   CHECK    뿌린 뒤 아직 불이 보이면 다시 조준해서 또 뿌리기, 안 보이면 진압 완료 → 집으로
 *   GOTO     집이나 불 난 자리로 이동 (G 명령도 이걸 씀)
 *            빵 부스러기: 돌아다니며 방향을 바꾼 지점을 기록 → 집에 갈 때는 거꾸로, 불로 갈 때는 순서대로 따라감
 *            (지나온 길이라 뚫려 있음. 집이 벽 너머에 있어도 왔던 복도로 돌아 나감)
 *            그래도 막히면 목표 쪽에 가까운 뚫린 방향으로 비켜 가고, 목표 쪽이 뚫릴 때까지 조금 더 간 뒤 다시 계산
 *   REFILL   집(급수대)에서 물이 채워질 때까지 기다리기 → 불 난 자리로 돌아감
 *   FACE     불 난 자리에 도착하면 물 뿌릴 때 바라보던 방향으로 돌아서기 → AIM
 *   PAUSE    Pi 연결이 끊기면 멈춰서 기다리기 (다시 연결되면 이어서)
 *
 * 안전: 전진 중 앞이 GUARD_MM보다 가까우면 무조건 정지 (자율주행이 아니어도) */
#include <stdio.h>
#include <stdlib.h>   /* rand, srand, abs */
#include <stdarg.h>
#include <math.h>     /* sqrtf */
#include "mission.h"
#include "console.h"
#include "encoder.h"
#include "env.h"
#include "imu.h"
#include "nav.h"
#include "pi_link.h"
#include "pump.h"
#include "speed_ctrl.h"
#include "usart.h"

/* ---- 거리 [mm] (LiDAR) ---- */
#define GUARD_MM           200    /* 전진 중 이보다 가까우면 무조건 정지 (수동 F·D 포함) */
#define AVOID_MM           300    /* 돌아다닐 때 앞이 이보다 가까우면 방향 바꾸기 */
#define SPRAY_DIST_MM      300    /* 불(받침대)까지 이 거리에서 멈춰 뿌림 → 실제 물 사거리를 재서 맞추기 */

/* ---- 돌아다니기 ---- */
#define EXPLORE_LEG_CM     150    /* 한 방향으로 최대 이만큼 가면 새 방향 고르기 (넓은 곳에서도 골고루) */
#define UNKNOWN_STEP_CM    30     /* 앞 거리를 모를 때는 조금씩만 */
#define OPEN_MM            600    /* 이보다 멀리 뚫린 구역만 "갈 수 있는 방향" 후보 */
#define TURN_JITTER_DEG    20     /* 고른 방향에 ±이만큼 무작위 → 같은 곳만 왔다갔다 하지 않게 */
#define STUCK_MAX          8      /* 한 번도 못 가고 연속으로 이만큼 방향만 바꾸면 "갇힘" → 멈춤 */
#define VISIT_MAX          8      /* 최근에 방향을 바꾼 위치 몇 개를 기억할지 */
#define VISIT_NEAR_CM      250    /* 이 거리 안의 지나간 곳만 따짐 */
#define VISIT_CONE_DEG     50     /* 갈 방향과 지나간 곳 방향 차이가 이 안이면 "그쪽으로 되돌아감" */
#define VISIT_PENALTY      900    /* 지나간 곳 쪽 방향 감점 [mm 단위 점수] */
#define BACK_PENALTY       600    /* 바로 뒤(왔던 길) 감점 */
#define SCORE_RANDOM       200    /* 비슷한 점수끼리는 무작위로 (같은 행동만 반복하지 않게) */

/* ---- 불 찾기·조준 ---- */
#define SETTLE_MS          300    /* 멈춘 뒤 이 시간 지나서 찍힌 사진만 믿음 (흔들림·회전 중 사진 제외) */
#define LOOK_MS            2500   /* 회전한 뒤 정면을 보는 시간. 불 판단이 초당 약 2장이라 1초면 2장뿐 → 화면 끝에 걸친 불을 놓쳐서 2.5초(약 5장) */
#define CAM_HFOV_DEG       54.0f  /* Pi 카메라(OV5647) 가로 화각 → 화면 끝 = ±27° */
#define AIM_TOL_DEG        8      /* 불이 이 각도 안에 있으면 "정면" (너무 작으면 좌우로 왔다갔다함) */
#define AIM_MAX_TURNS      4      /* 조준 회전을 이만큼 해도 안 맞으면 그냥 다음 단계로 */
#define AIM_SETTLE_MS      600    /* 조준 회전 뒤에는 더 오래 기다린 사진만 믿음 (2fps라 회전 중 사진이 섞이기 쉬움) */
#define CAM_X_SIGN         1      /* 화면 오른쪽 불 = x +. 조준이 반대로 돌면 -1 (카메라 좌우 반전) */
#define DEMO_NO_APPROACH   1      /* 1: 불을 정면으로 조준하면 다가가지 않고 바로 발사 (물을 차 위 통으로 쏘는 데모)
                                     0: 물 닿는 거리까지 다가가서 확인 후 발사 */
#define FIRE_LOST_MS       4000   /* 이 시간 동안 불이 안 보이면 놓친 것 → 다시 돌아다니기 */

/* ---- 접근·확인·발사 ---- */
#define APPROACH_STEP_CM   20     /* 한 번에 다가가는 최대 거리 (그다음 다시 조준). 작을수록 정확히 멈춤 */
#define APPROACH_MAX_STEPS 15     /* 이만큼 다가가도 거리 조건이 안 되면 그 자리에서 확인 */
#define FIRE_CLOSE_SIZE    700    /* 화면 속 불 크기(0~1000)가 이 이상이면 "도착" (도착 판단 1순위)
                                     맞추는 법: 태블릿을 멈추고 싶은 거리에 두고 P 명령의 fire size 값을 보고, 그보다 조금 작게 */
#define CONFIRM_MS         3000   /* 가까이서 이 시간 안에 FIRE가 안 나오면 오탐 */
#define SPRAY_MS           3000   /* 한 번 뿌리는 시간 */
#define NOZZLE_TURN_DEG    125    /* 카메라 정면 → 노즐 방향까지 돌 각도 (뒤쪽 노즐 180, 왼쪽 옆 90, 오른쪽 옆 -90, 앞 0) */
#define SPRAY_MAX          3      /* 같은 불에 최대 몇 번 뿌릴지 */
#define CHECK_MS           2500   /* 뿌린 뒤 불이 꺼졌는지 지켜보는 시간 */
#define CO_RISE            50     /* CO 값(raw)이 시작 때보다 이만큼 오르면 "CO도 확인됨" (기록용) */

/* ---- 이동·보충·연결 ---- */
#define GOTO_OK_CM         20     /* 목표 지점에 이만큼 가까우면 도착 */
#define GOTO_RETRY         2      /* 도착 못 하면 다시 시도하는 횟수 */
#define DETOUR_CM          50     /* 막혔을 때 비켜 가는 거리 */
#define DETOUR_MAX         10     /* 이만큼 비켜 가도 못 가면 포기 */
#define DETOUR_FOLLOW_MAX  3      /* 비켜 간 뒤 목표 쪽이 아직 막혀 있으면 같은 방향으로 이만큼 더 감 */
#define BC_MAX             48     /* 빵 부스러기(지나온 경유지) 최대 개수 */
#define BC_NEAR_CM         40     /* 이전 경유지에 이만큼 가까이 다시 오면 그 사이(빙빙 돈 부분)를 잘라냄 */
#define WAYPOINT_TOL_CM    30     /* 중간 경유지는 이만큼 가까우면 통과 (15→30: 정확히 찍으려다 제자리에서 도는 것 방지) */
#define GOAL_BIAS_PER_DEG  12     /* 비켜 갈 방향 고를 때 목표 방향에서 1° 벗어날 때마다 감점 */
#define REFILL_STABLE_MS   2000   /* 물이 있다고 나온 뒤 이 시간 기다렸다 출발 (C 보내고 손 뗄 시간) */
#define LINK_RESUME_MS     1000   /* Pi가 다시 연결되고 이 시간 안정되면 이어서 */
#define PAUSE_GIVEUP_MS    60000  /* 1분 넘게 Pi가 끊겨 있으면 미션 종료 */
#define RAD2DEG_F          57.2957795f
#define HOME_WHEN_DONE     1      /* 1: 불을 끄면 집으로 돌아가서 끝, 0: 계속 돌아다니며 다른 불 찾기 */

enum {
  MS_OFF, MS_LOOK, MS_EXPLORE, MS_TURN, MS_AIM, MS_APPROACH, MS_CONFIRM,
  MS_SPRAY, MS_CHECK, MS_GOTO, MS_FACE, MS_REFILL, MS_PAUSE, MS_DONE
};
static const char *ms_name[] = {
  "OFF", "LOOK", "EXPLORE", "TURN", "AIM", "APPROACH", "CONFIRM",
  "SPRAY", "CHECK", "GOTO", "FACE", "REFILL", "PAUSE", "DONE"
};

/* ---- 상태 ---- */
static uint8_t  st = MS_OFF;          /* 지금 단계 */
static uint8_t  entry = 0;            /* 1: 이 단계에 막 들어옴 → 처음 할 일 실행 */
static uint32_t st_t0 = 0;            /* 이 단계에 들어온 시각 */
static uint8_t  moving = 0;           /* 1: nav에 회전·이동을 시켜 놓고 끝나길 기다리는 중 */
static uint32_t nav_done_tick = 0;    /* 마지막 회전·이동이 끝난 시각 */

static float    leg_x = 0, leg_y = 0;     /* 지금 방향으로 가기 시작한 위치 */
static float    step_x = 0, step_y = 0;   /* 이번 전진을 시작한 위치 */
static uint8_t  stuck_count = 0;          /* 못 가고 방향만 바꾼 횟수 */
static uint8_t  turn_started = 0;
static uint8_t  turn_allow_front = 0;     /* 1: 막혀서가 아니라 다 가서 고르는 것 → 직진도 후보 */
static float    visit_x[VISIT_MAX], visit_y[VISIT_MAX];   /* 최근에 방향을 바꾼 위치 */
static uint8_t  visit_n = 0, visit_i = 0;

static uint32_t last_fire_seen = 0;   /* 마지막으로 FIRE/SUSPECT를 본 시각 */
static uint8_t  aim_turns = 0, approach_steps = 0, sprays = 0;
static uint16_t fires_out = 0;        /* 끈 불의 수 */

static uint8_t  fire_saved = 0;       /* 1: 물 보충하러 가기 전 불 위치를 기억해 둠 */
static float    fire_x = 0, fire_y = 0;
static float    fire_yaw = 0;         /* 물 뿌릴 때 바라보던 방향 (돌아와서 그쪽으로 돌아섬) */
static float    face_yaw = 0;         /* 카메라가 불을 정면으로 보던 방향 (노즐 쪽으로 돌기 전) */
static uint8_t  spray_phase = 0;      /* 0 노즐 쪽으로 회전, 1 뿌리는 중, 2 카메라 쪽으로 되돌아오는 중 */

static float    goto_x = 0, goto_y = 0;   /* 지금 향하는 경유지 */
static uint8_t  goto_home = 1, goto_next = MS_OFF, goto_tries = 0;
static float    bc_x[BC_MAX], bc_y[BC_MAX];           /* 빵 부스러기: 집 → 지금까지 지나온 경유지 */
static uint8_t  bc_n = 0;
static float    route_x[BC_MAX + 1], route_y[BC_MAX + 1];   /* 이번 GOTO 경로 (마지막 = 목표) */
static uint8_t  route_n = 0, route_i = 0;
static uint8_t  detour_legs = 0;
static uint8_t  goto_phase = 0;       /* 0 목표로 가는 중, 1 막힘(잠깐 대기), 2 비켜 갈 방향으로 회전, 3 비켜 가는 중 */
static uint8_t  detours = 0;
static uint32_t detour_t0 = 0;

static uint32_t water_t0 = 0;         /* 물이 감지되기 시작한 시각 */
static uint8_t  pause_resume = MS_OFF;
static uint32_t link_ok_t0 = 0;

static uint16_t co_base = 0;          /* 시작할 때 CO 값 (기준) */

/* ---------------- 작은 도구들 ---------------- */

/* 미션 메시지: M 명령을 보낸 통로(PC/Pi 또는 블루투스)로 */
static void mlog(const char *fmt, ...)
{
  UART_HandleTypeDef *prev = console_get();
  console_set(console_reply_uart());
  printf("[M] ");
  va_list ap;
  va_start(ap, fmt);
  vprintf(fmt, ap);
  va_end(ap);
  printf("\r\n");
  console_set(prev);
}

static void enter(uint8_t s)
{
  if (s != st) mlog("-> %s", ms_name[s]);
  st = s;
  entry = 1;
  st_t0 = HAL_GetTick();
}

/* 회전·이동은 nav.c에 맡기고, 끝났는지는 nav_busy()로 확인 */
static void act_turn(int deg)
{
  UART_HandleTypeDef *prev = console_get();
  console_set(console_reply_uart());
  nav_turn(deg);
  console_set(prev);
  moving = 1;
}

static void act_drive(int cm)
{
  UART_HandleTypeDef *prev = console_get();
  console_set(console_reply_uart());
  nav_drive(cm);
  console_set(prev);
  moving = 1;
}

static void stop_all(void)
{
  nav_cancel();
  set_speed(0, 0);
  moving = 0;
}

/* 시켜 둔 회전·이동이 방금 끝났으면 1 (한 번만) */
static uint8_t nav_done(void)
{
  if (moving && !nav_busy()) {
    moving = 0;
    nav_done_tick = HAL_GetTick();
    return 1;
  }
  return 0;
}

/* since 이후에 찍힌 사진의 불 결과가 있으면 1 */
static uint8_t fire_since(pi_fire_view_t *v, uint32_t since)
{
  if (!pi_fire_read(v)) return 0;
  return (int32_t)(v->frame_tick - since) >= 0;
}

static uint8_t is_fire_like(const pi_fire_view_t *v)
{
  return (v->status == PI_FIRE_FIRE || v->status == PI_FIRE_SUSPECT) && v->x != 0x7FFF;
}

static int norm180(int a)
{
  while (a > 180)   a -= 360;
  while (a <= -180) a += 360;
  return a;
}

/* 앞이 막혔나: 거리를 아는데 limit보다 가까움 */
static uint8_t front_blocked(int limit_mm)
{
  int f = pi_front_mm();
  return f != PI_DIST_UNKNOWN && f < limit_mm;
}

/* 빵 부스러기 하나 남기기 (방향을 바꾼 곳, 불을 발견한 곳)
 * - 집 근처로 돌아왔으면 경로를 처음부터
 * - 예전 경유지 근처로 다시 왔으면 그 뒤(빙빙 돈 부분)를 잘라냄 → 돌아갈 때 짧은 길 */
static void bc_add(void)
{
  float x, y;
  nav_get_pos(&x, &y);
  if (x * x + y * y < (float)(BC_NEAR_CM * BC_NEAR_CM)) { bc_n = 0; return; }
  for (int k = 0; k < bc_n; k++) {
    float dx = x - bc_x[k], dy = y - bc_y[k];
    if (dx * dx + dy * dy < (float)(BC_NEAR_CM * BC_NEAR_CM)) {
      bc_x[k] = x; bc_y[k] = y;
      bc_n = (uint8_t)(k + 1);
      return;
    }
  }
  if (bc_n < BC_MAX) bc_n++;
  bc_x[bc_n - 1] = x; bc_y[bc_n - 1] = y;   /* 꽉 차면 마지막 칸을 덮어씀 */
}

static void route_add(float x, float y)
{
  route_x[route_n] = x; route_y[route_n] = y; route_n++;
}

/* GOTO 시작: 경로 만들기
 * 집으로 = 빵 부스러기를 거꾸로 + 집, 그 밖(불 난 자리) = 빵 부스러기를 순서대로 + 목표
 * 경로 중 지금 위치에서 가장 가까운 점부터 출발 (이미 지나온 부분은 건너뜀) */
static void start_goto(float x, float y, uint8_t home, uint8_t next)
{
  route_n = 0;
  if (home) { for (int k = bc_n - 1; k >= 0; k--) route_add(bc_x[k], bc_y[k]); route_add(0.0f, 0.0f); }
  else      { for (int k = 0; k < bc_n; k++)      route_add(bc_x[k], bc_y[k]); route_add(x, y); }

  float px, py, best = 1e9f;
  nav_get_pos(&px, &py);
  route_i = 0;
  for (int k = 0; k < route_n; k++) {
    float dx = route_x[k] - px, dy = route_y[k] - py, d = dx * dx + dy * dy;
    if (d < best) { best = d; route_i = (uint8_t)k; }
  }
  if (route_i < route_n - 1 && best < (float)(WAYPOINT_TOL_CM * WAYPOINT_TOL_CM)) route_i++;   /* 이미 거기 있음 */

  goto_x = route_x[route_i]; goto_y = route_y[route_i];
  goto_home = home; goto_next = next; goto_tries = 0; detours = 0;
  mlog("route: %d waypoints (start at %d)", route_n, route_i + 1);
  enter(MS_GOTO);
}

/* 물 부족: 지금 자리(불 앞)를 기억하고 집(급수대)으로 */
static void go_refill(void)
{
  stop_all();
  nav_get_pos(&fire_x, &fire_y);
  fire_yaw = face_yaw;                  /* 노즐 쪽으로 돌아 있어도, 돌아올 때는 카메라가 불을 보는 방향으로 */
  fire_saved = 1;
  mlog("water EMPTY: remember fire at x=%d y=%d cm, going home to refill", (int)fire_x, (int)fire_y);
  start_goto(0, 0, 1, MS_REFILL);
}

/* ---------------- 단계별 동작 ---------------- */

/* LOOK: 멈춘 채로 LOOK_MS 동안 정면 카메라로 불 찾기 (회전한 뒤마다 새 방향을 한 번 봄) */
static void do_look(void)
{
  pi_fire_view_t v;
  if (entry) { entry = 0; stop_all(); }

  /* 멈추고 SETTLE_MS 지난 뒤 찍힌 사진에서 불(FIRE/SUSPECT)이 보이면 조준하러 */
  if (fire_since(&v, st_t0 + SETTLE_MS) && is_fire_like(&v)) {
    mlog("%s at x=%d size=%u", v.status == PI_FIRE_FIRE ? "FIRE" : "SUSPECT", v.x, v.size);
    bc_add();
    aim_turns = 0; approach_steps = 0; sprays = 0;
    enter(MS_AIM);
    return;
  }
  if (HAL_GetTick() - st_t0 >= SETTLE_MS + LOOK_MS) {
    nav_get_pos(&leg_x, &leg_y);             /* 이 방향으로 새로 출발 */
    enter(MS_EXPLORE);
  }
}

/* EXPLORE: 지금 방향으로 최대 EXPLORE_LEG_CM, 앞 거리에 맞춰 조금씩 전진 */
static void do_explore(void)
{
  pi_fire_view_t v;

  if (entry) {
    entry = 0;
    float x, y;
    nav_get_pos(&x, &y);
    float dx = x - leg_x, dy = y - leg_y;
    int remain = EXPLORE_LEG_CM - (int)sqrtf(dx * dx + dy * dy);
    if (remain < 10) { turn_allow_front = 1; enter(MS_TURN); return; }  /* 충분히 감 → 방향 다시 고르기 (앞이 좋으면 그대로) */

    int f = pi_front_mm();
    int step;
    if (f == PI_DIST_UNKNOWN)   step = (remain < UNKNOWN_STEP_CM) ? remain : UNKNOWN_STEP_CM;
    else if (f == PI_DIST_OPEN) step = remain;
    else {
      step = (f - AVOID_MM) / 10;                 /* 막히기 직전까지만 */
      if (step > remain) step = remain;
    }
    if (step < 10) { enter(MS_TURN); return; }    /* 앞에 공간이 없음 */
    nav_get_pos(&step_x, &step_y);
    act_drive(step);
    return;
  }

  /* 가는 도중: 앞이 막히면 방향 바꾸기 */
  if (moving && front_blocked(AVOID_MM)) {
    stop_all();
    mlog("obstacle ahead (front %d mm)", pi_front_mm());
    enter(MS_TURN);
    return;
  }
  /* 가는 도중 정면 카메라에 확실한 불(FIRE)이 보이면 바로 멈추고 조준 */
  if (moving && fire_since(&v, st_t0) && v.status == PI_FIRE_FIRE && v.x != 0x7FFF) {
    stop_all();
    mlog("FIRE seen while driving (x=%d)", v.x);
    bc_add();
    aim_turns = 0; approach_steps = 0; sprays = 0;
    enter(MS_AIM);
    return;
  }

  if (nav_done()) {
    float x, y;
    nav_get_pos(&x, &y);
    float dx = x - step_x, dy = y - step_y;
    if (dx * dx + dy * dy < 5.0f * 5.0f) {   /* 거의 못 감: LiDAR에 안 보이는 낮은 물체에 걸렸을 수 있음 */
      mlog("could not move forward");
      enter(MS_TURN);
      return;
    }
    stuck_count = 0;                         /* 앞으로 갔으니 "갇힘" 카운트 초기화 */
    entry = 1;                               /* 남은 거리 다시 계산해서 계속 */
  }
}

/* 지금 위치를 "지나간 곳"으로 기억 (원형으로 최근 VISIT_MAX개) */
static void remember_here(void)
{
  nav_get_pos(&visit_x[visit_i], &visit_y[visit_i]);
  visit_i = (uint8_t)((visit_i + 1) % VISIT_MAX);
  if (visit_n < VISIT_MAX) visit_n++;
}

/* 구역 i의 "뚫린 거리". 앞(0)은 차 폭 통로 거리(주행 요약)를 씀:
 * 구역 값은 45° 부채꼴 안에서 가장 가까운 점이라 복도 양옆 책상다리 때문에 짧게 나오지만,
 * 실제로 갈 수 있는지는 차 폭만큼의 통로가 뚫렸는지가 중요 */
static int zone_free_mm(int i)
{
  if (i == 0) {
    int f = pi_front_mm();
    return (f == PI_DIST_OPEN) ? 4000 : f;
  }
  return pi_zone_mm(i);
}

/* 갈 방향 고르기 → 돌 각도 (왼쪽 +), *zone_out = 고른 구역 (0이면 그대로 직진)
 * 점수 = 뚫린 거리(최대 3m) - 지나간 곳 쪽 감점 - 바로 뒤 감점 + 약간의 무작위
 * OPEN_MM보다 뚫린 구역이 하나도 없으면 그나마 가장 먼 곳 */
static int choose_dir(uint8_t allow_front, int *zone_out)
{
  float x, y;
  nav_get_pos(&x, &y);
  float yaw = imu_get_yaw();
  int best = -1, best_score = -1000000, far = -1, far_d = -1;

  for (int i = allow_front ? 0 : 1; i < 8; i++) {
    int d = zone_free_mm(i);
    if (d == PI_DIST_UNKNOWN) continue;
    if (d > far_d) { far_d = d; far = i; }
    if (d < OPEN_MM) continue;

    int rel = norm180(-45 * i);                       /* 차 기준 각도 (왼쪽 +) */
    int score = (d > 3000) ? 3000 : d;
    if (i == 4) score -= BACK_PENALTY;

    /* 그 방향으로 가면 최근에 지나간 곳으로 되돌아가는가? */
    float world = yaw + (float)rel;                   /* 집 기준 각도 */
    for (int k = 0; k < visit_n; k++) {
      float vx = visit_x[k] - x, vy = visit_y[k] - y;
      float vd = sqrtf(vx * vx + vy * vy);
      if (vd < 30.0f || vd > VISIT_NEAR_CM) continue; /* 지금 자리이거나 너무 먼 곳은 무시 */
      int diff = norm180((int)(world - atan2f(vy, vx) * RAD2DEG_F));
      if (diff < VISIT_CONE_DEG && diff > -VISIT_CONE_DEG) score -= VISIT_PENALTY;
    }
    score += rand() % (SCORE_RANDOM + 1);
    if (score > best_score) { best_score = score; best = i; }
  }

  if (best < 0) best = far;                           /* 뚫린 곳이 없으면 그나마 먼 곳 */
  *zone_out = best;
  if (best < 0) return (rand() & 1) ? 135 : -135;     /* LiDAR 정보도 없으면 크게 돌아보기 */
  if (best == 0) return 0;
  int angle = norm180(-45 * best) + (rand() % (2 * TURN_JITTER_DEG + 1)) - TURN_JITTER_DEG;
  return angle;
}

/* TURN: 멈추고 잠깐 기다린 뒤(LiDAR 새 값) 갈 방향으로 한 번만 회전 → LOOK
 * 앞이 가장 좋으면 돌지 않고 바로 다시 전진 */
static void do_turn(void)
{
  if (entry) {
    entry = 0;
    stop_all();
    turn_started = 0;
    if (++stuck_count > STUCK_MAX) { mission_stop("stuck (no free direction)"); return; }
    return;
  }
  if (!turn_started) {
    if (HAL_GetTick() - st_t0 < SETTLE_MS) return;   /* 멈춘 뒤의 LiDAR 값으로 판단 */
    int zone;
    int angle = choose_dir(turn_allow_front, &zone);
    remember_here();
    bc_add();
    turn_allow_front = 0;
    if (zone == 0) {
      mlog("keep going straight (front %d mm)", pi_front_mm());
      stuck_count = 0;
      nav_get_pos(&leg_x, &leg_y);
      enter(MS_EXPLORE);
      return;
    }
    mlog("turn: zone %d (%d mm) -> %d deg", zone, zone >= 0 ? zone_free_mm(zone) : -1, angle);
    act_turn(angle);
    turn_started = 1;
    return;
  }
  if (nav_done()) enter(MS_LOOK);            /* 새 방향을 카메라로 한 번 보고 출발 */
}

/* FACE: 물 보충 후 불 난 자리에 도착 → 물 뿌릴 때 바라보던 방향으로 돌아서서 다시 조준 */
static void do_face(void)
{
  if (entry) {
    entry = 0;
    int angle = norm180((int)(fire_yaw - imu_get_yaw()));
    if (angle > 3 || angle < -3) { act_turn(angle); return; }
    enter(MS_AIM);
    return;
  }
  if (nav_done()) {
    aim_turns = 0; approach_steps = 0; sprays = 0;
    enter(MS_AIM);
  }
}

/* AIM: 불이 화면 가운데 오도록 회전. 화면 x(-1000~1000) → 각도 = x/1000 × (화각/2) */
static void do_aim(void)
{
  uint32_t now = HAL_GetTick();
  pi_fire_view_t v;

  if (entry) {
    entry = 0;
    stop_all();
    nav_done_tick = now;
    last_fire_seen = now;
  }
  if (moving) { nav_done(); return; }        /* 회전 끝나길 기다림 */

  if (fire_since(&v, nav_done_tick + AIM_SETTLE_MS) && is_fire_like(&v)) {
    last_fire_seen = now;
    int angle = (int)(-(float)(CAM_X_SIGN * v.x) * (CAM_HFOV_DEG / 2.0f) / 1000.0f);   /* x + = 오른쪽 → 오른쪽 회전 = - */
    if ((angle > AIM_TOL_DEG || angle < -AIM_TOL_DEG) && aim_turns < AIM_MAX_TURNS) {
      aim_turns++;
      mlog("aim %d: fire x=%d -> turn %d deg", aim_turns, v.x, angle);
      act_turn(angle);
    } else {
#if DEMO_NO_APPROACH
      /* 확인 단계를 건너뛰므로, 애매한 SUSPECT로는 쏘지 않고 확실한 FIRE가 나올 때까지 기다림 */
      if (v.status != PI_FIRE_FIRE) return;
      mlog("aimed at FIRE (x=%d, size %u) -> spray", v.x, v.size);
      enter(MS_SPRAY);                       /* 데모: 다가가지 않고 바로 발사 */
#else
      enter(MS_APPROACH);
#endif
    }
    return;
  }

  if (now - last_fire_seen > FIRE_LOST_MS) {
    mlog("fire lost");
    enter(MS_TURN);
  }
}

/* 카메라 기준 도착: 최근 1초 안의 불(FIRE/SUSPECT)이 화면에서 FIRE_CLOSE_SIZE 이상으로 큼 */
static uint8_t close_by_camera(uint16_t *size_out)
{
  pi_fire_view_t v;
  if (!pi_fire_read(&v) || !is_fire_like(&v) || v.size == 0xFFFF) { *size_out = 0; return 0; }
  *size_out = v.size;
  return v.size >= FIRE_CLOSE_SIZE;
}

/* APPROACH: 한 번에 최대 APPROACH_STEP_CM씩 다가가며, 카메라(불 크기) 또는 LiDAR(앞 거리)로 도착 판단 */
static void do_approach(void)
{
  uint16_t size;

  if (entry) {
    entry = 0;
    int f = pi_front_mm();
    uint8_t by_camera = close_by_camera(&size);
    uint8_t by_lidar  = (f != PI_DIST_UNKNOWN && f != PI_DIST_OPEN && f <= SPRAY_DIST_MM);

    if (by_camera || by_lidar || approach_steps >= APPROACH_MAX_STEPS) {
      mlog("in range by %s (fire size %u, front %d mm)",
           by_camera ? "camera" : by_lidar ? "lidar" : "step limit", size, f);
      enter(MS_CONFIRM);
      return;
    }
    int step = APPROACH_STEP_CM;
    if (f != PI_DIST_UNKNOWN && f != PI_DIST_OPEN) {
      int s = (f - SPRAY_DIST_MM) / 10 + 1;
      if (s < step) step = s;
    }
    if (step < 2) { enter(MS_CONFIRM); return; }
    approach_steps++;
    mlog("approach %d: fire size %u (stop at %d), front %d mm -> %d cm",
         approach_steps, size, FIRE_CLOSE_SIZE, f, step);   /* FIRE_CLOSE_SIZE 맞출 때 참고 */
    act_drive(step);
    return;
  }

  /* 가는 도중에도 계속 확인: 카메라가 먼저 (LiDAR가 태블릿을 못 봐도 멈춤) */
  if (moving && close_by_camera(&size)) {
    stop_all();
    mlog("in range by camera (fire size %u)", size);
    enter(MS_CONFIRM);
    return;
  }
  if (moving && front_blocked(SPRAY_DIST_MM + 1)) {
    stop_all();
    mlog("in range by lidar (front %d mm)", pi_front_mm());
    enter(MS_CONFIRM);
    return;
  }
  if (nav_done()) {
    aim_turns = 0;
    enter(MS_AIM);                           /* 다가간 뒤 다시 조준 */
  }
}

/* CONFIRM: 멈춘 상태에서 FIRE(확실)가 나오는지 확인. CO 값도 같이 기록 */
static void do_confirm(void)
{
  pi_fire_view_t v;
  if (entry) { entry = 0; stop_all(); }

  if (fire_since(&v, st_t0 + SETTLE_MS) && v.status == PI_FIRE_FIRE) {
    uint16_t co = env_co_raw();
    mlog("FIRE confirmed (co raw %u, start %u%s)", co, co_base,
         (env_has_co() && co >= co_base + CO_RISE) ? ", CO rise too" : "");
    enter(MS_SPRAY);
    return;
  }
  if (HAL_GetTick() - st_t0 > CONFIRM_MS) {
    mlog("not a fire up close (false alarm) - moving on");
    enter(MS_TURN);
  }
}

/* SPRAY: 물이 있으면 SPRAY_MS 동안 뿌림 */
static void do_spray(void)
{
  if (entry) {
    entry = 0;
    face_yaw = imu_get_yaw();                /* 지금 카메라가 불을 정면으로 봄 → 기억 */
    if (!pump_has_water()) { go_refill(); return; }   /* 물 없음: 돌 필요도 없음 */
    spray_phase = 0;
    if (NOZZLE_TURN_DEG != 0) { mlog("turn nozzle to fire (%d deg)", NOZZLE_TURN_DEG); act_turn(NOZZLE_TURN_DEG); }
    return;
  }

  switch (spray_phase) {
    case 0:   /* 노즐이 불을 향할 때까지 회전 */
      if (moving && !nav_done()) return;
      if (pump_spray(SPRAY_MS) != 0) { go_refill(); return; }
      sprays++;
      mlog("spray %d/%d (%d ms)", sprays, SPRAY_MAX, SPRAY_MS);
      spray_phase = 1;
      break;
    case 1:   /* 뿌리는 중 → 끝나면 카메라가 다시 불을 보도록 되돌아섬 */
      if (pump_is_on()) return;
      if (!pump_has_water()) { go_refill(); return; }   /* 뿌리다가 물이 떨어짐 */
      if (NOZZLE_TURN_DEG != 0) act_turn(norm180((int)(face_yaw - imu_get_yaw())));
      spray_phase = 2;
      break;
    case 2:
      if (moving && !nav_done()) return;
      enter(MS_CHECK);
      break;
  }
}

/* CHECK: 뿌린 뒤 불이 아직 보이면 다시 조준해서 또, 안 보이면 진압 완료 */
static void do_check(void)
{
  pi_fire_view_t v;
  if (entry) entry = 0;

  if (fire_since(&v, st_t0 + SETTLE_MS) && v.status == PI_FIRE_FIRE) {
    if (sprays < SPRAY_MAX) {
      mlog("still burning -> aim and spray again");
      aim_turns = 0;
      enter(MS_AIM);
    } else {
      mlog("still burning after %d sprays - giving up, going home", sprays);
      fire_saved = 0;
      start_goto(0, 0, 1, MS_DONE);
    }
    return;
  }
  if (HAL_GetTick() - st_t0 > CHECK_MS) {
    fires_out++;
    fire_saved = 0;
    mlog("FIRE OUT (total %d)", fires_out);
#if HOME_WHEN_DONE
    start_goto(0, 0, 1, MS_DONE);
#else
    enter(MS_TURN);
#endif
  }
}

/* GOTO에서 막혔을 때 비켜 갈 방향: 뚫린 구역 중 목표 방향에 가장 가까운 쪽 (왼쪽 + 각도) */
static int detour_angle(void)
{
  float x, y;
  nav_get_pos(&x, &y);
  int goal_rel = norm180((int)(atan2f(goto_y - y, goto_x - x) * RAD2DEG_F - imu_get_yaw()));
  int best = -1, best_score = -1000000;
  for (int i = 1; i < 8; i++) {
    int d = pi_zone_mm(i);
    if (d == PI_DIST_UNKNOWN || d < OPEN_MM) continue;
    int rel = norm180(-45 * i);
    int diff = norm180(rel - goal_rel);
    if (diff < 0) diff = -diff;
    int score = ((d > 3000) ? 3000 : d) - GOAL_BIAS_PER_DEG * diff;
    if (score > best_score) { best_score = score; best = i; }
  }
  int angle = (best < 0) ? ((rand() & 1) ? 90 : -90) : norm180(-45 * best);
  mlog("detour %d/%d: zone %d -> turn %d deg (goal at %d deg)", detours, DETOUR_MAX, best, angle, goal_rel);
  return angle;
}

/* 비켜 가기 한 번 더 (너무 많으면 포기) */
static void detour_again(void)
{
  stop_all();
  if (++detours > DETOUR_MAX) { mission_stop("path blocked (too many detours)"); return; }
  goto_phase = 1;
  detour_legs = 0;
  detour_t0 = HAL_GetTick();
}

/* 지금 위치에서 경유지 쪽 구역이 뚫려 있나 (또는 장애물보다 경유지가 가까움) */
static uint8_t goal_side_open(void)
{
  float x, y;
  nav_get_pos(&x, &y);
  float gd = sqrtf((goto_x - x) * (goto_x - x) + (goto_y - y) * (goto_y - y));
  int goal_rel = norm180((int)(atan2f(goto_y - y, goto_x - x) * RAD2DEG_F - imu_get_yaw()));
  int i = ((int)lroundf(-(float)goal_rel / 45.0f) % 8 + 8) % 8;   /* 그 방향의 구역 번호 */
  int d = zone_free_mm(i);
  return d == PI_DIST_UNKNOWN || d >= OPEN_MM + 200 || (float)d > gd * 10.0f;
}

/* GOTO: nav.c의 귀소 기능으로 이동. 앞이 막히면 목표 쪽에 가까운 뚫린 방향으로
 * DETOUR_CM만큼 비켜 간 뒤, 그 자리에서 목표 방향을 다시 계산해서 출발 */
static void do_goto(void)
{
  if (entry) {
    entry = 0;
    goto_phase = 0;
    UART_HandleTypeDef *prev = console_get();
    console_set(console_reply_uart());
    uint8_t last = (route_i >= route_n - 1);
    if (last && goto_home) nav_go_home();                                  /* 집: 정확히 + 출발 방향으로 */
    else nav_go_to_tol(goto_x, goto_y, last ? 5.0f : (float)WAYPOINT_TOL_CM);   /* 경유지: 느슨하게 */
    console_set(prev);
    moving = 1;
    return;
  }

  switch (goto_phase) {
    case 0: {   /* 목표로 가는 중 */
      /* 앞이 막혔는데 그 장애물이 목표보다 가까울 때만 "길 막힘" (집 뒤에 있는 벽·급수대는 무시) */
      int f = pi_front_mm();
      if (moving && speed_moving_forward() && f != PI_DIST_UNKNOWN && f < AVOID_MM &&
          nav_goal_dist() * 10.0f > (float)(f - 50)) {
        mlog("path blocked (front %d mm)", f);
        detour_again();
        return;
      }
      if (nav_done()) {
        float d = nav_goal_dist();
        f = pi_front_mm();
        if (d > GOTO_OK_CM && f != PI_DIST_UNKNOWN && f < AVOID_MM && d * 10.0f > (float)(f - 50)) {
          mlog("stopped by obstacle (front %d mm)", f);   /* 갑자기 나타난 장애물에 비상 정지된 경우 */
          detour_again();
          return;
        }
        /* 다시 시도는 마지막 목적지(집·불)에서만. 중간 경유지는 근처만 지나가면 됨 */
        if (route_i >= route_n - 1 && d > GOTO_OK_CM && goto_tries < GOTO_RETRY) { goto_tries++; entry = 1; return; }
        if (route_i < route_n - 1) {                       /* 다음 경유지로 */
          route_i++;
          goto_x = route_x[route_i]; goto_y = route_y[route_i];
          goto_tries = 0;
          mlog("waypoint -> %d/%d (x=%d y=%d)", route_i + 1, route_n, (int)goto_x, (int)goto_y);
          entry = 1;
          return;
        }
        mlog("arrived (%d cm off)", (int)d);
        enter(goto_next);
      }
      break;
    }
    case 1:     /* 멈춘 뒤 LiDAR 새 값 기다렸다가 비켜 갈 방향으로 회전 */
      if (HAL_GetTick() - detour_t0 < SETTLE_MS) return;
      act_turn(detour_angle());
      goto_phase = 2;
      break;
    case 2:     /* 회전 끝 → 앞 공간만큼 (최대 DETOUR_CM) 비켜 가기 */
      if (nav_done()) {
        int f = pi_front_mm();
        int step = DETOUR_CM;
        if (f != PI_DIST_UNKNOWN && f != PI_DIST_OPEN && (f - AVOID_MM) / 10 < step) step = (f - AVOID_MM) / 10;
        if (step < 10) { detour_again(); return; }
        act_drive(step);
        goto_phase = 3;
      }
      break;
    case 3:     /* 비켜 가는 중 */
      if (moving && front_blocked(AVOID_MM)) { detour_again(); return; }
      if (nav_done()) {
        /* 목표 쪽이 아직 막혀 있으면 같은 방향으로 조금 더 (벽을 따라 끝까지 가서 돌아 나가기) */
        int f = pi_front_mm();
        uint8_t room = (f == PI_DIST_OPEN) || (f != PI_DIST_UNKNOWN && f >= AVOID_MM + DETOUR_CM * 10);
        if (!goal_side_open() && room && detour_legs < DETOUR_FOLLOW_MAX) {
          detour_legs++;
          act_drive(DETOUR_CM);
          return;
        }
        /* 막혀서 비켜 갔으면 그 경유지는 건너뜀: 장애물 뒤 경유지를 찍으려고 주변을 맴도는 것 방지.
         * 마지막 목적지(집·불)는 건너뛰지 않음 */
        if (route_i < route_n - 1) {
          route_i++;
          goto_x = route_x[route_i]; goto_y = route_y[route_i];
          goto_tries = 0;
          mlog("skip blocked waypoint -> %d/%d (x=%d y=%d)", route_i + 1, route_n, (int)goto_x, (int)goto_y);
        }
        entry = 1;                           /* 지금 자리에서 목표 방향 다시 계산해서 출발 */
      }
      break;
  }
}

/* REFILL: 집(급수대)에서 물이 REFILL_STABLE_MS 동안 계속 감지될 때까지 기다림 */
static void do_refill(void)
{
  uint32_t now = HAL_GetTick();
  if (entry) {
    entry = 0;
    water_t0 = 0;
    mlog("at base: please refill water, then send C");
  }
  if (!pump_has_water()) { water_t0 = 0; return; }
  if (water_t0 == 0) water_t0 = now;
  if (now - water_t0 < REFILL_STABLE_MS) return;

  if (fire_saved) {
    mlog("refilled -> back to fire at x=%d y=%d cm", (int)fire_x, (int)fire_y);
    start_goto(fire_x, fire_y, 0, MS_FACE);  /* 도착하면 그때 바라보던 방향으로 돌아서서 다시 조준 */
  } else {
    enter(MS_LOOK);
  }
}

/* PAUSE: Pi가 다시 LINK_RESUME_MS 동안 안정되면 하던 단계를 처음부터 다시 */
static void do_pause(void)
{
  uint32_t now = HAL_GetTick();
  if (entry) { entry = 0; link_ok_t0 = 0; }

  if (now - st_t0 > PAUSE_GIVEUP_MS) { mission_stop("Pi link lost too long"); return; }
  if (!pi_link_ok()) { link_ok_t0 = 0; return; }
  if (link_ok_t0 == 0) link_ok_t0 = now;
  if (now - link_ok_t0 < LINK_RESUME_MS) return;

  uint8_t s = pause_resume;
  if (s == MS_SPRAY || s == MS_CHECK) {      /* 다시 뿌리지 말고: 카메라가 불을 보던 방향으로 돌아선 뒤 조준부터 */
    fire_yaw = face_yaw;
    s = MS_FACE;
  }
  else if (s == MS_CONFIRM || s == MS_APPROACH) s = MS_AIM;
  else if (s == MS_EXPLORE)                  s = MS_TURN;
  else if (s == MS_FACE)                     s = MS_AIM;
  mlog("Pi link back -> resume");
  enter(s);
}

/* ---------------- 다른 파일에서 부르는 함수 ---------------- */

void mission_start(void)
{
  if (!imu_is_ok())  { mlog("ERR: IMU not ready (send I)"); return; }
  if (!pi_link_ok()) { mlog("ERR: no Raspberry Pi data (start main.py on the Pi)"); return; }

  stop_all();
  srand(HAL_GetTick() ^ (uint32_t)encoder_left_total());
  nav_set_home();                           /* 지금 자리 = 집(급수대) */
  leg_x = leg_y = 0;
  visit_n = visit_i = 0;
  bc_n = 0;
  fires_out = 0; sprays = 0; stuck_count = 0; fire_saved = 0;
  co_base = env_co_raw();
  st = MS_OFF;
  mlog("MISSION START (home = here, water %s, co raw %u)", pump_has_water() ? "OK" : "EMPTY", co_base);
  enter(MS_LOOK);                           /* 먼저 정면을 한 번 보고 출발 */
}

void mission_stop(const char *reason)
{
  if (st == MS_OFF) return;
  stop_all();
  pump_stop();
  st = MS_OFF;
  mlog("MISSION OFF (%s)", reason);
}

uint8_t mission_active(void) { return st != MS_OFF; }
const char *mission_state_name(void) { return ms_name[st]; }   /* LCD용: "EXPLORE" 같은 지금 단계 이름 */
uint8_t mission_going_home(void) { return goto_home; }       /* LCD용: GOTO가 집으로 가는 중인지 (0이면 불로) */

/* 집을 새로 정하면(O, I) 예전 경로는 좌표가 안 맞으므로 지움 */
void mission_clear_path(void) { bc_n = 0; visit_n = visit_i = 0; }

/* G 명령: Pi(LiDAR)가 있으면 장애물을 비켜 가며 집으로, 없으면(블루투스 단독) 예전처럼 직선 귀소 */
void mission_go_home(void)
{
  if (!imu_is_ok() || !pi_link_ok()) {
    nav_go_home();
    return;
  }
  stop_all();
  fire_saved = 0;
  fires_out = 0;
  st = MS_OFF;
  mlog("G with obstacle avoidance");
  start_goto(0, 0, 1, MS_DONE);
}

void mission_update(void)
{
  if (st == MS_OFF) return;
  console_keepalive();                      /* 명령 타임아웃(2초)으로 멈추지 않게 */

  if (!imu_is_ok()) { mission_stop("IMU not ready"); return; }

  /* Pi(눈)가 끊기면 멈추고 기다림. 물 보충 대기 중에는 상관없음 */
  if (st != MS_PAUSE && st != MS_REFILL && !pi_link_ok()) {
    stop_all();
    pause_resume = st;
    mlog("Pi link LOST - paused");
    enter(MS_PAUSE);
    return;
  }

  switch (st) {
    case MS_LOOK:     do_look();     break;
    case MS_EXPLORE:  do_explore();  break;
    case MS_TURN:     do_turn();     break;
    case MS_AIM:      do_aim();      break;
    case MS_APPROACH: do_approach(); break;
    case MS_CONFIRM:  do_confirm();  break;
    case MS_SPRAY:    do_spray();    break;
    case MS_CHECK:    do_check();    break;
    case MS_GOTO:     do_goto();     break;
    case MS_FACE:     do_face();     break;
    case MS_REFILL:   do_refill();   break;
    case MS_PAUSE:    do_pause();    break;
    case MS_DONE:     mission_stop(fires_out ? "complete: fire out, back home" : "back home"); break;
    default:          mission_stop("bad state"); break;
  }
}

/* 앞 장애물 자동 정지: 전진 명령 중이고 앞이 GUARD_MM보다 가까우면 바로 정지
 * 자율주행이 아니어도(F, D 수동 명령) 항상 동작. Pi 데이터가 없으면(블루투스 단독 주행) 동작 안 함 */
void mission_guard_update(void)
{
  if (!speed_moving_forward()) return;
  int f = pi_front_mm();
  if (f == PI_DIST_UNKNOWN || f >= GUARD_MM) return;

  nav_cancel();                             /* mission이 시킨 이동이면 mission은 "끝남"으로 보고 다음 판단 */
  set_speed(0, 0);
  UART_HandleTypeDef *prev = console_get();
  console_set(console_reply_uart());
  printf("STOP obstacle ahead (front %d mm)\r\n", f);
  console_set(prev);
}

void mission_print_status(void)
{
  float x, y;
  nav_get_pos(&x, &y);
  printf("mission %s", ms_name[st]);
  printf(" | fires out=%d sprays=%d | path %d pts", fires_out, sprays, bc_n);
  if (fire_saved) printf(" | fire at x=%d y=%d", (int)fire_x, (int)fire_y);
  printf(" | front=");
  int f = pi_front_mm();
  if (f == PI_DIST_UNKNOWN) printf("--");
  else if (f == PI_DIST_OPEN) printf("clear");
  else printf("%dmm", f);
  printf("\r\n");
}
