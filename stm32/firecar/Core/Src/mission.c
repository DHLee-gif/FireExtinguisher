/* mission.c: ⑥ 자율 화재 진압 (M 명령)
 *
 * 역할 나누기: Pi = 눈(카메라 불 위치, LiDAR 거리), STM32 = 판단 + 몸(이 파일이 판단)
 * 이 파일은 "지금 무슨 단계인지(상태)"만 기억하고, 실제 회전·이동은 nav.c(T, D, G)에 맡김
 *
 *   SCAN     제자리에서 45°씩 8방향을 돌며 방향마다 잠깐 멈춰 카메라로 불 찾기
 *   EXPLORE  1m 정도 앞으로 (앞이 막히면 AVOID) → 다시 SCAN
 *   AVOID    LiDAR 8구역 중 가장 넓게 뚫린 쪽으로 회전 (같은 길만 돌지 않게 ±20° 무작위)
 *   AIM      화면에서 불이 가운데 오도록 회전 (화면 왼쪽에 있으면 왼쪽으로)
 *   APPROACH 조금씩 다가가기 (한 번 갈 때마다 다시 AIM) → 물이 닿는 거리에서 멈춤
 *   CONFIRM  가까이서 카메라가 FIRE라고 확실히 말하는지 확인 (SUSPECT만 나오면 오탐으로 보고 떠남)
 *   SPRAY    펌프로 물 뿌리기
 *   CHECK    뿌린 뒤 아직 불이 보이면 다시 조준해서 또 뿌리기, 안 보이면 진압 완료 → 집으로
 *   GOTO     집이나 불 난 자리로 이동 (nav.c의 귀소 기능 사용)
 *   REFILL   집(급수대)에서 물이 채워질 때까지 기다리기 → 불 난 자리로 돌아가 다시 SCAN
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
#define SCAN_EVERY_CM      100    /* 이만큼 갈 때마다 멈춰서 둘러보기 */
#define UNKNOWN_STEP_CM    30     /* 앞 거리를 모를 때는 조금씩만 */
#define AVOID_JITTER_DEG   20     /* 회피 방향에 ±이만큼 무작위 → 같은 곳만 왔다갔다 하지 않게 */
#define AVOID_MAX          8      /* 한 번도 못 가고 연속으로 이만큼 피하면 "갇힘" → 멈춤 */

/* ---- 둘러보기·조준 ---- */
#define SCAN_STEPS         8
#define SCAN_STEP_DEG      45     /* 카메라 화각(약 54°)보다 조금 작게 → 빈틈 없이 */
#define SETTLE_MS          300    /* 멈춘 뒤 이 시간 지나서 찍힌 사진만 믿음 (흔들림·회전 중 사진 제외) */
#define SCAN_DWELL_MS      1500   /* 방향마다 불을 기다리는 시간 (불 판단이 LiDAR보다 느려서) */
#define CAM_HFOV_DEG       54.0f  /* Pi 카메라(OV5647) 가로 화각 → 화면 끝 = ±27° */
#define AIM_TOL_DEG        4      /* 불이 이 각도 안에 있으면 "정면" */
#define AIM_MAX_TURNS      6      /* 조준 회전을 이만큼 해도 안 맞으면 그냥 다가감 */
#define FIRE_LOST_MS       4000   /* 이 시간 동안 불이 안 보이면 놓친 것 → 다시 둘러보기 */

/* ---- 접근·확인·발사 ---- */
#define APPROACH_STEP_CM   30     /* 한 번에 다가가는 최대 거리 (그다음 다시 조준) */
#define APPROACH_MAX_STEPS 15     /* 이만큼 다가가도 거리 조건이 안 되면 그 자리에서 확인 */
#define FIRE_CLOSE_SIZE    700    /* 화면 속 불 크기(0~1000)가 이 이상이면 가깝다고 봄 (LiDAR가 불을 못 볼 때 대비) */
#define CONFIRM_MS         3000   /* 가까이서 이 시간 안에 FIRE가 안 나오면 오탐 */
#define SPRAY_MS           3000   /* 한 번 뿌리는 시간 */
#define SPRAY_MAX          3      /* 같은 불에 최대 몇 번 뿌릴지 */
#define CHECK_MS           2500   /* 뿌린 뒤 불이 꺼졌는지 지켜보는 시간 */
#define CO_RISE            50     /* CO 값(raw)이 시작 때보다 이만큼 오르면 "CO도 확인됨" (기록용) */

/* ---- 이동·보충·연결 ---- */
#define GOTO_OK_CM         20     /* 목표 지점에 이만큼 가까우면 도착 */
#define GOTO_RETRY         2      /* 도착 못 하면 다시 시도하는 횟수 */
#define BLOCKED_CLEAR_MS   1000   /* 길이 막혔다가 이 시간 동안 뚫려 있으면 다시 출발 */
#define BLOCKED_GIVEUP_MS  15000  /* 이 시간 넘게 막혀 있으면 포기 */
#define REFILL_STABLE_MS   2000   /* 물이 이 시간 동안 계속 감지되면 "다 채움" */
#define LINK_RESUME_MS     1000   /* Pi가 다시 연결되고 이 시간 안정되면 이어서 */
#define PAUSE_GIVEUP_MS    60000  /* 1분 넘게 Pi가 끊겨 있으면 미션 종료 */
#define HOME_WHEN_DONE     1      /* 1: 불을 끄면 집으로 돌아가서 끝, 0: 계속 돌아다니며 다른 불 찾기 */

enum {
  MS_OFF, MS_SCAN, MS_EXPLORE, MS_AVOID, MS_AIM, MS_APPROACH, MS_CONFIRM,
  MS_SPRAY, MS_CHECK, MS_GOTO, MS_REFILL, MS_PAUSE, MS_DONE
};
static const char *ms_name[] = {
  "OFF", "SCAN", "EXPLORE", "AVOID", "AIM", "APPROACH", "CONFIRM",
  "SPRAY", "CHECK", "GOTO", "REFILL", "PAUSE", "DONE"
};

/* ---- 상태 ---- */
static uint8_t  st = MS_OFF;          /* 지금 단계 */
static uint8_t  entry = 0;            /* 1: 이 단계에 막 들어옴 → 처음 할 일 실행 */
static uint32_t st_t0 = 0;            /* 이 단계에 들어온 시각 */
static uint8_t  moving = 0;           /* 1: nav에 회전·이동을 시켜 놓고 끝나길 기다리는 중 */
static uint32_t nav_done_tick = 0;    /* 마지막 회전·이동이 끝난 시각 */

static uint8_t  scan_step = 0, scan_turning = 0;
static uint32_t dwell_t0 = 0;         /* 지금 방향에서 보기 시작한 시각 */
static float    scan_x = 0, scan_y = 0;   /* 마지막으로 둘러본 위치 */
static uint8_t  avoid_count = 0;
static float    step_x = 0, step_y = 0;   /* 이번 전진을 시작한 위치 */
static uint8_t  avoid_turned = 0;

static uint32_t last_fire_seen = 0;   /* 마지막으로 FIRE/SUSPECT를 본 시각 */
static uint8_t  aim_turns = 0, approach_steps = 0, sprays = 0;
static uint16_t fires_out = 0;        /* 끈 불의 수 */

static uint8_t  fire_saved = 0;       /* 1: 물 보충하러 가기 전 불 위치를 기억해 둠 */
static float    fire_x = 0, fire_y = 0;

static float    goto_x = 0, goto_y = 0;
static uint8_t  goto_home = 1, goto_next = MS_OFF, goto_tries = 0;
static uint8_t  goto_blocked = 0;
static uint32_t blocked_t0 = 0, clear_t0 = 0;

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

static void start_goto(float x, float y, uint8_t home, uint8_t next)
{
  goto_x = x; goto_y = y; goto_home = home; goto_next = next; goto_tries = 0;
  enter(MS_GOTO);
}

/* 물 부족: 지금 자리(불 앞)를 기억하고 집(급수대)으로 */
static void go_refill(void)
{
  stop_all();
  nav_get_pos(&fire_x, &fire_y);
  fire_saved = 1;
  mlog("water EMPTY: remember fire at x=%d y=%d cm, going home to refill", (int)fire_x, (int)fire_y);
  start_goto(0, 0, 1, MS_REFILL);
}

/* ---------------- 단계별 동작 ---------------- */

/* SCAN: 45°씩 돌며 방향마다 SCAN_DWELL_MS 동안 불 찾기 */
static void do_scan(void)
{
  uint32_t now = HAL_GetTick();
  pi_fire_view_t v;

  if (entry) {
    entry = 0;
    scan_step = 0;
    scan_turning = 0;
    dwell_t0 = now;
    mlog("look around: %d x %d deg", SCAN_STEPS, SCAN_STEP_DEG);
  }

  if (scan_turning) {
    if (nav_done()) { scan_turning = 0; dwell_t0 = HAL_GetTick(); }
    return;
  }

  /* 멈추고 SETTLE_MS 지난 뒤 찍힌 사진에서 불(FIRE/SUSPECT)이 보이면 조준하러 */
  if (fire_since(&v, dwell_t0 + SETTLE_MS) && is_fire_like(&v)) {
    mlog("%s at x=%d size=%u (scan %d/%d)", v.status == PI_FIRE_FIRE ? "FIRE" : "SUSPECT",
         v.x, v.size, scan_step + 1, SCAN_STEPS);
    aim_turns = 0; approach_steps = 0; sprays = 0;
    enter(MS_AIM);
    return;
  }

  if (now - dwell_t0 >= SETTLE_MS + SCAN_DWELL_MS) {
    scan_step++;
    if (scan_step >= SCAN_STEPS) {           /* 한 바퀴 다 봤는데 없음 → 다른 곳으로 */
      nav_get_pos(&scan_x, &scan_y);
      enter(MS_EXPLORE);
      return;
    }
    act_turn(SCAN_STEP_DEG);
    scan_turning = 1;
  }
}

/* EXPLORE: 마지막 둘러본 곳에서 SCAN_EVERY_CM만큼 갈 때까지 조금씩 전진 */
static void do_explore(void)
{
  pi_fire_view_t v;

  if (entry) {
    entry = 0;
    float x, y;
    nav_get_pos(&x, &y);
    float dx = x - scan_x, dy = y - scan_y;
    int traveled = (int)sqrtf(dx * dx + dy * dy);
    int remain = SCAN_EVERY_CM - traveled;
    if (remain < 10) { enter(MS_SCAN); return; }

    int f = pi_front_mm();
    int step;
    if (f == PI_DIST_UNKNOWN)   step = (remain < UNKNOWN_STEP_CM) ? remain : UNKNOWN_STEP_CM;
    else if (f == PI_DIST_OPEN) step = remain;
    else {
      step = (f - AVOID_MM) / 10;                 /* 막히기 직전까지만 */
      if (step > remain) step = remain;
    }
    if (step < 10) { enter(MS_AVOID); return; }   /* 앞에 공간이 없음 */
    nav_get_pos(&step_x, &step_y);
    act_drive(step);
    return;
  }

  /* 가는 도중: 앞이 막히면 피하기 */
  if (moving && front_blocked(AVOID_MM)) {
    stop_all();
    mlog("obstacle ahead (front %d mm)", pi_front_mm());
    enter(MS_AVOID);
    return;
  }
  /* 가는 도중 정면 카메라에 확실한 불(FIRE)이 보이면 바로 멈추고 조준 */
  if (moving && fire_since(&v, st_t0) && v.status == PI_FIRE_FIRE && v.x != 0x7FFF) {
    stop_all();
    mlog("FIRE seen while driving (x=%d)", v.x);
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
      enter(MS_AVOID);
      return;
    }
    avoid_count = 0;                         /* 앞으로 갔으니 "갇힘" 카운트 초기화 */
    entry = 1;                               /* 남은 거리 다시 계산해서 계속 (다 갔으면 SCAN) */
  }
}

/* AVOID: 멈추고 잠깐 기다린 뒤(LiDAR 새 값), 가장 넓은 구역 쪽으로 회전 */
static void do_avoid(void)
{
  uint32_t now = HAL_GetTick();

  if (entry) {
    entry = 0;
    stop_all();
    avoid_turned = 0;
    if (++avoid_count > AVOID_MAX) { mission_stop("stuck (no free direction)"); return; }
    return;
  }

  if (!avoid_turned) {
    if (now - st_t0 < SETTLE_MS) return;     /* 멈춘 뒤의 LiDAR 값으로 판단 */

    /* 구역 1~7(앞 제외) 중 가장 먼 곳. 뒤쪽은 살짝 손해를 줘서 되도록 앞쪽 방향을 고름 */
    int best = -1, best_score = -100000;
    for (int i = 1; i < 8; i++) {
      int d = pi_zone_mm(i);
      if (d == PI_DIST_UNKNOWN) continue;
      int score = d - ((i == 4) ? 400 : (i == 3 || i == 5) ? 200 : 0);
      if (score > best_score) { best_score = score; best = i; }
    }
    int angle;
    if (best < 0) angle = (rand() & 1) ? 135 : -135;      /* 구역 정보가 없으면 크게 돌아보기 */
    else          angle = norm180(-45 * best);            /* 구역 i = 앞에서 시계 방향 45°·i → 왼쪽 + 기준으로 */
    angle += (rand() % (2 * AVOID_JITTER_DEG + 1)) - AVOID_JITTER_DEG;
    mlog("avoid: zone %d (%d mm) -> turn %d deg", best, best >= 0 ? pi_zone_mm(best) : -1, angle);
    act_turn(angle);
    avoid_turned = 1;
    return;
  }

  if (nav_done()) enter(MS_EXPLORE);         /* 앞이 아직 막혀 있으면 EXPLORE가 다시 AVOID로 보냄 */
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

  if (fire_since(&v, nav_done_tick + SETTLE_MS) && is_fire_like(&v)) {
    last_fire_seen = now;
    int angle = (int)(-(float)v.x * (CAM_HFOV_DEG / 2.0f) / 1000.0f);   /* x + = 오른쪽 → 오른쪽 회전 = - */
    if ((angle > AIM_TOL_DEG || angle < -AIM_TOL_DEG) && aim_turns < AIM_MAX_TURNS) {
      aim_turns++;
      act_turn(angle);
    } else {
      enter(MS_APPROACH);
    }
    return;
  }

  if (now - last_fire_seen > FIRE_LOST_MS) {
    mlog("fire lost");
    enter(MS_SCAN);
  }
}

/* APPROACH: 한 번에 최대 APPROACH_STEP_CM, 물 닿는 거리(SPRAY_DIST_MM)까지 */
static void do_approach(void)
{
  if (entry) {
    entry = 0;
    pi_fire_view_t v;
    int f = pi_front_mm();
    uint8_t close_by_size = pi_fire_read(&v) && v.size != 0xFFFF && v.size >= FIRE_CLOSE_SIZE;
    uint8_t close_by_lidar = (f != PI_DIST_UNKNOWN && f != PI_DIST_OPEN && f <= SPRAY_DIST_MM);

    if (close_by_lidar || close_by_size || approach_steps >= APPROACH_MAX_STEPS) {
      mlog("in range (front %d mm, size %u)", f, pi_fire_read(&v) ? v.size : 0);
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
    act_drive(step);
    return;
  }

  if (moving && front_blocked(SPRAY_DIST_MM + 1)) {   /* 물 닿는 거리 도착 */
    stop_all();
    mlog("in range (front %d mm)", pi_front_mm());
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
    enter(MS_AVOID);
  }
}

/* SPRAY: 물이 있으면 SPRAY_MS 동안 뿌림 */
static void do_spray(void)
{
  if (entry) {
    entry = 0;
    if (pump_spray(SPRAY_MS) != 0) { go_refill(); return; }   /* 물 없음 */
    sprays++;
    mlog("spray %d/%d (%d ms)", sprays, SPRAY_MAX, SPRAY_MS);
    return;
  }
  if (!pump_is_on()) {
    if (!pump_has_water()) go_refill();      /* 뿌리다가 물이 떨어짐 */
    else enter(MS_CHECK);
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
    enter(MS_AVOID);
#endif
  }
}

/* GOTO: nav.c의 귀소 기능으로 이동. 앞이 막히면 멈춰서 기다렸다가 다시 경로 계산 */
static void do_goto(void)
{
  uint32_t now = HAL_GetTick();

  if (entry) {
    entry = 0;
    goto_blocked = 0;
    UART_HandleTypeDef *prev = console_get();
    console_set(console_reply_uart());
    if (goto_home) nav_go_home();
    else           nav_go_to(goto_x, goto_y);
    console_set(prev);
    moving = 1;
    return;
  }

  if (goto_blocked) {
    if (now - blocked_t0 > BLOCKED_GIVEUP_MS) { mission_stop("path blocked"); return; }
    if (front_blocked(AVOID_MM + 100)) clear_t0 = now;
    else if (now - clear_t0 > BLOCKED_CLEAR_MS) entry = 1;   /* 뚫렸음 → 지금 위치에서 다시 출발 */
    return;
  }

  /* 앞이 막혔는데 그 장애물이 목표보다 가까울 때만 "길 막힘" (집 뒤에 있는 벽·급수대는 무시) */
  int f = pi_front_mm();
  if (moving && speed_moving_forward() && f != PI_DIST_UNKNOWN && f < AVOID_MM &&
      nav_goal_dist() * 10.0f > (float)(f - 50)) {
    stop_all();
    goto_blocked = 1;
    blocked_t0 = clear_t0 = now;
    mlog("path blocked (front %d mm) - waiting", pi_front_mm());
    return;
  }

  if (nav_done()) {
    float d = nav_goal_dist();
    if (d > GOTO_OK_CM && goto_tries < GOTO_RETRY) { goto_tries++; entry = 1; return; }
    mlog("arrived (%d cm off)", (int)d);
    enter(goto_next);
  }
}

/* REFILL: 집(급수대)에서 물이 REFILL_STABLE_MS 동안 계속 감지될 때까지 기다림 */
static void do_refill(void)
{
  uint32_t now = HAL_GetTick();
  if (entry) {
    entry = 0;
    water_t0 = 0;
    mlog("at base: please refill water");
  }
  if (!pump_has_water()) { water_t0 = 0; return; }
  if (water_t0 == 0) water_t0 = now;
  if (now - water_t0 < REFILL_STABLE_MS) return;

  if (fire_saved) {
    mlog("refilled -> back to fire at x=%d y=%d cm", (int)fire_x, (int)fire_y);
    start_goto(fire_x, fire_y, 0, MS_SCAN);  /* 도착하면 둘러봐서 불을 다시 찾음 */
  } else {
    enter(MS_SCAN);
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
  if (s == MS_SPRAY || s == MS_CHECK)        s = MS_CHECK;    /* 다시 뿌리지 말고 확인부터 */
  else if (s == MS_CONFIRM || s == MS_APPROACH) s = MS_AIM;
  else if (s == MS_EXPLORE)                  s = MS_AVOID;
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
  scan_x = scan_y = 0;
  fires_out = 0; sprays = 0; avoid_count = 0; fire_saved = 0;
  co_base = env_co_raw();
  st = MS_OFF;
  mlog("MISSION START (home = here, water %s, co raw %u)", pump_has_water() ? "OK" : "EMPTY", co_base);
  enter(MS_SCAN);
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
    case MS_SCAN:     do_scan();     break;
    case MS_EXPLORE:  do_explore();  break;
    case MS_AVOID:    do_avoid();    break;
    case MS_AIM:      do_aim();      break;
    case MS_APPROACH: do_approach(); break;
    case MS_CONFIRM:  do_confirm();  break;
    case MS_SPRAY:    do_spray();    break;
    case MS_CHECK:    do_check();    break;
    case MS_GOTO:     do_goto();     break;
    case MS_REFILL:   do_refill();   break;
    case MS_PAUSE:    do_pause();    break;
    case MS_DONE:     mission_stop(fires_out ? "complete: fire out, back home" : "done"); break;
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
  if (st == MS_SCAN) printf(" %d/%d", scan_step + 1, SCAN_STEPS);
  printf(" | fires out=%d sprays=%d", fires_out, sprays);
  if (fire_saved) printf(" | fire at x=%d y=%d", (int)fire_x, (int)fire_y);
  printf(" | front=");
  int f = pi_front_mm();
  if (f == PI_DIST_UNKNOWN) printf("--");
  else if (f == PI_DIST_OPEN) printf("clear");
  else printf("%dmm", f);
  printf("\r\n");
}
