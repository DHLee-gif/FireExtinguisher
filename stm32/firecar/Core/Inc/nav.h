/* nav.h: ⑤ 판단 명령(T 회전, D 이동, G 귀소) + 오도메트리
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */
#ifndef NAV_H
#define NAV_H

#include "main.h"

#define DRIVE_MAX_CM       500           /* 한 번에 갈 수 있는 최대 거리 */
#define HOME_MAX_TRIES     3             /* 회전+직진을 최대 몇 번 반복해서 다시 조준할지 */

void    nav_turn(int angle);     /* T: 제자리에서 angle도 (+ 왼쪽, - 오른쪽) */
void    nav_drive(int cm);       /* D: cm만큼 직진 (- 후진) */
void    nav_go_home(void);       /* G: 집(출발점)으로 */
void    nav_go_to(float x, float y);   /* (x, y) 지점으로 (집 기준 좌표 [cm]) — 불 난 자리로 돌아갈 때 */
void    nav_go_to_tol(float x, float y, float tol_cm);   /* 위와 같고, tol_cm 안이면 도착 (경유지용) */
void    nav_get_pos(float *x, float *y);   /* 지금 위치 (집 기준 [cm]) */
float   nav_goal_dist(void);     /* 마지막 G/이동 목표까지 남은 거리 [cm] */
void    nav_set_home(void);      /* O/Z: 지금 자리를 집으로 (위치 0, 방향 0) */
void    nav_cancel(void);        /* 회전·이동·귀소 모두 그만 */
uint8_t nav_busy(void);          /* 회전·이동·귀소 중 하나라도 진행 중인지 */
void    nav_update(void);        /* 메인 루프에서 계속: 회전 → 이동 → 위치 → 귀소 순서로 갱신 */
void    nav_print_status(void);  /* ? 명령의 pos 줄 */

#endif /* NAV_H */
