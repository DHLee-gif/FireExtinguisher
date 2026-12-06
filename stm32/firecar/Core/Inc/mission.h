/* mission.h: ⑥ 자율 화재 진압 (M 명령)
 * 돌아다니기(LiDAR로 방향 고르기) → 불 발견 → 조준·접근 → 확인 → 물 뿌리기 → (물 부족하면 귀소·보충 후 복귀) → 집으로
 * + 앞 장애물 자동 정지 (자율주행이 아니어도 F·D 같은 수동 전진 중에 항상 동작) */
#ifndef MISSION_H
#define MISSION_H

#include "main.h"

void    mission_start(void);                 /* M 1: 지금 자리를 집으로 정하고 시작 */
void    mission_stop(const char *reason);    /* M 0 / S / 다른 수동 명령: 멈춤 */
uint8_t mission_active(void);
const char *mission_state_name(void);       /* 지금 단계 이름 ("OFF", "EXPLORE", "SPRAY" ...) */
uint8_t mission_going_home(void);           /* GOTO 중일 때 1: 집으로, 0: 불 난 자리로 */
void    mission_clear_path(void);            /* O·I로 집을 새로 정할 때: 기록한 경로 지우기 */
void    mission_go_home(void);               /* G: 장애물을 비켜 가며 집으로 (Pi 없으면 직선 귀소) */
void    mission_update(void);                /* 메인 루프에서 계속: 단계별 진행 */
void    mission_guard_update(void);          /* 메인 루프에서 계속: 전진 중 앞이 너무 가까우면 정지 */
void    mission_print_status(void);          /* ? 명령의 mission 줄 */

#endif /* MISSION_H */
