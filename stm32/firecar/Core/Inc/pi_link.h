/* pi_link.h: Raspberry Pi 센서 패킷 수신 (선·LiDAR·불)
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */
#ifndef PI_LINK_H
#define PI_LINK_H

#include "main.h"

/* ---- Raspberry Pi 센서 패킷 수신 (docs/line_packet.md, lidar_packet.md, fire.md) ----
 * 텍스트 명령은 ASCII(0x7F 이하)라서 0xC3으로 시작하지 않음 → 0xC3이 오면 패킷으로 보고 따로 모음 */
#define PKT_SYNC           0xC3
#define PKT_MAX_LEN        69            /* 가장 긴 패킷 = LiDAR v3 */

/* 패킷 하나를 조립하는 칸 (UART 통로마다 하나씩) */
typedef struct {
  uint8_t buf[PKT_MAX_LEN];   /* 조립 중인 Pi 패킷 (바이너리) */
  uint8_t len;                /* 지금까지 모은 바이트 수 (0이면 패킷 아님) */
  uint8_t need;               /* 이 패킷의 전체 길이 */
} pkt_rx_t;

void pi_link_feed(pkt_rx_t *p, uint8_t b);   /* 1바이트 넣기 (0xC3이 왔거나 조립 중일 때) */
int  pi_link_ok(void);                       /* 최근 0.5초 안에 정상 패킷이 있었나 (watchdog) */
uint32_t pi_link_errors(void);               /* 깨진 패킷 수 (CRC + 형식). 늘면 패킷 경계가 어긋난 것 */
void pi_link_print_packets(void);            /* P 명령 */
void pi_link_print_status(void);             /* ? 명령의 pi 줄 */

/* ---- 자율주행(mission.c)이 쓰는 값 ---- */
#define PI_DIST_OPEN       9999          /* 거리 값: 장애물 없음(뚫려 있음) */
#define PI_DIST_UNKNOWN    (-1)          /* 거리 값: 모름 (데이터 없음·오래됨) */

/* 불 상태 (Pi fire 패킷의 status) */
#define PI_FIRE_FIRE       0
#define PI_FIRE_NO_FIRE    1
#define PI_FIRE_SUSPECT    2
#define PI_FIRE_NO_FRAME   3

typedef struct {
  uint8_t  status;           /* PI_FIRE_... */
  int16_t  x;                /* 화면 가로 위치 -1000 왼쪽 ~ +1000 오른쪽 (없으면 0x7FFF) */
  uint16_t size;             /* 화면에서 불 크기 0~1000 (없으면 0xFFFF) */
  uint16_t seq;              /* 패킷 번호 (새 결과인지 구분) */
  uint32_t frame_tick;       /* 이 결과의 카메라 사진이 찍힌 시각 (STM32 시계 기준, 추정) */
} pi_fire_view_t;

int     pi_front_mm(void);                     /* 차 폭 통로 안 앞쪽 거리 [mm], PI_DIST_OPEN / PI_DIST_UNKNOWN */
int     pi_zone_mm(int i);                     /* 8구역 거리 [mm]: 0 앞, 1 앞오른쪽, 2 오른쪽 ... 7 앞왼쪽 (시계 방향) */
uint8_t pi_fire_read(pi_fire_view_t *v);       /* 최신 불 결과. 1초 안에 받은 게 없으면 0 */

#endif /* PI_LINK_H */
