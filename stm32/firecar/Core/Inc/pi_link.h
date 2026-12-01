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
void pi_link_print_packets(void);            /* P 명령 */
void pi_link_print_status(void);             /* ? 명령의 pi 줄 */

#endif /* PI_LINK_H */
