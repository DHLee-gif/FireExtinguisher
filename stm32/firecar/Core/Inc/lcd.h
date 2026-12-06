/* lcd.h: 16x2 I2C LCD(PCF8574 백팩)에 지금 차 상태 표시
 * IMU와 같은 I2C1(PB8 SCL, PB9 SDA)에 연결. 주소는 시작할 때 자동으로 찾음 (0x20~0x27, 0x38~0x3F) */
#ifndef LCD_H
#define LCD_H

#include "main.h"

void lcd_init(void);                   /* 시작할 때 한 번: LCD 찾기 + 초기화 + "booting" 표시. 없으면 조용히 꺼짐 */
void lcd_update(void);                 /* 메인 루프에서 계속: 바뀐 글자만 조금씩 씀 (주행을 오래 멈추지 않게) */
void lcd_message(const char *line1, const char *line2);   /* 부팅 중처럼 상태 대신 문구를 바로 띄울 때 */

#endif /* LCD_H */
