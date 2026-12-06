

/*
 * My_ARM_I2C_LCD_V2_1.h
 *
 *       송 명 규
 *    010-24-24398
 *  mgsong@hanmail.net
 *
 * v1.0 == 2022, 12, 30 = 최초작성
 * v1.1 == 2023, 09, 12 = 추가
 * v1.2 == 2024, 01, 22 = h, c 통합
 * v2.0 == 2024, 01, 25 = 기능 대폭 보강 및 추가
 * v2.1 == 2025, 01, 17 = 함수명 및 선언 정의명 수정 = AIOT 1기
 * V2.2 == 2025, 03, 27 = LCD test Func 추가 = AIOT 2기
 * V2.4 == 2025, 10, 15 = I2C SCANNer 추가 = AIOT 6기
 * V2.6 == 2026, 04, 22 = RTOS용으로 통합 == AIOT 9기
 *
     // 참고로 I2C 칩 어드레스
     // PCF8574   = 0x4E
     // PCF8574AT = 0x3F
     // PCF8574T  = 0x27
 */


#ifndef __MY_LIB_I2C_LCD__
#define __MY_LIB_I2C_LCD__


// i2c LCD define
#define F446RE   1
#define I2C1_en  2
#define Char_LCD_User_Font_i2c 3



// 2025, 03, 27추가 = AIOT 2기
#if F446RE
  #include "stm32f4xx_hal.h"
#elif F103RB
  #include "stm32f1xx_hal.h"  // F103, F시리즈
#elif L152RE
  #include "stm32l1xx_hal.h"    //L152/151/162 시리즈
#endif

#if I2C1_en // 2025, 04, 15 = AIOT 2기생 추가
   extern I2C_HandleTypeDef hi2c1;  // change your handler here accordingly
#elif I2C2_en
   extern I2C_HandleTypeDef hi2c2;  // change your handler here accordingly
#elif I2C3_en
   extern I2C_HandleTypeDef hi2c3;  // change your handler here accordingly
#endif

#define SLAVE_ADDRESS_LCD  0x4e //0x4E   // change this according to ur setup

// 2025, 11, 19 추가 == LCD 2개 사용하기
#define LCD2 0x4C     // A0 == GND에 연결

void lcd_init_i2c(void);   // initialize lcd
void lcd_send_cmd_i2c(char cmd);  // send command to the lcd
void lcd_send_data_i2c(char data);  // send data to the lcd
void lcd_send_string_i2c(char *str);  // send string to the lcd
void lcd_put_cur_i2c(int row, int col);  // put cursor at the entered position row (0 or 1), col (0-15);
void lcd_clear_i2c(void);


// AIOT 6기 추가 == 2025, 10, 15

typedef struct
{
  uint8_t ret; // i2c scanner buf
  uint8_t de_see[10];
  const uint8_t *Start_MSG;
  const uint8_t *end_MSG;
  uint8_t ic_buf[25];
  uint8_t lcd_ch;
} __I2C_Value__;
extern __I2C_Value__ i2c_d;
extern __I2C_Value__ *i2c_buf;


/*
 // 차후 검토 후 수정 예쩡 = 함수 포인터 나 typedef로 수정하는거 검토
typedef void (*lcd_send_cmd)(char cmd);
lcd_send_cmd lcd_send_cmd_i2c = lcd_send_cmd;
*/

// lcd Control Command == 2014, 01, 25 추가
typedef enum LCD_COMMAND_i2c
{
  // lcd all clear
  CLR_i2c  = 0x01,  // lcd clr

  // display move = rr / ll
  L_MV_i2c = 0x18,
  R_MV_i2c = 0x1c,

  //curser move == rr / LL
  CUR_R_MV_i2c = 0x14,
  CUR_L_MV_i2c = 0x10,

  // entry move == rr/ll
  ENT_L_MV_i2c = 0x05,  // 2025, 03, 27 수정 == AIOT 2기
  ENT_R_MV_i2c = 0x06, // default == auto rr move
  ENT_STOP_i2c = 0x07,

  //curser
  CUR_HOME_i2c = 0x02,
  CUR_ON_i2c   = 0x0f,
  CUR_OFF_i2c  = 0x0c,   // 0x0d

  //display
  DIS_ON_i2c   = 0x0c,   // display all on, cirser off
  DIS_OFF_i2c  = 0x0b,

  // lcd Line Home
  DIS_1_HOME_i2c = 0x80,
  DIS_2_HOME_i2c = 0xc0,
  DIS_3_HOME_i2c = 0x94,
  DIS_4_HOME_i2c = 0xd4,

  // lcd IF
  LCD_4_BIT_IF_i2c = 0x28,
  LCD_8_BIT_IF_i2c = 0x38
} LCD_COMMAND_i2c;
extern enum LCD_COMMAND_i2c  lcd_cmd_i2c;



#endif /* MY_LIB_I2C_LCD_MY_ARM_RTOS_I2C_LCD_LIB_V2_6_H_ */
