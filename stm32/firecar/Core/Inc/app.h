/* app.h: 부팅 순서와 메인 루프 (main.c에서 부름)
 * main.c에 있던 코드를 기능별로 나눈 파일 (동작은 그대로) */
#ifndef APP_H
#define APP_H

#include "main.h"

void app_init(void);   /* main.c USER CODE 2에서 한 번 */
void app_loop(void);   /* main.c while(1) 안에서 계속 */

#endif /* APP_H */
