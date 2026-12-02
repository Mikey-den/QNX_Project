/*
 * gpio_hw.h - Raspbot GPIO 센서 (rpi_gpio 텍스트 인터페이스 /dev/gpio/N)
 */
#ifndef GPIO_HW_H
#define GPIO_HW_H

/* 핀 번호 (BCM). RPI_SETUP_NOTES.md §7 확장보드 실크스크린 기준 */
#define PIN_US_TRIG     23
#define PIN_US_ECHO     24
#define PIN_LINE_X1     22
#define PIN_LINE_X2     27
#define PIN_LINE_X3     17
#define PIN_LINE_X4      4
#define PIN_IR_LEFT      9      /* 부팅 시 SPI0 로 잡혀 있음 -> -i 옵션일 때만 입력으로 바꿈 */
#define PIN_IR_RIGHT    10
#define IR_ACTIVE_LEVEL  0      /* 장애물 있을 때 GPIO 값 (미확인) */

int    gpio_hw_init(int use_ir);
double gpio_hw_ultrasonic_cm(void);   /* 2~400cm (400 = 반사 없음, 앞이 비어 있음), -1 = 센서 이상. 최대 약 35ms */
int    gpio_hw_line_raw(int idx);     /* X1~X4 (0~3) 의 GPIO 값 0/1, -1 = 읽기 실패 */
int    gpio_hw_ir(int idx);           /* 0=왼쪽 1=오른쪽: 1 = 장애물, -1 = 사용 안 함/실패 */

#endif
