/*
 * camera_hw.h - QNX Camera API 뷰파인더 -> 축소·회전 RGB888 프레임
 */
#ifndef CAMERA_HW_H
#define CAMERA_HW_H

#include <stdint.h>

/* 새 프레임이 준비될 때마다 호출됨 (카메라 라이브러리 스레드에서). rgb 는 w*h*3, 바로 세운 영상 */
typedef void (*camera_frame_cb_t)(const uint8_t *rgb, int w, int h, uint64_t stamp_ns);

/* unit: /dev/sensor/cameraN. rotate180: 카메라가 거꾸로 달린 경우 1. 실패 시 errno 류 값 */
int  camera_hw_start(int unit, int out_w, int out_h, int rotate180, camera_frame_cb_t cb);
void camera_hw_stop(void);
const char *camera_hw_error(void);
void camera_hw_source(int *w, int *h, int *type);   /* 마지막 원본 크기/형식 */

#endif
