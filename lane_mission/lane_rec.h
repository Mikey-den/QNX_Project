/* lane_rec - 주행 영상 저장 (lane_mission 이 본 카메라 프레임을 JPEG 파일로) */
#ifndef LANE_REC_H
#define LANE_REC_H
#include <stdint.h>

/* dir 에 "프레임번호.jpg" 로 저장 (프레임번호 = CSV 의 frame 열). fps = 초당 저장 장수.
 * 실패하면 -1 (주행에는 영향 없음) */
int  lane_rec_start(const char *dir, int fps);
/* 매 프레임 호출. 저장할 차례면 복사만 하고 바로 돌아온다 (인코딩·쓰기는 낮은 우선순위 스레드) */
void lane_rec_offer(const uint8_t *rgb, int w, int h, int stride, uint32_t frame_no, uint64_t stamp_ns);
void lane_rec_stop(void);   /* 남은 프레임을 쓰고 끝낸 장수 출력 */

#endif
