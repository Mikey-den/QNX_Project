/* tools/lane_preview_prototype/lane_preview.h (팀원 A) 의 복사본.
 * 통합(2026-12-02, C): 조향 제어에 쓰도록 띠별 좌표(band_y, yellow_x, white_x, center_x)를 결과에 추가.
 * 검출 알고리즘 자체는 A 의 것과 같다. A 쪽을 고치면 이 파일에도 반영할 것. */
#ifndef LANE_PREVIEW_H
#define LANE_PREVIEW_H
#include <stdint.h>
#define LANE_BANDS 24          /* 화면을 아래(0)부터 위(23)까지 24개 띠로 나눔 */
typedef struct lane_preview lane_preview_t;
typedef struct {
    int valid,points;
    int estimated,observed_pairs,yellow_points,white_points;
    float history_age_ms;
    float confidence,offset_normalized;
    /* 통합 추가: 띠 b 의 중심 y 좌표와 검출된 x 좌표 (없으면 NAN). bands_ok=0 이면 배열 무효 */
    int bands_ok;
    float band_y[LANE_BANDS], yellow_x[LANE_BANDS], white_x[LANE_BANDS], center_x[LANE_BANDS];
} lane_result_t;
void lane_rgb_hsv(unsigned char r,unsigned char g,unsigned char b,unsigned char hsv[3]);
lane_preview_t *lane_preview_create(int width,int height);
/* 통합: 1 = 노란선이 왼쪽 (바깥 차로, 기본), 0 = 노란선이 오른쪽 (안쪽 차로) */
void lane_preview_set_layout(lane_preview_t *p,int yellow_left);
void lane_preview_destroy(lane_preview_t *p);
/* Normalized upright-image TL,TR,BR,BL. Convex nondegenerate quadrilateral. */
int lane_preview_roi_valid(const float corners[8]);
int lane_preview_set_roi(lane_preview_t *p,const float corners[8]);
int lane_preview_source_point(const lane_preview_t *p,int x,int y,float *sx,float *sy);
/* Borrowed RGB input. Outputs each width*height*3 bytes, upright in the selected ROI/BEV coordinates.
 * Pure visualization: no IPC, motor or servo commands. Results reset each call; tracking history is retained until stale or ROI change. */
int lane_preview_process(lane_preview_t *p,const uint8_t *rgb,int width,int height,
                         int rotate180,uint8_t *mask_rgb,uint8_t *overlay_rgb,lane_result_t *result);
int lane_preview_process_at(lane_preview_t *p,const uint8_t *rgb,int width,int height,
                            int rotate180,uint8_t *mask_rgb,uint8_t *overlay_rgb,
                            lane_result_t *result,double timestamp_ms);
#endif
