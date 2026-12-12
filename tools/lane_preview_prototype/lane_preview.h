#ifndef LANE_PREVIEW_H
#define LANE_PREVIEW_H
#include <stdint.h>
typedef struct lane_preview lane_preview_t;
typedef struct {
    int valid,points;
    int estimated,observed_pairs,yellow_points,white_points;
    float history_age_ms;
    float confidence,offset_normalized;
} lane_result_t;
void lane_rgb_hsv(unsigned char r,unsigned char g,unsigned char b,unsigned char hsv[3]);
lane_preview_t *lane_preview_create(int width,int height);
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
