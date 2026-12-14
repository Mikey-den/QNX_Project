/*
 * lane_log.h - 프레임마다 CSV 한 줄 (-l 파일, 튜닝·재생 분석용. 열 설명은 tools/replay/README.md)
 */
#ifndef LANE_LOG_H
#define LANE_LOG_H

#include <stdio.h>
#include "lane_preview.h"
#include "lane_ctrl.h"

FILE *lane_log_open(const char *path);      /* 머리줄까지 씀. 실패하면 NULL (주행에는 영향 없음) */
void  lane_log_row(FILE *log, uint32_t frame_no, double t_ms, const lane_result_t *r, const float c[LANE_BANDS],
                   const lane_cmd_t *cmd, int speed, float proc_ms, int floor_luma, const char *lane_name);
void  lane_log_close(FILE *log);

#endif
