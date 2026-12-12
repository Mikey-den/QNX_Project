/*
 * lane_log.c - 프레임마다 CSV 한 줄 (설명은 lane_log.h)
 */
#include <errno.h>
#include <math.h>
#include <string.h>
#include "lane_path.h"
#include "lane_log.h"

FILE *lane_log_open(const char *opt_log)
{
    FILE *log = fopen(opt_log, "w");
    if (!log) {
        fprintf(stderr, "[lane] 기록 파일 %s 열기 실패: %s\n", opt_log, strerror(errno));
        return NULL;
    }
        fprintf(log, "frame,t_ms,mode,valid,est,pairs,ypts,wpts,n,e,head,steer,speed,conf,proc_ms,floor,lane");
        for (int b = 0; b < LANE_BANDS; b++) fprintf(log, ",y%d", b);
        for (int b = 0; b < LANE_BANDS; b++) fprintf(log, ",w%d", b);
        for (int b = 0; b < LANE_BANDS; b++) fprintf(log, ",c%d", b);
        fprintf(log, ",integ,motion\n");
    return log;
}

void lane_log_row(FILE *log, uint32_t frame_no, double t_ms, const lane_result_t *r, const float c[LANE_BANDS],
                  const lane_cmd_t *cmd, int speed, float proc_ms, int fl, const char *lane_nm)
{
    fprintf(log, "%u,%.1f,%s,%d,%d,%d,%d,%d,%d,%.4f,%.4f,%.4f,%d,%.3f,%.2f,%d,%s", frame_no,
            t_ms, mode_name[cmd->mode], r->valid, r->estimated, r->observed_pairs,
            r->yellow_points, r->white_points, cmd->n, cmd->e, cmd->head, cmd->steer, speed, cmd->conf, proc_ms, fl,
            lane_nm);
    const float *arr[3] = { r->yellow_x, r->white_x, c };
    for (int k = 0; k < 3; k++)
        for (int b = 0; b < LANE_BANDS; b++) {
            float v = (r->bands_ok || k == 2) ? arr[k][b] : NAN;
            if (isfinite(v)) fprintf(log, ",%.1f", v); else fprintf(log, ",");
        }
    fprintf(log, ",%.4f,%.2f\n", cmd->integ, cmd->motion);
    if (frame_no % 30 == 0) fflush(log);
}

void lane_log_close(FILE *log) { if (log) fclose(log); }
