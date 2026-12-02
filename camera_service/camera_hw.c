/*
 * camera_hw.c - QNX Camera API (dashboard/camera.c 에서 옮겨 옴)
 *
 *   camera_open -> CREATEWINDOW=0 (화면 창 안 만듦) -> camera_start_viewfinder(콜백)
 *   콜백에서 원본(NV12 2304x1296 등)을 out_w x out_h RGB888 로 최근접 축소하고,
 *   rotate180 이면 동시에 180° 돌린다. 축소 전 변환이 아니라 출력 픽셀만 계산하므로 가볍다.
 *
 * 지원 형식: NV12(IMX708), YCBYCR(유닛 1 시뮬레이터), RGB8888/BGR8888
 */
#include <camera/camera_api.h>
#include "rb_ipc.h"
#include "camera_hw.h"

static camera_handle_t   handle = CAMERA_HANDLE_INVALID;
static camera_frame_cb_t frame_cb;
static int  out_w, out_h, rot;
static uint8_t *out_buf;
static char err[96];
static int  src_w, src_h, src_type;

static inline uint8_t clamp8(int v) { return v < 0 ? 0 : v > 255 ? 255 : (uint8_t)v; }

static inline void yuv2rgb(int y, int u, int v, uint8_t *o)
{
    int c = y - 16, d = u - 128, e = v - 128;
    if (c < 0) c = 0;
    o[0] = clamp8((298 * c + 409 * e + 128) >> 8);
    o[1] = clamp8((298 * c - 100 * d - 208 * e + 128) >> 8);
    o[2] = clamp8((298 * c + 516 * d + 128) >> 8);
}

void camera_hw_nv12_to_rgb(const uint8_t *src, int sw, int sh, int ystride,
                           size_t uv_offset, int uv_stride,
                           uint8_t *out, int ow, int oh, int rotate180)
{
    for (int oy = 0; oy < oh; oy++) {
        int sy = oy * sh / oh;
        if (rotate180) sy = sh - 1 - sy;
        const uint8_t *row = src + (size_t)sy * ystride;
        const uint8_t *uvrow = src + uv_offset + (size_t)(sy / 2) * uv_stride;
        uint8_t *o = out + (size_t)oy * ow * 3;
        for (int ox = 0; ox < ow; ox++, o += 3) {
            int sx = ox * sw / ow;
            if (rotate180) sx = sw - 1 - sx;
            const uint8_t *uv = uvrow + (sx & ~1);
            yuv2rgb(row[sx], uv[0], uv[1], o);
        }
    }
}

static void vf_callback(camera_handle_t h, camera_buffer_t *b, void *arg)
{
    (void)h; (void)arg;
    uint64_t stamp = rb_now_ns();
    const uint8_t *src = b->framebuf;
    int sw, sh, stride;
    if (b->frametype == CAMERA_FRAMETYPE_NV12 && src) {
        const camera_frame_nv12_t *d = &b->framedesc.nv12;
        src_w = (int)d->width; src_h = (int)d->height; src_type = b->frametype;
        camera_hw_nv12_to_rgb(src, (int)d->width, (int)d->height, (int)d->stride,
                              (size_t)d->uv_offset, (int)d->uv_stride, out_buf, out_w, out_h, rot);
        err[0] = 0;
        frame_cb(out_buf, out_w, out_h, stamp);
        return;
    }
    switch (b->frametype) {
    case CAMERA_FRAMETYPE_NV12:
        sw = b->framedesc.nv12.width; sh = b->framedesc.nv12.height; stride = b->framedesc.nv12.stride; break;
    case CAMERA_FRAMETYPE_YCBYCR:
        sw = b->framedesc.ycbycr.width; sh = b->framedesc.ycbycr.height; stride = b->framedesc.ycbycr.stride; break;
    case CAMERA_FRAMETYPE_RGB8888:
    case CAMERA_FRAMETYPE_BGR8888:
        sw = b->framedesc.rgb8888.width; sh = b->framedesc.rgb8888.height; stride = b->framedesc.rgb8888.stride; break;
    default:
        snprintf(err, sizeof(err), "지원 안 하는 프레임 형식 %d", b->frametype);
        return;
    }
    if (!src || sw <= 0 || sh <= 0)
        return;
    src_w = sw; src_h = sh; src_type = b->frametype;

    for (int oy = 0; oy < out_h; oy++) {
        int sy = oy * sh / out_h;
        if (rot) sy = sh - 1 - sy;
        const uint8_t *row = src + (size_t)sy * stride;
        uint8_t *o = out_buf + (size_t)oy * out_w * 3;
        for (int ox = 0; ox < out_w; ox++, o += 3) {
            int sx = ox * sw / out_w;
            if (rot) sx = sw - 1 - sx;
            switch (b->frametype) {
            case CAMERA_FRAMETYPE_NV12: {
                const uint8_t *uv = src + b->framedesc.nv12.uv_offset +
                                    (size_t)(sy / 2) * b->framedesc.nv12.uv_stride + (sx & ~1);
                yuv2rgb(row[sx], uv[0], uv[1], o);
                break;
            }
            case CAMERA_FRAMETYPE_YCBYCR: {
                const uint8_t *p = row + (sx & ~1) * 2;
                yuv2rgb(p[(sx & 1) ? 2 : 0], p[1], p[3], o);
                break;
            }
            case CAMERA_FRAMETYPE_RGB8888: {              /* 메모리 B,G,R,A */
                const uint8_t *p = row + sx * 4;
                o[0] = p[2]; o[1] = p[1]; o[2] = p[0];
                break;
            }
            default: {                                    /* BGR8888: 메모리 R,G,B,A */
                const uint8_t *p = row + sx * 4;
                o[0] = p[0]; o[1] = p[1]; o[2] = p[2];
                break;
            }
            }
        }
    }
    err[0] = 0;
    frame_cb(out_buf, out_w, out_h, stamp);
}

static void status_callback(camera_handle_t h, camera_devstatus_t s, uint16_t extra, void *arg)
{
    (void)h; (void)extra; (void)arg;
    if (s == CAMERA_STATUS_DISCONNECTED)
        snprintf(err, sizeof(err), "카메라 연결 끊김");
}

int camera_hw_start(int unit, int w, int h, int rotate180, camera_frame_cb_t cb)
{
    char node[32];
    snprintf(node, sizeof(node), "/dev/sensor/camera%d", unit);
    if (access(node, F_OK) != 0) {
        snprintf(err, sizeof(err), "%s 없음 (카메라 미인식 - 교체 후 재부팅했는지?)", node);
        return ENOENT;
    }
    out_w = w; out_h = h; rot = rotate180; frame_cb = cb;
    if (!out_buf && !(out_buf = malloc((size_t)w * h * 3)))
        return ENOMEM;

    camera_unit_t u = (camera_unit_t)(CAMERA_UNIT_1 + unit - 1);
    int rc = camera_open(u, CAMERA_MODE_RW, &handle);
    if (rc != CAMERA_EOK)
        rc = camera_open(u, CAMERA_MODE_RO, &handle);
    if (rc != CAMERA_EOK) {
        snprintf(err, sizeof(err), "camera_open(유닛 %d) 실패: %s", unit, strerror(rc));
        handle = CAMERA_HANDLE_INVALID;
        return rc;
    }
    camera_set_vf_property(handle, CAMERA_IMGPROP_CREATEWINDOW, 0);
    rc = camera_start_viewfinder(handle, vf_callback, status_callback, NULL);
    if (rc != CAMERA_EOK) {
        snprintf(err, sizeof(err), "camera_start_viewfinder 실패: %s", strerror(rc));
        camera_close(handle);
        handle = CAMERA_HANDLE_INVALID;
        return rc;
    }
    err[0] = 0;
    return 0;
}

void camera_hw_stop(void)
{
    if (handle == CAMERA_HANDLE_INVALID)
        return;
    camera_stop_viewfinder(handle);
    camera_close(handle);
    handle = CAMERA_HANDLE_INVALID;
}

const char *camera_hw_error(void) { return err; }

void camera_hw_source(int *w, int *h, int *type)
{
    *w = src_w; *h = src_h; *type = src_type;
}
