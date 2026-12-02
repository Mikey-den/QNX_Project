/* Lifecycle based on QNX sf-camera-examples-0.3.0 camera_example1_callback.
 * Original example Copyright (c) 2024 BlackBerry Limited, Apache-2.0.
 * This independent adapter uses the public QNX Camera API. */
#include "camera_capture.h"
#include <stdio.h>
#include <string.h>
static void deliver(camera_handle_t h, camera_buffer_t *b, void *arg) {
    (void)h;
    camera_capture_t *c = arg;
    c->sink(b, c->context);
}
static void status(camera_handle_t h, camera_devstatus_t s, uint16_t extra, void *arg) {
    (void)h; (void)arg;
    fprintf(stderr, "camera_status=%d extra=%u\n", (int)s, extra);
}
int capture_open(camera_capture_t *c, unsigned unit, capture_sink_t sink, void *context) {
    memset(c, 0, sizeof(*c));
    c->handle = CAMERA_HANDLE_INVALID; c->sink = sink; c->context = context;
    return camera_open((camera_unit_t)unit, CAMERA_MODE_RO, &c->handle);
}
int capture_start(camera_capture_t *c) {
    int e = camera_start_viewfinder(c->handle, deliver, status, c);
    if (e == CAMERA_EOK) c->streaming = 1;
    return e;
}
int capture_close(camera_capture_t *c) {
    int result = CAMERA_EOK;
    if (c->streaming) {
        result = camera_stop_viewfinder(c->handle);
        fprintf(stderr, "camera_stop_viewfinder=%d\n", result);
        c->streaming = 0;
    }
    if (c->handle != CAMERA_HANDLE_INVALID) {
        int e = camera_close(c->handle);
        fprintf(stderr, "camera_close=%d\n", e);
        if (result == CAMERA_EOK) result = e;
        c->handle = CAMERA_HANDLE_INVALID;
    }
    return result;
}
