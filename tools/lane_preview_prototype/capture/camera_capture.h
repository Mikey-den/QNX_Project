#ifndef CAMERA_CAPTURE_H
#define CAMERA_CAPTURE_H
#include <camera/camera_api.h>

/* Buffer and pixels are borrowed, valid only during sink(). Copy before returning
 * if another thread/process needs them. A slow sink can drop frames. No motors,
 * GPIO, I2C commands, window/configuration changes or lane processing here. */
typedef void (*capture_sink_t)(const camera_buffer_t *, void *);
typedef struct {
    camera_handle_t handle;
    int streaming;
    capture_sink_t sink;
    void *context;
} camera_capture_t;
int capture_open(camera_capture_t *, unsigned unit, capture_sink_t, void *);
int capture_start(camera_capture_t *);
int capture_close(camera_capture_t *); /* stop then close; safe after open failure */
#endif
