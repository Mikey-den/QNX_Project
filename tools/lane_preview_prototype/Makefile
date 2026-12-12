# team10 Raspbot 대시보드 서버
#
#  파이에서 직접:     make                 (카메라 헤더를 ./include/camera 에 복사해 둔 경우)
#                    make CAMERA=0        (카메라 헤더 없이: 카메라 기능만 비활성)
#  PC에서 크로스:     make CC="qcc -Vgcc_ntoaarch64le"
#                    (Git Bash 에서 먼저 source /c/Users/limki/qnx800/qnxsdp-env.sh)

CC      = gcc
CAMERA ?= 1
CFLAGS ?= -O2 -g
CFLAGS += -Wall -Wextra -std=gnu11 -D_QNX_SOURCE -I./include
LDLIBS  = -lsocket -lm

ifeq ($(CAMERA),1)
LDLIBS += -lcamapi
else
CFLAGS += -DNO_CAMERA
endif

SRCS = main.c motor.c sensors.c camera.c web.c lane_preview.c
BIN  = raspbot_dash

$(BIN): $(SRCS) robot.h lane_preview.h auto_guard.h
	$(CC) $(CFLAGS) -o $@ $(SRCS) $(LDLIBS)

clean:
	rm -f $(BIN)

.PHONY: clean
