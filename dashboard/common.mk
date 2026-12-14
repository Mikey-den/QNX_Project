# dashboard - QNX recursive makefile (Momentics C 프로젝트). 결과: aarch64/o-le-g/raspbot_dash_g
#   파이에 올릴 때 이름은 ~/dashboard/raspbot_dash (dashboard/README.md)
ifndef QCONFIG
QCONFIG=qconfig.mk
endif
include $(QCONFIG)

NAME=raspbot_dash
USEFILE=

# 팀 공통 헤더 (rb_msg.h, rb_ipc.h, rb_config.h)
EXTRA_INCVPATH += $(PROJECT_ROOT)/../common/include $(PROJECT_ROOT)/include
CCFLAGS += -Wall -Wextra -std=gnu11 -D_QNX_SOURCE
LIBS += socket camapi

include $(MKFILES_ROOT)/qmacros.mk
ifndef QNX_INTERNAL
QNX_INTERNAL=$(PROJECT_ROOT)/.qnx_internal.mk
endif
include $(QNX_INTERNAL)

include $(MKFILES_ROOT)/qtargets.mk
OPTIMIZE_TYPE_g=none
OPTIMIZE_TYPE=$(OPTIMIZE_TYPE_$(filter g, $(VARIANTS)))
