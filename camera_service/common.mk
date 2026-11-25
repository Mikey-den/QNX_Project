# camera_service - QNX recursive makefile (Momentics C 프로젝트)
ifndef QCONFIG
QCONFIG=qconfig.mk
endif
include $(QCONFIG)

USEFILE=

# 팀 공통 헤더 (rb_msg.h, rb_ipc.h, rb_config.h)
EXTRA_INCVPATH += $(PROJECT_ROOT)/../common/include
CCFLAGS += -Wall -Wextra -std=gnu11
LIBS += camapi m

include $(MKFILES_ROOT)/qmacros.mk
ifndef QNX_INTERNAL
QNX_INTERNAL=$(PROJECT_ROOT)/.qnx_internal.mk
endif
include $(QNX_INTERNAL)

include $(MKFILES_ROOT)/qtargets.mk
OPTIMIZE_TYPE_g=none
OPTIMIZE_TYPE=$(OPTIMIZE_TYPE_$(filter g, $(VARIANTS)))
