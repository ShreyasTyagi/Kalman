APP = pulp_frontnet_kf

APP_CFLAGS  += -I$(CURDIR) -I$(CURDIR)/../../lib
APP_CFLAGS  += -Werror
APP_CFLAGS  += -g -O2 -fno-indirect-inlining -flto
APP_LDFLAGS += -g -Wl,--print-memory-usage -flto -lm

APP_SRCS += main.c frontnet_kf.c
APP_SRCS += ../../lib/debug.c ../../lib/soc.c ../../lib/time.c ../../lib/trace.c ../../lib/queue.c
APP_SRCS += ../../lib/uart.c
APP_SRCS += ../../lib/camera.c ../../lib/camera/himax.c ../../lib/cluster.c

APP_DIR := $(CURDIR)/../pulp-frontnet/app
APP_CFLAGS += -I$(APP_DIR)
APP_CFLAGS += -Wno-error=multichar -Wno-error=int-conversion -Wno-error=implicit-function-declaration
APP_CFLAGS += -Wno-error=incompatible-pointer-types -Wno-error=discarded-qualifiers -Wno-error=attributes

NETWORK_NAME = frontnet-160x32-bgaug
NETWORK_DIR = $(APP_DIR)/networks/$(NETWORK_NAME)
include $(NETWORK_DIR)/network.mk

include $(RULES_DIR)/pmsis_rules.mk
