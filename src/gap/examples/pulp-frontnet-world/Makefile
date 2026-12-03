APP = pulp_frontnet_world

APP_CFLAGS  += -I$(CURDIR) -I$(CURDIR)/../../lib
APP_CFLAGS  += -Werror

APP_CFLAGS  += -g -O2 -fno-indirect-inlining -flto
APP_LDFLAGS += -g -Wl,--print-memory-usage -flto

APP_SRCS += main.c
APP_SRCS += ../../lib/camera.c ../../lib/camera/himax.c ../../lib/cluster.c ../../lib/crc32.c ../../lib/debug.c ../../lib/soc.c ../../lib/time.c ../../lib/trace.c ../../lib/queue.c
APP_SRCS += ../../lib/cpx/cpx.c ../../lib/cpx/cpx_spi.c
APP_SRCS += ../../lib/uart.c ../../lib/uart_protocol.c

# Reuse Frontnet network sources and weights from ../pulp-frontnet/app
APP_DIR := $(CURDIR)/../pulp-frontnet/app
APP_CFLAGS += -I$(APP_DIR)
APP_CFLAGS += -Wno-error=multichar -Wno-error=int-conversion -Wno-error=implicit-function-declaration
APP_CFLAGS += -Wno-error=incompatible-pointer-types -Wno-error=discarded-qualifiers -Wno-error=attributes

NETWORK_NAME = frontnet-160x32-bgaug
NETWORK_DIR = $(APP_DIR)/networks/$(NETWORK_NAME)
include $(NETWORK_DIR)/network.mk

include $(RULES_DIR)/pmsis_rules.mk
