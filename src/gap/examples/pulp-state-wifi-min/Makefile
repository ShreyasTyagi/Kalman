APP = pulp_state_wifi_min

# Build mode:
#   make INFERENCE=0 all flash   (default) Step 3 state-only UART->Wi-Fi echo (no camera/CNN)
#   make INFERENCE=1 all flash             Reversed 24B UART state + 30 Hz onboard Frontnet
INFERENCE ?= 0

APP_CFLAGS  += -I$(CURDIR) -I$(CURDIR)/../../lib
APP_CFLAGS  += -Werror -DINFERENCE_ENABLE=$(INFERENCE)

APP_CFLAGS  += -g -O2 -fno-indirect-inlining -flto
APP_LDFLAGS += -g -Wl,--print-memory-usage -flto

APP_SRCS += main.c
APP_SRCS += ../../lib/debug.c ../../lib/soc.c ../../lib/time.c ../../lib/trace.c ../../lib/queue.c
APP_SRCS += ../../lib/cpx/cpx.c ../../lib/cpx/cpx_spi.c
APP_SRCS += ../../lib/uart.c

ifeq ($(INFERENCE), 1)
APP_SRCS += ../../lib/camera.c ../../lib/camera/himax.c ../../lib/cluster.c
APP_DIR := $(CURDIR)/../pulp-frontnet/app
APP_CFLAGS += -I$(APP_DIR)
APP_CFLAGS += -Wno-error=multichar -Wno-error=int-conversion -Wno-error=implicit-function-declaration
APP_CFLAGS += -Wno-error=incompatible-pointer-types -Wno-error=discarded-qualifiers -Wno-error=attributes

NETWORK_NAME = frontnet-160x32-bgaug
NETWORK_DIR = $(APP_DIR)/networks/$(NETWORK_NAME)
include $(NETWORK_DIR)/network.mk
endif

include $(RULES_DIR)/pmsis_rules.mk
