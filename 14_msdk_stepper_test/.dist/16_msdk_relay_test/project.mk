PROJECT = 16_msdk_relay_test
BOARD = EvKit_V1
SBT = 0
AUTOSEARCH = 0
SRCS += main.c

# Set RELAY_ACTIVE_LOW=1 for a low-trigger relay module.
RELAY_ACTIVE_LOW ?= 0
PROJ_CFLAGS += -DRELAY_ACTIVE_LOW=$(RELAY_ACTIVE_LOW)
