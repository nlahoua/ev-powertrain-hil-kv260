# SPDX-License-Identifier: MIT
# Build:
#   make                  -> KV260 (libMali from ~/mali-test, see ../os/README.md)
#   make PLATFORM=mesa    -> host preview build against Mesa (EGL/GLES2/GBM via pkg-config)
PLATFORM ?= mali

BAKE_HASH := $(or $(shell cksum bake.c 2>/dev/null | awk '{print $$1}'),0)

CC      = gcc
CFLAGS  = -O2 -Wall -Wextra -std=c99 -D_POSIX_C_SOURCE=200809L -DBAKE_SRC_HASH=$(BAKE_HASH)u
LDLIBS  = -lm -lpthread

ifeq ($(PLATFORM),mali)
  MALI_INC = $(HOME)/mali-test/usr/include/mali
  CFLAGS  += -mcpu=cortex-a53 -I$(MALI_INC) -I$(MALI_INC)/GBM
  LDFLAGS  = -L$(HOME)/mali-test/lib -Wl,-rpath,$(HOME)/mali-test/lib
  LDLIBS  := -l:libEGL.so.1 -l:libGLESv2.so.2 -l:libgbm.so.1 $(LDLIBS)
else
  CFLAGS  += $(shell pkg-config --cflags egl glesv2 gbm)
  LDLIBS  := $(shell pkg-config --libs egl glesv2 gbm) $(LDLIBS)
endif

SRCS = main.c city_scene.c scene_build.c atmosphere.c bake.c post.c \
       drm_kms.c egl_ctx.c input.c textures.c car_model.c fpga_filters.c \
       hud.c presentation.c
OBJ_DIR = build/$(PLATFORM)
OBJS = $(patsubst %.c,$(OBJ_DIR)/%.o,$(SRCS))
HDRS = $(wildcard *.h ../hardware/common/fpga_filter_regs.h ../hardware/driver/od_cma.h)
TARGET = ocean_drive

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

$(OBJ_DIR)/%.o: %.c $(HDRS) | $(OBJ_DIR)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJ_DIR):
	mkdir -p $@

clean:
	rm -rf build $(SRCS:.c=.o) $(TARGET)
