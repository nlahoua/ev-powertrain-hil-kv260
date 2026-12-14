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

# Automatically enable Ocean Drive E dashboard + SIL backend when engine/dash/ is present
ifneq ($(wildcard dash/dash_plots.c),)
  CFLAGS += -DODE_ENABLE_DASH -Idash -I../firmware/r5f -I../firmware/r5f/sil
  DASH_SRCS = dash/dash_i18n.c dash/dash_png.c dash/dash_dsp.c dash/dash_vehicle.c \
              dash/dash_state.c dash/dash_gfx.c dash/dash_plots.c dash/dash_3d_twin.c \
              dash/ode_hw_bridge.c dash/ode_sil_bridge.c
  R5F_SIL_SRCS = ../firmware/r5f/foc_core.c ../firmware/r5f/sil/sil_plant.c
endif

OBJ_DIR = build/$(PLATFORM)
OBJS = $(patsubst %.c,$(OBJ_DIR)/%.o,$(SRCS)) \
       $(patsubst dash/%.c,$(OBJ_DIR)/dash_%.o,$(DASH_SRCS)) \
       $(patsubst ../firmware/r5f/sil/%.c,$(OBJ_DIR)/r5f_sil_%.o,$(filter ../firmware/r5f/sil/%.c,$(R5F_SIL_SRCS))) \
       $(patsubst ../firmware/r5f/%.c,$(OBJ_DIR)/r5f_%.o,$(filter-out ../firmware/r5f/sil/%.c,$(R5F_SIL_SRCS)))
HDRS = $(wildcard *.h dash/*.h ../hardware/common/*.h ../hardware/driver/od_cma.h ../firmware/r5f/*.h ../firmware/r5f/sil/*.h)
TARGET = ocean_drive

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

$(OBJ_DIR)/%.o: %.c $(HDRS) | $(OBJ_DIR)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJ_DIR)/dash_%.o: dash/%.c $(HDRS) | $(OBJ_DIR)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJ_DIR)/r5f_sil_%.o: ../firmware/r5f/sil/%.c $(HDRS) | $(OBJ_DIR)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJ_DIR)/r5f_%.o: ../firmware/r5f/%.c $(HDRS) | $(OBJ_DIR)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OBJ_DIR):
	mkdir -p $@

clean:
	rm -rf build $(SRCS:.c=.o) $(TARGET)
