# Einfaches Makefile: nur Software-Renderer + SDL2 (via pkg-config / sdl2-config)
CC      ?= cc
CFLAGS  ?= -O2 -Wall -Wextra -Wno-unused-parameter -std=c11
CFLAGS  += -Isrc $(shell pkg-config --cflags sdl2 2>/dev/null || sdl2-config --cflags)
LDLIBS  += $(shell pkg-config --libs sdl2 2>/dev/null || sdl2-config --libs) -lm

SRC := $(shell find src -name '*.c' ! -name 'gl_renderer.c' ! -name 'vk_renderer.c')
OBJ := $(SRC:.c=.o)

all: trucksim

trucksim: $(OBJ)
	$(CC) -o $@ $(OBJ) $(LDLIBS)

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(OBJ) trucksim

.PHONY: all clean
