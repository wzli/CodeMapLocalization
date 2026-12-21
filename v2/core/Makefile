CC ?= gcc
CFLAGS_COMMON = -std=c99 -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion -Werror -Iinclude
CFLAGS_LIB_EXTRA = -Wstack-usage=3072

ifeq ($(mode), debug)
    CFLAGS = $(CFLAGS_COMMON) -Og -g -DDEBUG
else
    CFLAGS = $(CFLAGS_COMMON) -O3 -DNDEBUG
endif

LIB_SRCS = \
    src/cm2_fft.c \
    src/cm2_index.c \
    src/cm2_map_index.c \
    src/cm2_carrier.c \
    src/cm2_decoder.c \
    src/cm2_vo.c \
    src/cm2_pipeline.c

TEST_SRCS = tests/test_core.c

LIB_OBJS = $(LIB_SRCS:src/%.c=build/obj/%.o)
PIC_OBJS = $(LIB_SRCS:src/%.c=build/pic/%.o)
TEST_OBJS = $(TEST_SRCS:tests/%.c=build/tests/%.o)

all: build/libcodemap2.so build/test_core

build/obj/%.o: src/%.c
	mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(CFLAGS_LIB_EXTRA) -c $< -o $@

build/pic/%.o: src/%.c
	mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(CFLAGS_LIB_EXTRA) -fPIC -c $< -o $@

build/tests/%.o: tests/%.c
	mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

build/libcodemap2.so: $(PIC_OBJS)
	mkdir -p $(dir $@)
	$(CC) -shared -Wl,-soname,libcodemap2.so $(PIC_OBJS) -o $@ -lm

build/test_core: $(LIB_OBJS) $(TEST_OBJS)
	mkdir -p $(dir $@)
	$(CC) $(LIB_OBJS) $(TEST_OBJS) -o $@ -lm

test: build/test_core
	./build/test_core

clean:
	rm -rf build

.PHONY: all test clean
