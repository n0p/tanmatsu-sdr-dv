# Host build of wfm_rds: static library plus the decoder tests.
#   make        build everything
#   make test   build and run the tests (synthetic MPX, no data files needed)
ROOT   := ..
BUILD  ?= build
CC     ?= gcc

WARN   := -Wall -Wextra -Werror -Wdouble-promotion
INC    := -I$(ROOT)/include -I$(ROOT)/src
OPT    ?= -O2 -g
CFLAGS := -std=c11 $(OPT) $(WARN) $(INC)

LIB_SRC := $(wildcard $(ROOT)/src/*.c)
LIB_OBJ := $(patsubst $(ROOT)/%.c,$(BUILD)/%.o,$(LIB_SRC))
LIB     := $(BUILD)/libwfm_rds.a

HOST_SRC := $(wildcard *.c)
HOST_OBJ := $(patsubst %.c,$(BUILD)/host/%.o,$(HOST_SRC))
BINS     := $(BUILD)/test_wfm_rds

all: $(BINS)

$(BUILD)/%.o: $(ROOT)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -c $< -o $@

$(BUILD)/host/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -c $< -o $@

$(LIB): $(LIB_OBJ)
	ar rcs $@ $^

$(BUILD)/test_wfm_rds: $(BUILD)/host/test_wfm_rds.o $(BUILD)/host/mpx_gen.o $(LIB)
	$(CC) -o $@ $^ -lm

test: $(BUILD)/test_wfm_rds
	$(BUILD)/test_wfm_rds

clean:
	rm -rf $(BUILD)

-include $(shell find $(BUILD) -name '*.d' 2>/dev/null)
.PHONY: all test clean
