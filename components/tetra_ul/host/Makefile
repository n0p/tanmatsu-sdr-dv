# Host build of the TETRA uplink receiver component.
#
#   make            build the static library and the test binary
#   make test       run the round-trip tests
#   make riscv      compile-only check with the ESP32-P4 toolchain
#   make clean
#
# Same flags as components/tetra_rx/host and the IDF build.

CC       ?= cc
AR       ?= ar
LIB_CFLAGS := -std=c11 -O2 -g -Wall -Wextra -Werror -Wdouble-promotion -Wshadow
ROOT     := ..
INC      := -I$(ROOT)/include -I$(ROOT)/src
BUILD    := build
SRCS     := $(wildcard $(ROOT)/src/*.c)
OBJS     := $(patsubst $(ROOT)/src/%.c,$(BUILD)/%.o,$(SRCS))
LIB      := $(BUILD)/libtetra_ul.a
TEST     := $(BUILD)/tetra_ul_test

RISCV_CC ?= $(firstword $(wildcard $(HOME)/.espressif/tools/riscv32-esp-elf/*/riscv32-esp-elf/bin/riscv32-esp-elf-gcc))
RISCV_CFLAGS := -march=rv32imafc_zicsr_zifencei -mabi=ilp32f -std=gnu17 -O2 \
	-Wall -Wextra -Werror -Wdouble-promotion -Wshadow -fstack-usage $(INC)

.PHONY: all test riscv clean

all: $(TEST)

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/%.o: $(ROOT)/src/%.c | $(BUILD)
	$(CC) $(LIB_CFLAGS) $(INC) -c $< -o $@

$(LIB): $(OBJS)
	$(AR) rcs $@ $^

$(TEST): tetra_ul_test.c $(LIB) | $(BUILD)
	$(CC) $(LIB_CFLAGS) $(INC) $< $(LIB) -lm -o $@

test: $(TEST)
	./$(TEST)

riscv:
	@mkdir -p $(BUILD)/riscv
	@for f in $(SRCS); do \
		o=$(BUILD)/riscv/$$(basename $$f .c).o; \
		echo "RISCV $$f"; \
		$(RISCV_CC) $(RISCV_CFLAGS) -c $$f -o $$o || exit 1; \
	done
	@$(dir $(RISCV_CC))riscv32-esp-elf-size -t $(BUILD)/riscv/*.o

clean:
	rm -rf $(BUILD)
