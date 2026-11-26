# Host build for the P25 Phase 1 receiver: library, tests, file decoder and
# benchmark.  Nothing here touches the firmware build.
#
#   make       build everything
#   make test  build and run the unit and end to end tests
#   make bench build and run the throughput benchmark
#   make riscv compile the library for the ESP32-P4 with riscv32-esp-elf-gcc
#   make clean
#
# SPDX-License-Identifier: GPL-3.0-or-later

CC ?= cc
TOP := ..
B := build

INC := -I$(TOP)/include -I$(TOP)/src
# Same flags the ESP-IDF build uses, plus -Wshadow: the target is 32 bit and
# the receiver runs on one core, so host warnings are the only static check.
LIB_CFLAGS := -std=c11 -O2 -g -Wall -Wextra -Werror -Wdouble-promotion -Wshadow $(INC)
HOST_CFLAGS := -std=c11 -O2 -g -Wall -Wextra -Werror -Wdouble-promotion \
               -D_POSIX_C_SOURCE=200809L $(INC)

LIB_SRC := $(wildcard $(TOP)/src/*.c)
LIB_OBJ := $(patsubst $(TOP)/src/%.c,$(B)/lib/%.o,$(LIB_SRC))
LIB := $(B)/libp25_rx.a

GEN_OBJ := $(B)/p25_gen.o
BINS := $(B)/test_fec $(B)/test_rx $(B)/p25_rx_file $(B)/bench
WRAP := -Wl,--wrap=malloc,--wrap=free,--wrap=calloc,--wrap=realloc

HDRS := $(wildcard $(TOP)/include/*.h $(TOP)/src/*.h *.h)

.PHONY: all test bench riscv clean

all: $(BINS)

$(B)/lib/%.o: $(TOP)/src/%.c $(HDRS)
	@mkdir -p $(dir $@)
	$(CC) $(LIB_CFLAGS) -c $< -o $@

$(B)/%.o: %.c $(HDRS)
	@mkdir -p $(dir $@)
	$(CC) $(HOST_CFLAGS) -c $< -o $@

$(LIB): $(LIB_OBJ)
	$(AR) rcs $@ $^

$(B)/test_fec: $(B)/test_fec.o $(LIB)
	$(CC) -o $@ $^ -lm

# The wrappers prove that process() never allocates and that a receiver costs
# exactly one allocation.
$(B)/test_rx: $(B)/test_rx.o $(GEN_OBJ) $(LIB)
	$(CC) -o $@ $^ -lm $(WRAP)

$(B)/p25_rx_file: $(B)/p25_rx_file.o $(LIB)
	$(CC) -o $@ $^ -lm

$(B)/bench: $(B)/bench.o $(GEN_OBJ) $(LIB)
	$(CC) -o $@ $^ -lm

test: $(B)/test_fec $(B)/test_rx
	./$(B)/test_fec
	./$(B)/test_rx

bench: $(B)/bench
	./$(B)/bench

# Compile-only check for the target: catches 32 bit size_t, alignment and
# soft-float assumptions that a 64 bit host build cannot see, and reports the
# code and BSS of every object.
RISCV_CC ?= $(firstword $(wildcard $(HOME)/.espressif/tools/riscv32-esp-elf/*/riscv32-esp-elf/bin/riscv32-esp-elf-gcc))
RISCV_CFLAGS := -march=rv32imafc_zicsr_zifencei -mabi=ilp32f -std=gnu17 -O2 \
                -Wall -Wextra -Werror -Wdouble-promotion -fstack-usage $(INC)

riscv:
	@if [ -z "$(RISCV_CC)" ]; then \
	    echo "riscv32-esp-elf-gcc not found, set RISCV_CC"; exit 1; \
	fi
	@mkdir -p $(B)/riscv
	@for f in $(LIB_SRC); do \
	    echo "  CC $$f"; \
	    $(RISCV_CC) $(RISCV_CFLAGS) -c $$f -o $(B)/riscv/$$(basename $$f .c).o || exit 1; \
	done
	@$(dir $(RISCV_CC))riscv32-esp-elf-size -t $(B)/riscv/*.o

clean:
	rm -rf $(B)
