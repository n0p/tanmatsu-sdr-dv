# Host build for the D-STAR DV receiver: library, unit tests and the
# transmitter fixture used to synthesise GMSK DV frames.
#
#   make       build and run the tests
#   make test  build and run the tests
#   make riscv compile the library for the ESP32-P4 with riscv32-esp-elf-gcc
#   make clean
#
# SPDX-License-Identifier: GPL-3.0-or-later

CC ?= cc
TOP := ..
B := build

INC := -I$(TOP)/include -I$(TOP)/src
LIB_CFLAGS := -std=c11 -O2 -g -Wall -Wextra -Werror -Wdouble-promotion $(INC)
HOST_CFLAGS := -std=c11 -O2 -g -Wall -Wextra -Werror -Wdouble-promotion $(INC)

LIB_SRC := $(wildcard $(TOP)/src/*.c)
LIB_OBJ := $(patsubst $(TOP)/src/%.c,$(B)/lib/%.o,$(LIB_SRC))
LIB := $(B)/libdstar_rx.a

TEST_OBJ := $(B)/test_dstar_rx.o $(B)/dstar_tx.o
BIN := $(B)/test_dstar_rx

HDRS := $(wildcard $(TOP)/include/*.h $(TOP)/src/*.h *.h)

.PHONY: all test riscv clean

all: test

$(B)/lib/%.o: $(TOP)/src/%.c $(HDRS)
	@mkdir -p $(dir $@)
	$(CC) $(LIB_CFLAGS) -c $< -o $@

$(B)/%.o: %.c $(HDRS)
	@mkdir -p $(dir $@)
	$(CC) $(HOST_CFLAGS) -c $< -o $@

$(LIB): $(LIB_OBJ)
	$(AR) rcs $@ $^

# The wrappers prove that dstar_rx_create() costs one allocation and that
# process calls never allocate.
$(BIN): $(TEST_OBJ) $(LIB)
	$(CC) -o $@ $^ -lm \
	    -Wl,--wrap=malloc,--wrap=free,--wrap=calloc,--wrap=realloc

test: $(BIN)
	./$(BIN)

# Compile-only check for the target: catches 32-bit size_t, alignment and
# soft-float assumptions that a 64-bit host build cannot see.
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
