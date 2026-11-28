# Host build for the M17 receiver: library, tests and a file decoder.
#
#   make        build everything
#   make test   build and run the tests (and the m17-tools cross-check when
#               ../../../reference/m17-tools is present)
#   make clean
#
# SPDX-License-Identifier: AGPL-3.0-only

CC ?= cc
CXX ?= c++
TOP := ..
B := build
L17 := $(TOP)/libm17
M17TOOLS := $(TOP)/../../reference/m17-tools/include/m17cxx

INC := -I$(TOP)/include -I$(TOP)/src -I$(L17) -I.
CFLAGS := -std=c11 -O2 -g -Wall -Wextra -Werror -Wdouble-promotion -Wshadow $(INC)
L17_CFLAGS := -std=c11 -O2 -g -Wall -Wextra -I$(L17)
HOST_CFLAGS := -std=c11 -O2 -g -Wall -Wextra -Werror -Wshadow $(INC) -D_DEFAULT_SOURCE

L17_SRC := $(L17)/m17.c $(wildcard $(L17)/*/*.c)
L17_OBJ := $(patsubst $(L17)/%.c,$(B)/l17/%.o,$(L17_SRC))
RX_OBJ := $(B)/m17_rx.o
LIB := $(B)/libm17_rx.a

BINS := $(B)/test_m17 $(B)/m17_rx_file
HDRS := $(wildcard $(TOP)/include/*.h $(TOP)/src/*.h *.h) $(L17)/m17.h

.PHONY: all test xcheck clean

all: $(BINS)

$(B)/l17/%.o: $(L17)/%.c $(L17)/m17.h
	@mkdir -p $(dir $@)
	$(CC) $(L17_CFLAGS) -c $< -o $@

$(B)/m17_rx.o: $(TOP)/src/m17_rx.c $(HDRS)
	@mkdir -p $(B)
	$(CC) $(CFLAGS) -c $< -o $@

$(B)/%.o: %.c $(HDRS)
	@mkdir -p $(B)
	$(CC) $(HOST_CFLAGS) -c $< -o $@

$(LIB): $(RX_OBJ) $(L17_OBJ)
	$(AR) rcs $@ $^

$(B)/test_m17: $(B)/test_m17.o $(B)/m17_tx.o $(LIB)
	$(CC) -o $@ $^ -lm

$(B)/m17_rx_file: $(B)/m17_rx_file.o $(LIB)
	$(CC) -o $@ $^ -lm

# Cross-check of libm17's encoder against an independent decoder (m17-tools,
# Mobilinkd's M17FrameDecoder), only if the reference tree is there.
$(B)/xcheck: xcheck_m17tools.cpp $(LIB)
	$(CXX) -std=c++20 -O2 -w -I$(M17TOOLS) -I$(L17) $< $(LIB) -o $@ -lm

# ... and the test modulator against an independent demodulator (sign, scale).
$(B)/xcheck_demod: xcheck_demod.cpp $(B)/m17_tx.o $(LIB)
	$(CXX) -std=c++20 -O2 -w -I$(M17TOOLS) -I$(L17) -I. $< $(B)/m17_tx.o $(LIB) -o $@ -lm

test: $(BINS)
	./$(B)/test_m17
	@if [ -d $(M17TOOLS) ]; then \
	   $(MAKE) --no-print-directory $(B)/xcheck $(B)/xcheck_demod && ./$(B)/xcheck && ./$(B)/xcheck_demod; \
	 else echo "m17-tools not found, cross-checks skipped"; fi

clean:
	rm -rf $(B)
