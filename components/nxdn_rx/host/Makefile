# Host build for the NXDN48 receiver component.
#
#   make            build the test and the benchmark
#   make test       build and run the tests
#   make bench      build and run the throughput benchmark
#   make clean
#
# The component sources are compiled with the same warning set the firmware
# build uses, so a warning here is a firmware build failure too.

CC       ?= cc
CFLAGS   ?= -std=c11 -O2 -Wall -Wextra -Werror -Wdouble-promotion
CPPFLAGS := -I../include -I../src -I. -DNXDN_ASSETS='"assets"'
LDLIBS   := -lm

BUILD    := build

COMPONENT_SRC := ../src/nxdn_rx.c \
                 ../src/protocols/NXDN/NxdnDefs.c \
                 ../src/protocols/NXDN/NxdnFec.c \
                 ../src/protocols/NXDN/NxdnPhy.c

COMPONENT_OBJ := $(BUILD)/nxdn_rx.o \
                 $(BUILD)/NxdnDefs.o \
                 $(BUILD)/NxdnFec.o \
                 $(BUILD)/NxdnPhy.o

HOST_OBJ := $(BUILD)/nxdn_gen.o

.PHONY: all test bench clean

all: $(BUILD)/test_nxdn $(BUILD)/bench

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/nxdn_rx.o: ../src/nxdn_rx.c | $(BUILD)
	$(CC) $(CFLAGS) $(CPPFLAGS) -c $< -o $@

$(BUILD)/%.o: ../src/protocols/NXDN/%.c | $(BUILD)
	$(CC) $(CFLAGS) $(CPPFLAGS) -c $< -o $@

$(BUILD)/%.o: %.c | $(BUILD)
	$(CC) $(CFLAGS) $(CPPFLAGS) -c $< -o $@

$(BUILD)/test_nxdn: $(COMPONENT_OBJ) $(HOST_OBJ) $(BUILD)/test_nxdn.o
	$(CC) $(CFLAGS) $^ -o $@ $(LDLIBS)

$(BUILD)/bench: $(COMPONENT_OBJ) $(HOST_OBJ) $(BUILD)/bench.o
	$(CC) $(CFLAGS) $^ -o $@ $(LDLIBS)

test: $(BUILD)/test_nxdn
	./$(BUILD)/test_nxdn

bench: $(BUILD)/bench
	./$(BUILD)/bench

clean:
	rm -rf $(BUILD)
