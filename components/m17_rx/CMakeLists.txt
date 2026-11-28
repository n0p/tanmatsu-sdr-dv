# SPDX-License-Identifier: AGPL-3.0-only
# ESP-IDF component: M17 receiver (4FSK physical layer, stream and packet mode).
#
# src/m17_rx.c is this application's own code, written from the M17
# specification.  libm17/ is the M17 Project's reference library (v1.4.3,
# GPL-2.0-or-later, see libm17/VERSION), vendored unmodified, for the channel
# coding.  Plain C11, no ESP-IDF header in the sources: the same files build on
# the host (host/Makefile).

idf_component_register(
    SRCS
        "src/m17_rx.c"
        "libm17/m17.c"
        "libm17/decode/symbols.c"
        "libm17/decode/viterbi.c"
        "libm17/encode/convol.c"
        "libm17/encode/symbols.c"
        "libm17/math/golay.c"
        "libm17/math/math.c"
        "libm17/math/rrc.c"
        "libm17/payload/call.c"
        "libm17/payload/crc.c"
        "libm17/payload/lich.c"
        "libm17/payload/lsf.c"
        "libm17/phy/interleave.c"
        "libm17/phy/randomize.c"
        "libm17/phy/slice.c"
        "libm17/phy/sync.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src" "libm17"
)

# Signal path: -O2 whatever the project default, single precision only (the
# ESP32-P4 FPU has no double).
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -Wdouble-promotion)

# The vendored library is third-party code: no warnings from it, whatever a
# newer compiler finds (it builds clean with -Wall -Wextra on the host).
file(GLOB_RECURSE M17_LIB_SRCS "${CMAKE_CURRENT_SOURCE_DIR}/libm17/*.c")
set_source_files_properties(${M17_LIB_SRCS} PROPERTIES COMPILE_OPTIONS "-w")
