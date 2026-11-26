# SPDX-License-Identifier: GPL-3.0-or-later
# ESP-IDF component: P25 Phase 1 receiver (C4FM 4800 sym/s, NID, LDU1/LDU2,
# link control, TSBK, 88-bit IMBE frames).  Plain C11, no dependencies beyond
# libc and libm, no ESP-IDF headers in any source file.

idf_component_register(
    SRCS
        "src/P25Defs.c"
        "src/P25Fec.c"
        "src/P25Tables.c"
        "src/p25_phy.c"
        "src/p25_rx.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
)

# This is signal path code: optimise it even if the project default is -Og or
# -Os, and keep the arithmetic single precision, as the ESP32-P4 FPU is single
# precision only and every double is a software call.
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -Wdouble-promotion)
