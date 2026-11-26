# SPDX-License-Identifier: GPL-3.0-or-later
# ESP-IDF component: D-STAR DV receiver (GMSK 4800 Bd, header, 96-bit frames).
#
# Plain C11, no dependencies beyond libc.  The vocoder is deliberately absent:
# the frame callback delivers the raw 72-bit AMBE 3600x2400 channel frame.

idf_component_register(
    SRCS
        "src/dstar_rx.c"
        "src/dstar_phy.c"
        "src/dstar_fec.c"
        "src/dstar_slowdata.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
)

# Signal-path code: optimise it even if the project default is -Og or -Os, and
# keep the arithmetic single precision (the ESP32-P4 FPU is single precision
# only).  The PHY itself is integer DSP; the flag guards process_f32().
target_compile_options(${COMPONENT_LIB} PRIVATE
    -O2 -Wall -Wextra -Werror -Wdouble-promotion)
