# SPDX-License-Identifier: AGPL-3.0-only
# ESP-IDF component: APRS receiver (1200 Bd AFSK, HDLC / AX.25, APRS 1.0.1).
#
# Plain C11, no dependencies beyond libc and libm: the demodulator, the
# deframer, the AX.25 parser and the APRS information parser are all local.

idf_component_register(
    SRCS
        "src/aprs_rx.c"
        "src/aprs_demod.c"
        "src/aprs_hdlc.c"
        "src/aprs_ax25.c"
        "src/aprs_info.c"
        "src/aprs_format.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
)

# This is signal path code: optimise it even if the project default is -Og or
# -Os, and keep the arithmetic single precision, as the ESP32-P4 FPU is single
# precision only and every double is a software call.
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -Wdouble-promotion)
