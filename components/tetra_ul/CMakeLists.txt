# SPDX-License-Identifier: AGPL-3.0-or-later
# ESP-IDF component: TETRA uplink (mobile station to base station) receiver.
#
# Standalone: it shares no state and no source file with the downlink receiver
# component (tetra_rx). The demodulator is ported from OpenRTX
# (src/protocols/TETRA/TetraDemod.c, GPL-3.0-or-later).

idf_component_register(
    SRCS
        "src/tetra_ul.c"
        "src/tetra_ul_demod.c"
        "src/tetra_ul_chan.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
)

# The component is written for single precision floats; -Wdouble-promotion
# catches accidental promotion to double in the inner loops.
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -Wdouble-promotion)
