# SPDX-License-Identifier: GPL-3.0-or-later
# AMBE 3600x2400 decoder for D-STAR DV, decode only, from OpenRTX
# lib/dstar_vocoder.
#
# Pure C99, one static instance, no heap, no libm. Shared math and FFT come
# from dmr_vocoder; the Golay decoder in dstar_vocoder.c is the same primitive.

idf_component_register(
    SRCS
        "src/dstar_vocoder.c"
        "src/dstar_decoder.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
    REQUIRES dmr_vocoder
)

target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -ffp-contract=off -fno-math-errno -Wno-missing-braces)
