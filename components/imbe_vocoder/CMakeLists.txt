# SPDX-License-Identifier: GPL-3.0-or-later
# IMBE 7200x4400 decoder for P25 Phase 1, decode only, from OpenRTX
# lib/imbe_vocoder.
#
# Pure C99, one static instance, no heap, no libm. The 256-point FFT uses the
# twiddle tables of dmr_vocoder (same transform), hence the dependency.

idf_component_register(
    SRCS
        "src/imbe_vocoder.c"
        "src/imbe_decoder.c"
        "src/imbe_fft.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
    REQUIRES dmr_vocoder
)

target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -ffp-contract=off -fno-math-errno -Wno-missing-braces)
