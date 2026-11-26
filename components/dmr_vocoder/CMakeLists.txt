# SPDX-License-Identifier: GPL-3.0-or-later
# AMBE+2 3600x2450 decoder, decode only, from OpenRTX lib/dmr_vocoder.
#
# Pure C99, one static instance, no heap, no libm: the transcendental
# functions come from dmr_math.c and the 256-point FFT from dmr_fft.c.
# Tables live in flash. Used by NXDN, YSF and the DMR frame path.

idf_component_register(
    SRCS
        "src/dmr_vocoder.c"
        "src/dmr_decoder.c"
        "src/dmr_fft.c"
        "src/dmr_golay.c"
        "src/dmr_golay_table.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
)

# The phase accumulator reaches ~1e6 rad; fusing products into FMA changes the
# reconstructed phase, so contraction stays off. -fno-math-errno keeps sqrtf a
# single instruction and the objects free of libm.
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -ffp-contract=off -fno-math-errno -Wno-missing-braces)
