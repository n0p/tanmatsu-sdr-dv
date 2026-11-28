# ESP-IDF component: Codec 2 speech codec, modes 3200 and 1600 (the two M17
# uses), from codec2-dev commit a298f3789d7e (the revision OpenRTX pins).
#
# LGPL-2.1-only (COPYING).  src/ holds upstream files unmodified; generated/
# holds what upstream's CMake would generate at build time (the codebook
# tables, from src/codebook/*.txt with upstream's generate_codebook, and
# codec2/version.h from cmake/version.h.in).  See README.md for how to
# regenerate them and for the LGPL relinking note.

idf_component_register(
    SRCS
        "src/codec2.c"
        "src/codec2_fft.c"
        "src/interp.c"
        "src/kiss_fft.c"
        "src/kiss_fftr.c"
        "src/lpc.c"
        "src/lsp.c"
        "src/mbest.c"
        "src/newamp1.c"
        "src/newamp2.c"
        "src/nlp.c"
        "src/pack.c"
        "src/phase.c"
        "src/postfilter.c"
        "src/quantise.c"
        "src/sine.c"
        "generated/codebook.c"
        "generated/codebookd.c"
        "generated/codebookge.c"
        "generated/codebookjvm.c"
        "generated/codebooknewamp1.c"
        "generated/codebooknewamp1_energy.c"
        "generated/codebooknewamp2.c"
        "generated/codebooknewamp2_energy.c"
    INCLUDE_DIRS "src" "generated"
)

# Only the modes M17 needs.  __EMBEDDED__ only makes the codebook tables const
# (flash instead of RAM) and drops the codebook file loader; the decoded audio
# is bit-identical to a desktop build (checked by host/test_codec2.c).
# Upstream's embedded build also uses -fsingle-precision-constant; it is left
# out here because it changes the output (band envelope ~1.5 dB off the
# reference), and the decoder is cheap enough with the double constants.
target_compile_definitions(${COMPONENT_LIB} PUBLIC
    CODEC2_MODE_EN_DEFAULT=0
    CODEC2_MODE_3200_EN=1
    CODEC2_MODE_1600_EN=1
    FREEDV_MODE_EN_DEFAULT=0)
target_compile_definitions(${COMPONENT_LIB} PRIVATE __EMBEDDED__)

# Third-party code: no warnings (as components/opus), -O2 whatever the default.
target_compile_options(${COMPONENT_LIB} PRIVATE -w -O2)
