# wfm_rds - WFM stereo + RDS decoder, ESP-IDF component.
#
# Portable C11, no dependency other than libm.  The library is built with
# -Wdouble-promotion because the ESP32-P4 has no double precision FPU: anything
# that quietly becomes a double in the signal path is a bug.
#
# The host build and its tests live in host/ and are built with plain make.

idf_component_register(
    SRCS
        "src/wfm_rds.c"
        "src/wr_rds.c"
        "src/wr_dsp.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -O2
    -Wdouble-promotion
    -std=gnu11)
