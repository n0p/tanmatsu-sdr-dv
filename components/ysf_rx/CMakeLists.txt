# SPDX-License-Identifier: GPL-3.0-or-later
# ESP-IDF component: Yaesu System Fusion (C4FM) receive-only decoder, phase 1.
#
# Ported from OpenRTX (branch c62/mega),
# openrtx/src/protocols/YSF/{YsfPhy,YsfFrame}.c and the matching headers.
# Plain C11: no dependency beyond libc and libm, no ESP-IDF header is included
# by the sources, so the same files build on the host (see host/Makefile).
#
# This component is GPL-3.0-or-later because of its origin.  The application
# that links it is AGPL-3.0-only; AGPLv3 section 13 allows that combination.
# See README.md.

idf_component_register(
    SRCS
        "src/ysf_phy.c"
        "src/ysf_frame.c"
        "src/ysf_golay.c"
        "src/ysf_rx.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
)

# Signal path: keep it at -O2 even if the project default is -Og or -Os, and
# keep the arithmetic single precision, as the ESP32-P4 FPU is single precision
# only and every double would become a library call.
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -Wdouble-promotion)
