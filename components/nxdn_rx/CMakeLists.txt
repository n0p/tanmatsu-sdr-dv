# nxdn_rx - NXDN48 (Icom IDAS / Kenwood NEXEDGE) receiver, ESP-IDF component.
#
# C11, float, no dependencies outside libc/libm: the protocol layer needs
# nothing else and the PSRAM attribute of the original tree is stubbed locally
# (see src/core/psram_state.h).
#
# The component is a port of the NXDN PHY of OpenRTX (branch c62/mega,
# GPL-3.0-or-later); see README.md for the exact scope and for what the port
# leaves out.

idf_component_register(
    SRCS
        "src/nxdn_rx.c"
        "src/protocols/NXDN/NxdnDefs.c"
        "src/protocols/NXDN/NxdnFec.c"
        "src/protocols/NXDN/NxdnPhy.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src" "src/protocols/NXDN" "src/core"
)

# Signal path: -O2 even if the project default is -Og/-Os.  -Wdouble-promotion
# keeps the arithmetic in single precision, the ESP32-P4 has no FP64 unit.
target_compile_options(${COMPONENT_LIB} PRIVATE
    -O2 -Wdouble-promotion
    "$<$<COMPILE_LANGUAGE:C>:-std=gnu11>")
