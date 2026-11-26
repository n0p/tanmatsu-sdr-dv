/*
 * Local stand-in for OpenRTX's core/psram_state.h.
 *
 * The upstream NXDN PHY keeps its ~11 kB demodulator state in the PSRAM
 * section of the radio (PSRAM_STATE expands to a section attribute there).
 * This component has no ESP or OpenRTX headers and allocates its state on the
 * heap in nxdnPhy_create(), so the macro is empty here.  The include path and
 * the file name are kept so that NxdnPhy.c differs from upstream only where
 * the note in README.md says it does.
 */
#ifndef PSRAM_STATE_H
#define PSRAM_STATE_H

#define PSRAM_STATE

#endif /* PSRAM_STATE_H */
