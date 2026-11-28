# codec2

Codec 2 speech codec for the M17 voice of this application: mode 3200 (M17
"voice", two 8-byte frames per 40 ms stream frame) and mode 1600 (M17
"voice + data", one 8-byte frame per stream frame).

## Origin

`src/` is upstream [codec2-dev](https://github.com/drowe67/codec2-dev) at
commit `a298f3789d7ef9e829049ebe14da8845d97ba8c1` (the revision OpenRTX pins
for its M17 support), the files the two modes need, **unmodified**.

`generated/` is what upstream's CMake generates at build time:

* `codebook*.c`: `src/generate_codebook.c` run over `src/codebook/*.txt`,
  exactly as upstream `src/CMakeLists.txt` lists them;
* `codec2/version.h`: `cmake/version.h.in` with upstream's version, 0.9.2.

To regenerate (from `reference/codec2-dev/src/codebook`):

```sh
cc -O2 ../generate_codebook.c -o /tmp/gen -lm
/tmp/gen lsp_cb lsp1.txt lsp2.txt lsp3.txt lsp4.txt lsp5.txt lsp6.txt lsp7.txt lsp8.txt lsp9.txt lsp10.txt > codebook.c
/tmp/gen lsp_cbd dlsp1.txt dlsp2.txt dlsp3.txt dlsp4.txt dlsp5.txt dlsp6.txt dlsp7.txt dlsp8.txt dlsp9.txt dlsp10.txt > codebookd.c
/tmp/gen lsp_cbjvm lspjvm1.txt lspjvm2.txt lspjvm3.txt > codebookjvm.c
/tmp/gen ge_cb gecb.txt > codebookge.c
/tmp/gen newamp1vq_cb train_120_1.txt train_120_2.txt > codebooknewamp1.c
/tmp/gen newamp1_energy_cb newamp1_energy_q.txt > codebooknewamp1_energy.c
/tmp/gen newamp2vq_cb codes_450.txt > codebooknewamp2.c
/tmp/gen newamp2_energy_cb newamp2_energy_q.txt > codebooknewamp2_energy.c
```

`host/Makefile` (`make test`) checks all of this: the decoded audio of both
modes is identical to a desktop build of the upstream tree, `src/` is
byte-identical to upstream, and `generated/` to a fresh generation.

## Build flags

* `CODEC2_MODE_EN_DEFAULT=0`, `CODEC2_MODE_3200_EN=1`, `CODEC2_MODE_1600_EN=1`:
  only the two M17 modes can be created.
* `__EMBEDDED__`: the codebook tables are `const` (flash, not RAM) and the
  codebook file loader is left out. Nothing else changes; the output is
  bit-identical.
* Not used: `-fsingle-precision-constant`, which upstream's STM32 build adds.
  It changes the decoded audio (band envelope about 1.5 dB from the reference
  on the test speech), and the decoder does not need it: about 15 µs per 20 ms
  frame on a desktop, and OpenRTX runs the same code without it on a 168 MHz
  Cortex-M4F, whose double arithmetic is emulated too.

Memory: `codec2_create()` makes 11 allocations, 31 kB in total, none above
5.4 kB, so they come from internal RAM. Upstream calls `malloc` directly in
places, so they cannot be redirected without modifying the sources.

## Licence

LGPL-2.1-only, see `COPYING`. This application is free software under the
AGPL-3.0 and is distributed with its complete source, build files included,
so anyone can rebuild it with a modified Codec 2: that is what LGPL-2.1
section 6 asks of a program statically linked with the library.
