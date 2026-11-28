# Host check of components/codec2 against the upstream tree.
#
#   make test   needs reference/codec2-dev (the upstream checkout) and the
#               speech file reference/m17-tools/files/8k.wav
#
# SPDX-License-Identifier: LGPL-2.1-only

CC ?= cc
TOP := ..
REF := $(TOP)/../../reference/codec2-dev/src
WAV := $(TOP)/../../reference/m17-tools/files/8k.wav
B := build

MODES := -DCODEC2_MODE_EN_DEFAULT=0 -DCODEC2_MODE_3200_EN=1 -DCODEC2_MODE_1600_EN=1 \
         -DFREEDV_MODE_EN_DEFAULT=0
SRCS := codec2.c codec2_fft.c interp.c kiss_fft.c kiss_fftr.c lpc.c lsp.c mbest.c \
        newamp1.c newamp2.c nlp.c pack.c phase.c postfilter.c quantise.c sine.c

.PHONY: test clean

# the component, with the flags of its CMakeLists.txt
$(B)/test_component: test_codec2.c $(addprefix $(TOP)/src/,$(SRCS)) $(wildcard $(TOP)/generated/*.c)
	@mkdir -p $(B)
	$(CC) -O2 -w $(MODES) -D__EMBEDDED__ -I$(TOP)/src -I$(TOP)/generated $^ -o $@ -lm

# upstream, as a desktop build (its generated files come from the same
# generator; version.h is the component's)
$(B)/gen: $(REF)/generate_codebook.c
	@mkdir -p $(B)
	$(CC) -O2 -w $< -o $@ -lm

$(B)/ref/codebook.c: $(B)/gen
	@mkdir -p $(B)/ref
	cd $(REF)/codebook && \
	  ../../../../components/codec2/host/$(B)/gen lsp_cb lsp1.txt lsp2.txt lsp3.txt lsp4.txt lsp5.txt lsp6.txt lsp7.txt lsp8.txt lsp9.txt lsp10.txt > $(CURDIR)/$(B)/ref/codebook.c && \
	  ../../../../components/codec2/host/$(B)/gen lsp_cbd dlsp1.txt dlsp2.txt dlsp3.txt dlsp4.txt dlsp5.txt dlsp6.txt dlsp7.txt dlsp8.txt dlsp9.txt dlsp10.txt > $(CURDIR)/$(B)/ref/codebookd.c && \
	  ../../../../components/codec2/host/$(B)/gen lsp_cbjvm lspjvm1.txt lspjvm2.txt lspjvm3.txt > $(CURDIR)/$(B)/ref/codebookjvm.c && \
	  ../../../../components/codec2/host/$(B)/gen ge_cb gecb.txt > $(CURDIR)/$(B)/ref/codebookge.c && \
	  ../../../../components/codec2/host/$(B)/gen newamp1vq_cb train_120_1.txt train_120_2.txt > $(CURDIR)/$(B)/ref/codebooknewamp1.c && \
	  ../../../../components/codec2/host/$(B)/gen newamp1_energy_cb newamp1_energy_q.txt > $(CURDIR)/$(B)/ref/codebooknewamp1_energy.c && \
	  ../../../../components/codec2/host/$(B)/gen newamp2vq_cb codes_450.txt > $(CURDIR)/$(B)/ref/codebooknewamp2.c && \
	  ../../../../components/codec2/host/$(B)/gen newamp2_energy_cb newamp2_energy_q.txt > $(CURDIR)/$(B)/ref/codebooknewamp2_energy.c

$(B)/test_reference: test_codec2.c $(B)/ref/codebook.c
	$(CC) -O2 -w $(MODES) -I$(REF) -I$(TOP)/generated test_codec2.c \
	  $(addprefix $(REF)/,$(SRCS)) $(B)/ref/codebook*.c -o $@ -lm

test: $(B)/test_component $(B)/test_reference
	@echo "[component]"
	./$(B)/test_component $(WAV) $(B)/component
	@echo "[upstream desktop build]"
	./$(B)/test_reference $(WAV) $(B)/reference
	@for m in 3200 1600; do \
	  if cmp -s $(B)/component_$$m.raw $(B)/reference_$$m.raw; then echo "  $$m: identical to upstream"; \
	  else echo "  FAIL: $$m differs from upstream"; exit 1; fi; done
	@for f in $(TOP)/src/*.c $(TOP)/src/*.h; do \
	  cmp -s $$f $(REF)/$$(basename $$f) || { echo "  FAIL: $$f is not the upstream file"; exit 1; }; done; \
	 echo "  src/ is upstream, unmodified"
	@for f in $(TOP)/generated/*.c; do \
	  cmp -s $$f $(B)/ref/$$(basename $$f) || { echo "  FAIL: $$f differs from a fresh generation"; exit 1; }; done; \
	 echo "  generated/ matches a fresh generation"

clean:
	rm -rf $(B)
