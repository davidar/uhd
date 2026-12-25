# Offline tests of the net firmware (no board): `make check` builds the logic test for each configuration and runs it,
# then checks the descriptors in whichever firmware builds exist under BUILDS (see ../NET_NOTES.md "Testing").
# FX3FWROOT: the FX3 SDK firmware directory, as for the firmware build. OUT: where the test binaries go. BUILDS: a
# directory with one firmware build tree per variant (b-dma4, b-netA, b-netB, ...), each built with `make` in a copy
# of ../firmware and the switches the variant names.
ifndef FX3FWROOT
$(error FX3FWROOT is not set (the FX3 SDK firmware directory, see ../../README.md))
endif
OUT    ?= out
BUILDS ?= $(OUT)
INC   = -I../firmware -I../common -I$(FX3FWROOT)/fw_lib/1_3_5/inc
CFLAGS = -O1 -g -Wall -Wextra -Wno-unused-parameter -DB200_NET=1 -DCYU3P_FX3=1 -D__CYU3P_TX__=1
NET_ELF  ?= $(BUILDS)/b-netA/firmware/b200_main.elf
NETB_ELF ?= $(BUILDS)/b-netB/firmware/b200_main.elf
DMA4_ELF ?= $(BUILDS)/b-dma4/firmware/b200_main.elf
# net2 builds: default, NET2_DATA_BUFS=2, NET_MAX_SEGMENT=8192; their descriptors are compared with layout B's net ELF
NET2_ELF   ?= $(BUILDS)/b-net2/firmware/b200_main.elf
NET2D2_ELF ?= $(BUILDS)/b-net2d2/firmware/b200_main.elf
NET2S8K_ELF ?= $(BUILDS)/b-net2s8k/firmware/b200_main.elf

all: $(OUT)/test_net_logic_A $(OUT)/test_net_logic_B $(OUT)/test_net2_logic_B $(OUT)/test_net2_logic_B2 $(OUT)/test_net2_logic_B8k \
     $(OUT)/test_net23_logic_id $(OUT)/test_net3_logic $(OUT)/test_net3_logic_id $(OUT)/test_dfu_logic

$(OUT)/test_net_logic_A: test_net_logic.c ../firmware/b200_net.c ../firmware/b200_net.h ../firmware/b200_const.h | $(OUT)
	$(CC) $(CFLAGS) -DNET_LAYOUT_B=0 $(INC) -o $@ test_net_logic.c ../firmware/b200_net.c
$(OUT)/test_net_logic_B: test_net_logic.c ../firmware/b200_net.c ../firmware/b200_net.h ../firmware/b200_const.h | $(OUT)
	$(CC) $(CFLAGS) -DNET_LAYOUT_B=1 $(INC) -o $@ test_net_logic.c ../firmware/b200_net.c
# net2: the default, the 2-buffer data pair variant, the 8192-byte segment alternative
NET2_SRC = test_net_logic.c ../firmware/b200_net.c ../firmware/b200_net.h ../firmware/b200_const.h
$(OUT)/test_net2_logic_B: $(NET2_SRC) | $(OUT)
	$(CC) $(CFLAGS) -DNET_LAYOUT_B=1 -DB200_NET2=1 -DNET2_DATA_BUFS=1 $(INC) -o $@ test_net_logic.c ../firmware/b200_net.c
$(OUT)/test_net2_logic_B2: $(NET2_SRC) | $(OUT)
	$(CC) $(CFLAGS) -DNET_LAYOUT_B=1 -DB200_NET2=1 -DNET2_DATA_BUFS=2 $(INC) -o $@ test_net_logic.c ../firmware/b200_net.c
$(OUT)/test_net2_logic_B8k: $(NET2_SRC) | $(OUT)
	$(CC) $(CFLAGS) -DNET_LAYOUT_B=1 -DB200_NET2=1 -DNET2_DATA_BUFS=1 -DNET_MAX_SEGMENT=8192 $(INC) -o $@ test_net_logic.c ../firmware/b200_net.c
# build identity injected the way the makefile passes it (the other net2 builds check the id-0 case)
$(OUT)/test_net23_logic_id: $(NET2_SRC) | $(OUT)
	$(CC) $(CFLAGS) -DNET_LAYOUT_B=1 -DB200_NET2=1 -DNET2_DATA_BUFS=1 -DNET_BUILD_ID=0x1234abcdu '-DNET_BUILD_ID_HEX="1234abcd"' \
	    -DNET_BUILD_DATE=20261224u -DNET_BUILD_DIRTY=1 $(INC) -o $@ test_net_logic.c ../firmware/b200_net.c
# net3: no vendor data pair, the NCM function is if0 + if1
$(OUT)/test_net3_logic: $(NET2_SRC) | $(OUT)
	$(CC) $(CFLAGS) -DNET_LAYOUT_B=1 -DB200_NET2=1 -DB200_NET3=1 $(INC) -o $@ test_net_logic.c ../firmware/b200_net.c
$(OUT)/test_net3_logic_id: $(NET2_SRC) | $(OUT)
	$(CC) $(CFLAGS) -DNET_LAYOUT_B=1 -DB200_NET2=1 -DB200_NET3=1 -DNET_BUILD_ID=0x1234abcdu '-DNET_BUILD_ID_HEX="1234abcd"' \
	    -DNET_BUILD_DATE=20261224u -DNET_BUILD_DIRTY=1 '-DNET_IMAGE_TAG="test-net3"' $(INC) -o $@ test_net_logic.c ../firmware/b200_net.c
# net3's DFU interface (b200_dfu.c)
$(OUT)/test_dfu_logic: test_dfu_logic.c ../firmware/b200_dfu.c ../firmware/b200_dfu.h ../firmware/b200_sha256.c ../firmware/b200_sha256.h | $(OUT)
	$(CC) $(CFLAGS) -DB200_NET2=1 -DB200_NET3=1 $(INC) -o $@ test_dfu_logic.c ../firmware/b200_dfu.c ../firmware/b200_sha256.c
$(OUT):
	mkdir -p $@

check: all
	$(OUT)/test_net_logic_A
	$(OUT)/test_net_logic_B
	$(OUT)/test_net2_logic_B
	$(OUT)/test_net2_logic_B2
	$(OUT)/test_net2_logic_B8k
	$(OUT)/test_net23_logic_id
	$(OUT)/test_net3_logic
	$(OUT)/test_net3_logic_id
	$(OUT)/test_dfu_logic
	if [ -f $(NET_ELF) ]; then python3 -I test_net_desc.py $(NET_ELF) $(DMA4_ELF) --layout A; fi
	if [ -f $(NETB_ELF) ]; then python3 -I test_net_desc.py $(NETB_ELF) $(DMA4_ELF) --layout B; fi
	if [ -f $(NET2_ELF) ]; then python3 -I test_net_desc.py $(NET2_ELF) $(DMA4_ELF) --layout B --vs-net $(NETB_ELF); fi
	if [ -f $(NET2D2_ELF) ]; then python3 -I test_net_desc.py $(NET2D2_ELF) $(DMA4_ELF) --layout B --vs-net $(NETB_ELF); fi
	if [ -f $(NET2S8K_ELF) ]; then python3 -I test_net_desc.py $(NET2S8K_ELF) $(DMA4_ELF) --layout B --max-segment 8192 --vs-net $(NETB_ELF); fi

clean:
	rm -rf $(OUT)
.PHONY: all check clean
