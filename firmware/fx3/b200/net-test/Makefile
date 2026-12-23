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

all: $(OUT)/test_net_logic_A $(OUT)/test_net_logic_B

$(OUT)/test_net_logic_A: test_net_logic.c ../firmware/b200_net.c ../firmware/b200_net.h ../firmware/b200_const.h | $(OUT)
	$(CC) $(CFLAGS) -DNET_LAYOUT_B=0 $(INC) -o $@ test_net_logic.c ../firmware/b200_net.c
$(OUT)/test_net_logic_B: test_net_logic.c ../firmware/b200_net.c ../firmware/b200_net.h ../firmware/b200_const.h | $(OUT)
	$(CC) $(CFLAGS) -DNET_LAYOUT_B=1 $(INC) -o $@ test_net_logic.c ../firmware/b200_net.c
$(OUT):
	mkdir -p $@

check: all
	$(OUT)/test_net_logic_A
	$(OUT)/test_net_logic_B
	if [ -f $(NET_ELF) ]; then python3 -I test_net_desc.py $(NET_ELF) $(DMA4_ELF) --layout A; fi
	if [ -f $(NETB_ELF) ]; then python3 -I test_net_desc.py $(NETB_ELF) $(DMA4_ELF) --layout B; fi

clean:
	rm -rf $(OUT)
.PHONY: all check clean
