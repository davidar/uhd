#
# Copyright 2013-2014 Ettus Research LLC
# Copyright 2019 Ettus Research, a National Instruments Brand
#
# SPDX-License-Identifier: GPL-3.0-or-later
#

HEX_OUT = usrp_b200_fw.hex

all:$(HEX_OUT)

# Pull in the Cypress SDK files to build the firmware
include $(FX3FWROOT)/firmware/common/fx3_build_config.mak

ifndef OC
	OC	= arm-none-eabi-objcopy
endif

MODULE = b200_main

SOURCE += $(MODULE).c b200_i2c.c b200_usb_descriptors.c ../common/common_helpers.c ../common/common_descriptors.c cyfxtx.c

# net firmware (../NET_NOTES.md): a CDC-NCM function on the ctrl pair. `make B200_NET=0` builds the vendor-only firmware
# (dma4) as it was. NET_LAYOUT_B=1 (default): CDC interfaces 3+4 after the three vendor interfaces; 0 = layout A.
# NET_MAC_ADDR: the iMACAddress, 12 hex digits (default 02B210000001, a locally administered unicast address).
B200_NET ?= 1
NET_LAYOUT_B ?= 1
# B200_NET2=1 (default; ../NET_NOTES.md "DMA heap"): NCM IN 4 x 16 KiB, NCM OUT 4 x one NTB, the data pair
# NET2_DATA_BUFS x 16 KiB per direction. NET_MAX_SEGMENT (wMaxSegmentSize, 1514 to 8192, default 1514) sets
# dwNtbOutMaxSize unless NET_NTB_OUT_MAX is given. B200_NET2=0 builds the first net firmware (dma4's data pair).
B200_NET2 ?= 1
NET2_DATA_BUFS ?= 1
NET_MAX_SEGMENT ?= 1514
# NET_CPU_METER=1 adds a lowest-priority busy-loop thread whose loop count (GET_NET_STATS [44]) measures the CPU share
# the rest of the firmware takes (../NET_NOTES.md "Who gets the CPU"). Off by default: the chip then never idles.
NET_CPU_METER ?= 0
ifeq ($(B200_NET),1)
SOURCE += b200_net.c
CCFLAGS += -DB200_NET=1 -DNET_LAYOUT_B=$(NET_LAYOUT_B) -DNET_CPU_METER=$(NET_CPU_METER)
ifdef NET_MAC_ADDR
ifneq ($(shell echo '$(NET_MAC_ADDR)' | grep -xE '[0-9A-Fa-f]{12}'),$(NET_MAC_ADDR))
$(error NET_MAC_ADDR must be 12 hex digits)
endif
CCFLAGS += "-DNET_MAC_CHARS=$(shell echo '$(NET_MAC_ADDR)' | tr a-f A-F | sed "s/./'&',/g; s/,$$//")"
endif
ifeq ($(B200_NET2),1)
CCFLAGS += -DB200_NET2=1 -DNET2_DATA_BUFS=$(NET2_DATA_BUFS) -DNET_MAX_SEGMENT=$(NET_MAX_SEGMENT)
ifdef NET_NTB_OUT_MAX
CCFLAGS += -DNET_NTB_OUT_MAX=$(NET_NTB_OUT_MAX)
endif
endif
endif

INCFLAGS = -I../common

LDLIBS  += \
	"$$ARMGCC_INSTALL_PATH"/arm-none-eabi/lib/libm.a

ifeq ($(CYFXBUILD),arm)
	SOURCE_ASM=cyfx_startup.S
else
	SOURCE_ASM=cyfx_gcc_startup.S
endif

C_OBJECT=$(SOURCE:%.c=./%.o)
A_OBJECT=$(SOURCE_ASM:%.S=./%.o)

EXES = $(MODULE).$(EXEEXT)

$(MODULE).$(EXEEXT): $(A_OBJECT) $(C_OBJECT)
	$(LINK) $(LINKFLAGS)

cyfxtx.c:
	cp $(FX3FWROOT)/fw_build/fx3_fw/cyfxtx.c .

cyfx_startup.S:
	cp $(FX3FWROOT)/fw_build/fx3_fw/cyfx_startup.S .

cyfx_gcc_startup.S:
	cp $(FX3FWROOT)/fw_build/fx3_fw/cyfx_gcc_startup.S .

$(C_OBJECT) : %.o : %.c
	$(COMPILE) $(INCFLAGS)

$(A_OBJECT) : %.o : %.S
	$(ASSEMBLE)

clean:
	rm -f ./$(MODULE).$(EXEEXT)
	rm -f ./$(MODULE).map
	rm -f ./*.o
	rm -f ../common/*.o
	rm -f cyfxtx.c cyfx_startup.S cyfx_gcc_startup.S

$(HEX_OUT): $(C_OBJECT) $(A_OBJECT) $(EXES)
	$(OC) -O ihex $(EXES) $@

#[]#
