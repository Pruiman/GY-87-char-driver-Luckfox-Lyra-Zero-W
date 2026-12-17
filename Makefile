# Out-of-tree build of gy87.ko for the Luckfox Lyra.
#
# A module only loads into the exact kernel it was built against (the
# "vermagic" string must match), so KDIR has to point at the kernel tree
# from the Lyra SDK that produced the image on the board - not at any
# other 6.1 kernel.
#
#   make SDK=~/Luckfox_Lyra_SDK
#
# The toolchain path is the one Luckfox's own module example uses. The
# kernel tree must have been built once through the SDK (./build.sh
# kernel), which is what leaves behind the configuration and
# Module.symvers a module build needs.
#
# Host-side checks, no kernel needed:
#   make test

obj-m := gy87.o

# where the Luckfox Lyra SDK was unpacked; KDIR and the toolchain are
# derived from it, but either can be overridden on the command line
SDK           ?= $(HOME)/Luckfox_Lyra_SDK
KDIR          ?= $(firstword $(wildcard $(SDK)/kernel-6.1 $(SDK)/kernel) $(SDK)/kernel)
ARCH          ?= arm
CROSS_COMPILE ?= $(SDK)/prebuilts/gcc/linux-x86/arm/gcc-arm-10.3-2021.07-x86_64-arm-none-linux-gnueabihf/bin/arm-none-linux-gnueabihf-

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) ARCH=$(ARCH) CROSS_COMPILE=$(CROSS_COMPILE) modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
	rm -f test_bmp180

test: test_bmp180
	./test_bmp180

test_bmp180: test_bmp180.c bmp180_comp.h gy87_uapi.h
	gcc -Wall -Wextra -O2 -o $@ test_bmp180.c

.PHONY: all clean test
