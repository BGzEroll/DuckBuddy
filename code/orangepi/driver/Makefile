ifneq ($(KERNELRELEASE),)
obj-m := pdb_uart.o
else
KDIR ?= /lib/modules/$(shell uname -r)/build
CROSS_COMPILE ?= $(if $(filter aarch64,$(shell uname -m)),,aarch64-linux-gnu-)
all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) ARCH=arm64 CROSS_COMPILE="$(CROSS_COMPILE)" modules
endif
