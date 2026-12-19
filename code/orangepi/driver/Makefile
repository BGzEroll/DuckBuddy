ifneq ($(KERNELRELEASE),)
obj-m := pdb_uart.o
else
KDIR ?= /lib/modules/$(shell uname -r)/build
all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules
endif
