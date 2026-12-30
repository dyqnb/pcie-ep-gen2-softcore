# pcie_ep_dma -- dyq pcie ep device 8010 最小 DMA 驱动
# 用法: make            (需要内核头文件: apt install linux-headers-$(uname -r))
#       sudo insmod pcie_ep_dma.ko && dmesg | tail
#       sudo rmmod pcie_ep_dma

obj-m += pcie_ep_dma.o
KDIR ?= /lib/modules/$(shell uname -r)/build
PWD  := $(shell pwd)

all:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
