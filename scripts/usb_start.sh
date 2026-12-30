#!/bin/sh
export PATH=/proc/boot:/bin:/usr/bin:/sbin:/usr/sbin
export LD_LIBRARY_PATH=/proc/boot:/lib:/usr/lib:/lib/dll

echo "=== PCIe root complex / VL805 init ==="
/sbin/pcie-vl805 -v

echo "=== Starting USB xHCI (VL805) ==="
/sbin/io-usb-otg -d xhci ioport=0x600000000,irq=175,iosize=0x10000
waitfor /dev/usb/io-usb-otg 5
waitfor /dev/usb/devu-hcd-xhci.so 5
/sbin/usb 2>&1

