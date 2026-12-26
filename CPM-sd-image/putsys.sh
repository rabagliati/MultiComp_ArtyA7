#! /bin/bash -x

# ~/git/MultiComp_ArtyA7/Z80_CPM_basmon/source/build/ holds the cbios code

# Build strictly inside 0x0000..0x3FFF (16 KB / 32 x 512B sectors)
srec_cat \
  \( cpm.img -binary -crop 0x0000 0x1600 \) \
  \( cbios128.hex -intel -offset -0xD000 -crop 0x1600 0x4000 \) \
  -o ccp_bdos_cbios.img -binary

stat -c '%n %s bytes' ccp_bdos_cbios.img

lsblk | grep sd

echo dd if=ccp_bdos_cbios.img of=/dev/sdd
