#! /bin/bash -x

# ~/git/MultiComp_ArtyA7/Z80_CPM_basmon/source/build/ holds the cbios code

# Build strictly inside 0x0000..0x3FFF (16 KB / 32 x 512B sectors)

# CPM includes CCP+BDOS
CPM_HEX="../Z80_CPM_basmon/hexFiles/CPM22.HEX"
BIOS_HEX="../Z80_CPM_basmon/source/build/cbios128.hex"
srec_cat \
    \( \
        \( $CPM_HEX --intel -crop 0xD000 0xE600 \) \
        \( $BIOS_HEX --intel \) \
    \) -offset -0xD000 \
    -o ccp_bdos_cbios.img -binary

stat -c '%n %s bytes' ccp_bdos_cbios.img

lsblk | grep sd

echo dd if=ccp_bdos_cbios.img of=/dev/sdd
