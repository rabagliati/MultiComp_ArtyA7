SCMonitor is a pain to rebuild.

However, there is empty space from 1E80 to 1FE0, so I assembled cpmboot.asm
and monkey-patched it into the SCMonitor-v100-R1-RC2014-08k-ROM.hex file.

there is a splice_cpmboot.sh patch script, which must be run before
convert.py is run to generate the SCMonitor-cpmboot.mem

now, from SCMonitor, just do

g1f00

to boot CP/M.

