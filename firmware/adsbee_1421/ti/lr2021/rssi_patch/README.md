# LR2021 per-packet signal level patch

Patch RAM for the LR2021 (ROM 1.24 only) that records each OOK packet's signal level and returns the newest levels with
GetRxFifoLevel. Written by a customer of Pants for Birds. `rssi.S` explains the hooks and the reply format.

`../lr2021_rssi_patch.hh` is generated from `rssi.S` and `rssi.ld`; rebuild it after changing either:

    ./build.sh            # writes ../lr2021_rssi_patch.hh
    ./build.sh --check    # fails if the checked-in header doesn't match the source

Needs ARC GNU binutils (`arc-elf32-as/ld/objcopy`); set `ARC_PREFIX=/path/to/bin/arc-elf32-` if they aren't on `PATH`.
