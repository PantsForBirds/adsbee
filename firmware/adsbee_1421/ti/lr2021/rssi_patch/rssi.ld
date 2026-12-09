rom_build_jli = 0xB3A4;
rom_set_jli   = 0xBC60;
rom_stat      = 0x112CC;
rom_sysdisp   = 0x2588;
SECTIONS { . = 0x101000; .text : { *(.text) } /DISCARD/ : { *(.ARC.attributes) *(.comment) } }
