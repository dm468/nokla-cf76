/* PMB8876 Teak DSP mask ROM 0801 (EL71), from pmb887x-emu-web bsp/rom/dsp/ (dumped from hardware) */
    .section .rodata
    .balign 16
    .global dsplle_prom_0801, dsplle_prom_0801_end, dsplle_drom_0801, dsplle_drom_0801_end
dsplle_prom_0801:
    .incbin "dsprom/0801-program-rom.bin"
dsplle_prom_0801_end:
    .balign 16
dsplle_drom_0801:
    .incbin "dsprom/0801-data-rom.bin"
dsplle_drom_0801_end:
    .section .note.GNU-stack,"",%progbits
