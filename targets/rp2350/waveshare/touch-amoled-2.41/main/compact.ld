/* Fragment for SRAM-constrained native apps. The cache stays enabled for
   both flash and PSRAM. UI workspaces have no initializers and are cleared
   before Gea's constructors. Keep native state, USB and DMA buffers internal. */
SECTIONS
{
    .cold_text : {
        *libgcc.a:*(.text* .rodata*)
        *libc.a:*lib_a-mem*.o(.text* .rodata*)
        *libm.a:*(.text* .rodata*)
        *canvas.cpp.o(.text* .rodata*)
        . = ALIGN(4);
    } > FLASH
}
INSERT BEFORE .rodata;
SECTIONS
{
    .native_hot : {
        __gea_hot_start = .;
        *.ram.cpp.o(.text* .rodata*)
        /* The identity registry publishes pages with compare_exchange. */
        *(.bss._ZZN3gea9framework8identity* .bss.*gStaticGradientCaches* .bss.*slotLockByBank*)
        . = ALIGN(16);
        __gea_hot_end = .;
    } > RAM AT> FLASH
    __gea_hot_src = LOADADDR(.native_hot);
}
INSERT BEFORE .data;
SECTIONS
{
    .external_data 0x117c0000 : {
        __gea_data_start = .;
        *(.data._ZN12_GLOBAL__N_111gClipDamageE .data._ZN12_GLOBAL__N_114gDisplayCanvasE
          .data._ZN12_GLOBAL__N_17gEventsE .data.caseconv_table)
        *(.data._ZN3gea* .data._ZZN3gea* .data._ZGVZN3gea*)
        *libgea_app_geatsc.a:*(.data*)
        . = ALIGN(8);
        __gea_data_end = .;
    } AT> FLASH
    __gea_data_src = LOADADDR(.external_data);
    ASSERT(SIZEOF(.external_data) <= 64K, "UI initialized data exceeds 64 KiB")
    .external_bss 0x117d0000 (NOLOAD) : {
        __gea_external_start = .;
        *(.bss._ZZZN3gea8embedded2ui*drawTransformedLinearGradient*)
        *(.bss._ZN3gea8embedded* .bss._ZZN3gea[0-8]* .bss._ZZN3gea9framework8graphics10CanvasMath*
          .bss._ZZN3gea9framework8graphics10ImageStore*)
        /* The input service takes exclusive locks. Keep its atomics and
           guard words in SRAM, where the M33 can complete a store-exclusive. */
        *(.bss._ZN3gea9framework8graphics*s_occlBits* .bss._ZN3gea3css* .bss._ZN3gea6detail*)
        *libgea_app_geatsc.a:*(.bss._ZN* .bss._ZZ* .bss._ZL*)
        . = ALIGN(8);
        __gea_external_end = .;
    }
    ASSERT(SIZEOF(.external_bss) <= 128K, "UI workspace exceeds 128 KiB")
}
INSERT BEFORE .flash_end;
