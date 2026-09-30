OUTPUT_ARCH(riscv)
SEARCH_DIR(.)

RAM_BASE = sasos_ram_start_addr; /* libsasos.a */
RAM_SIZE = sasos_ram_length;
__global_pointer$ = sasos_global_pointer;
malloc = sasos_mem_malloc;
calloc = sasos_mem_calloc;
realloc = sasos_mem_realloc;
memalign = sasos_mem_memalign;
free = sasos_mem_free;

#ifdef RUN_ON_XIP
/* Execute in XIP mode on Flash */
ROM_BASE = sasos_rom_start_addr;
ROM_SIZE = sasos_rom_length;

MEMORY{
    sram : ORIGIN = RAM_BASE, LENGTH = RAM_SIZE
    rom : ORIGIN = ROM_BASE, LENGTH = ROM_SIZE
}
#else
/* Execute in Sram */
MEMORY{
    sram : ORIGIN = RAM_BASE, LENGTH = RAM_SIZE
}
REGION_ALIAS("rom", sram);
#endif

ENTRY(_start)

/* now define the output sections  */
SECTIONS
{
    /*
     * NOTICE: all sections must be aligined at 4 bytes
     */

    .text :                             /* collect all sections that should go into FLASH after startup */
    {
        . = ALIGN(4);
        __text_start = .;
        KEEP(*(.text.boot))
        *(SORT_BY_ALIGNMENT(.text) SORT_BY_ALIGNMENT(.text.*)) /* all .text sections (code) */
        . = ALIGN(4);
        __text_end = .;
    } > rom                             /* put all the above into ROM */

    .rodata :                           /* collect all read only data */
    {
        . = ALIGN(4);
        *(SORT_BY_ALIGNMENT(.rodata) SORT_BY_ALIGNMENT(.rodata.*))            /* all .rodata sections (constants, strings, etc.)  */
        . = ALIGN(4);
        PROVIDE_HIDDEN(__ctor_list = .);
        KEEP(*(.init_array.*))
        KEEP(*(.init_array))
        KEEP(*(.ctors.*))
        KEEP(*(.ctors))
        PROVIDE_HIDDEN(__ctor_end = .);
        . = ALIGN(4);
    } > rom                             /* put all the above into ROM */

    /*
     * Placing sbss and sdata to the beginning of sram is an optimization
     * for variable access by global pointer register.
     * Only effective for sram and rom are different memory areas.
     */
    .sbss :
    {
        . = ALIGN(4);
        __sbss_start = .;
        *(SORT_BY_ALIGNMENT(.sbss*))
        *(.gnu.linkonce.sb.*)
        . = ALIGN(4);
        __sbss_end = .;
    } > sram

    /*
     * collect all data sections that go into RAM
     */
    .data :
    {
        . = ALIGN(4);
        __data_start = .;
        *(SORT_BY_ALIGNMENT(.srodata) SORT_BY_ALIGNMENT(.srodata.*))
        *(SORT_BY_ALIGNMENT(.sdata) SORT_BY_ALIGNMENT(.sdata.*) SORT_BY_ALIGNMENT(.sdata2.*))
        *(SORT_BY_ALIGNMENT(.data) SORT_BY_ALIGNMENT(.data.*))                /* all .data sections  */
        *(COMMON)
        . = ALIGN(4);
        __data_end = .;
    } > sram AT > rom
    __data_source = LOADADDR(.data);
    __data_size = SIZEOF(.data);
    /* ASSERT(SIZEOF(.data) == 0, "Should not use any normal global data, use thread local storage instead") */

    /*
    * TLS relocations are offsets relative to the address
    * of the first TLS symbol. That means we just need to
    * allocate them all together so that the TLS region
    * is compact when allocated for each thread.
    */

    /*
     * TLS initialization data is loaded into RAM so that
     * each thread can get its values initialized from there
     * at startup
     */
    .tdata :
    {
        . = ALIGN(4);
        __tdata_start = .;
        *(.tdata .tdata.* .gnu.linkonce.td.*)
        . = ALIGN(4);
        __tdata_end = .;
    } > rom
    __tdata_source = LOADADDR(.tdata);
    __tdata_size = SIZEOF(.tdata);

    /*
     * TLS zeroed data is relocated as if it immediately followed
     * the tdata values. However, the linker 'magically' erases the
     * memory allocation so that no RAM is consumed by this
     * section
     */
    .tbss :
    {
        . = ALIGN(4);
        *(.tbss .tbss.* .gnu.linkonce.tb.*)
        *(.tcommon)
        . = ALIGN(4);
        __tbss_end = .;
    } > rom
    __tls_size = __tbss_end - __tdata_start;
    __tbss_size = __tls_size - __tdata_size;
    PROVIDE( __tbss_offset = ADDR(.tbss) - ADDR(.tdata) );
    PROVIDE( __tls_align = MAX(ALIGNOF(.tdata), ALIGNOF(.tbss)) );

    .bss (NOLOAD) : ALIGN(4) {
        __bss_start = .;
        *(SORT_BY_ALIGNMENT(.bss))
        *(SORT_BY_ALIGNMENT(.bss.*))
        *(COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > sram

    PROVIDE( _end = . );
    PROVIDE( end = . );

    /* heap use SASOS's heap */

    .end_mem (NOLOAD) : ALIGN(4) {
        _end_mem = . ;  /* genappcfg.sh use this section to generate sasoscfg.json */
    } > sram

    .end_fw (NOLOAD) : ALIGN(4) {
        _end_fw = . ;
    } > rom
}
