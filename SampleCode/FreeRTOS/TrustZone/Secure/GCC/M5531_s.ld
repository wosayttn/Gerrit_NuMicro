/*
 * Copyright (c) 2009-2021 Arm Limited. All rights reserved.
 *
 * @copyright SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the License); you may
 * not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an AS IS BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * +-----------------------+-------------+-------------+----+-----------------------------------------------------+
 * |  Memory region name   | Base addr   |    Size     |IDAU|  MCC load address + remarks                         |
 * +-----------------------+-------------+-------------+----+-----------------------------------------------------+
 * | ITCM                  | 0x1000_0000 | 0x0001_0000 | NS | 0x1000_0000; 64 kiB.                               |
 * | ITCM                  | 0x0000_0000 | 0x0001_0000 | S  | Secure alias for NS ITCM                            |
 * | FLASH                 | 0x1010_0000 | 0x0020_0000 | NS | 0x1010_0000; 2 MiB                                  |
 * | FLASH                 | 0x0010_0000 | 0x0020_0000 | S  | Secure alias for NS BRAM                            |
 * | SRAM01                | 0x3010_0000 | 0x0010_0000 | NS | 2 banks of 512 kiB; 3cc latency)                    |
 * | SRAM01                | 0x2010_0000 | 0x0010_0000 | S  | Secure alias for NS internal SRAM                   |
 * | DTCM                  | 0x3000_0000 | 0x0002_0000 | NS | 0x3000_0000; 128 kiB.                               |
 * | DTCM                  | 0x2000_0000 | 0x0002_0000 | S  | Secure alias for NS DTCM                            |
 * +-----------------------+-------------+-------------+----+-----------------------------------------------------+
 *
 *  Note: Ethos-U55 can access FLASH, internal SRAM 0,1 => activation buffers and
 *        the model should only be placed in those regions.
 *
 *  Note: Alias regions means that secure and non-secure addresses are mapped to the same physical
 *        memory banks.
 */

__STACKSEAL_SIZE = 8;
__STACK_SIZE = 0x00008000 - __STACKSEAL_SIZE;
__HEAP_SIZE  = 0x00008000;

/* System memory brief */
MEMORY
{
  ITCM   (rx)  : ORIGIN = 0x00000000, LENGTH = 0x00008000
  FLASH  (rx)  : ORIGIN = 0x00100000, LENGTH = 0x000F0000
  DTCM   (rwx) : ORIGIN = 0x20000000, LENGTH = 0x00010000
  NSC    (rwx) : ORIGIN = 0x001F0000, LENGTH = 0x00010000
  SRAM01 (rwx) : ORIGIN = 0x20100000, LENGTH = 0x00020000
}

/* Linker script to place sections and symbol values. Should be used together
 * with other linker script that defines memory regions ITCM and RAM.
 * It references following symbols, which must be defined in code:
 *   Reset_Handler : Entry of reset handler
 *
 * It defines following symbols, which code can use without definition:
 *   __exidx_start
 *   __exidx_end
 *   __copy_table_start__
 *   __copy_table_end__
 *   __zero_table_start__
 *   __zero_table_end__
 *   __etext
 *   __data_start__
 *   __preinit_array_start
 *   __preinit_array_end
 *   __init_array_start
 *   __init_array_end
 *   __fini_array_start
 *   __fini_array_end
 *   __data_end__
 *   __bss_start__
 *   __bss_end__
 *   __end__
 *   end
 *   __HeapLimit
 *   __StackLimit
 *   __StackTop
 *   __stack
 */
ENTRY(Reset_Handler)

SECTIONS
{
  .text.at_flash :
  {
    KEEP(*(.vectors))

    /**
     * All code goes here, with one exception of
     * all_ops_resolver object file. This code
     * instead placed on BRAM. See comment in the
     * BRAM section for details.
     **/
    *(EXCLUDE_FILE(*all_ops_resolver.o *hal.c.obj) .text*)

    KEEP(*(.init))
    KEEP(*(.fini))

    /* .ctors */
    *crtbegin.o(.ctors)
    *crtbegin?.o(.ctors)
    *(EXCLUDE_FILE(*crtend?.o *crtend.o) .ctors)
    *(SORT(.ctors.*))
    *(.ctors)

    /* .dtors */
    *crtbegin.o(.dtors)
    *crtbegin?.o(.dtors)
    *(EXCLUDE_FILE(*crtend?.o *crtend.o) .dtors)
    *(SORT(.dtors.*))
    *(.dtors)
    *(.rodata*)

    KEEP(*(.eh_frame*))
  } > FLASH

  __exidx_start = .;
  .ARM.exidx.at_flash :
  {
    *(.ARM.exidx* .gnu.linkonce.armexidx.*)
  } > FLASH
  __exidx_end = .;

  .zero.table.at_flash :
  {
    . = ALIGN(4);
    __zero_table_start__ = .;

    LONG (__bss_start__)
    LONG ((__bss_end__ - __bss_start__)/4) /* Size is in 32-bit words */

    __zero_table_end__ = .;
  } > FLASH

  .copy.table.at_flash :
  {
    . = ALIGN(4);
    __copy_table_start__ = .;

    /* Section to be copied - part 1: any data to be placed in SRAM */
    LONG (__etext)
    LONG (__data_start__)
    LONG ((__data_end__ - __data_start__)/4) /* Size is in 32-bit words */

    __copy_table_end__ = .;
  } > FLASH

  
  . = ALIGN(32);
  __start_NSC = .;
  .gnu.sgstubs . : ALIGN(32)
  {
    . = ALIGN(32);
    *(.gnu.sgstubs*)
    . = ALIGN(32);
  } > FLASH
  __end_NSC = .;

/**
   * Location counter can end up 2byte aligned with narrow Thumb code but
   * __etext is assumed by startup code to be the LMA of a section in DTCM
   * which must be 4byte aligned
   */
  __etext = ALIGN (4);

  .data :  AT (__etext)
  {
    __data_start__ = .;
    /* Picolibc / LLVM CRT0 symbols, defined inside the section (picolibc.ld form)
       so ld.lld honours them; the previous outside-section PROVIDE form did not. */
    PROVIDE(__data_start = .);
    PROVIDE(__arm32_tls_tcb_offset = 8);
    *(vtable)
    *(.data)
    *(.data.*)
    . = ALIGN(4);
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP(*(.preinit_array))
    PROVIDE_HIDDEN (__preinit_array_end = .);
    . = ALIGN(4);
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array))
    PROVIDE_HIDDEN (__init_array_end = .);
    . = ALIGN(4);
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP(*(SORT(.fini_array.*)))
    KEEP(*(.fini_array))
    PROVIDE_HIDDEN (__fini_array_end = .);
    KEEP(*(.jcr*))
    . = ALIGN(4);

    *(.ARM.extab* .gnu.linkonce.armextab.*)
    . = ALIGN(4);
    __data_end__ = .;
    PROVIDE(__data_size = __data_end__ - __data_start__);
    PROVIDE(__data_source = __etext);
  } > SRAM01

  .bss :
  {
    . = ALIGN(4);
    __bss_start__ = .;
    PROVIDE(__bss_start = .);
    *(.bss)
    *(.bss.*)
    *(COMMON)
    . = ALIGN(4);
    __bss_end__ = .;
    PROVIDE(__bss_size = __bss_end__ - __bss_start__);
  } > SRAM01


  /* TLS (picolibc errno etc.): explicit .tdata/.tbss in SRAM01, placed here in
     address order (before .heap/.stack). As orphans ld.lld places .tbss after
     .stack, and its region check then reports a region overflow. __tls_base
     must point at the TLS block (ADDR(.tdata)), not at .data. */
  .tdata : AT(__etext + (__data_end__ - __data_start__))
  {
    . = ALIGN(4);
    *(.tdata)
    *(.tdata.*)
    *(.gnu.linkonce.td.*)
    . = ALIGN(4);
  } > SRAM01
  PROVIDE(__tdata_source = LOADADDR(.tdata));
  PROVIDE(__tdata_size = SIZEOF(.tdata));
  .tbss :
  {
    . = ALIGN(4);
    *(.tbss)
    *(.tbss.*)
    *(.gnu.linkonce.tb.*)
    . = ALIGN(4);
  } > SRAM01
  PROVIDE(__tls_base = ADDR(.tdata));
  PROVIDE(__tbss_offset = ADDR(.tbss) - ADDR(.tdata));
  PROVIDE(__tbss_size = SIZEOF(.tbss));

  /* .noinit: variables that must not be initialised.
     NOLOAD so ld.lld assigns it no Flash load address and it cannot overlap .dtcm.init. */
  .noinit (NOLOAD) :
  {
    . = ALIGN(4);
    *(.noinit)
    *(.noinit.*)
    . = ALIGN(4);
  } > SRAM01

  __sram_total = ALIGN(4);
  ASSERT( __sram_total < (ORIGIN(SRAM01) + LENGTH(SRAM01)), "SRAM01 overflow")

  .heap (NOLOAD) :
  {
    . = ALIGN(8);
    __end__ = .;
    PROVIDE(end = .);
    . = . + __HEAP_SIZE;
    . = ALIGN(8);
    __HeapLimit = .;
    PROVIDE(__heap_start = __end__);
    PROVIDE(__heap_end = __HeapLimit);
    PROVIDE(__heap_size = __HEAP_SIZE);
  } > DTCM

  .stack (ORIGIN(DTCM) + LENGTH(DTCM) - __STACK_SIZE - __STACKSEAL_SIZE) (NOLOAD) :
  {
    . = ALIGN(8);
    __StackLimit = .;
    PROVIDE(__stack_limit = __StackLimit);
    PROVIDE(__STACK_LIMIT = __StackLimit);
    . = . + __STACK_SIZE;
    . = ALIGN(8);
    __StackTop = .;
    PROVIDE(__stack = __StackTop);
    PROVIDE(__INITIAL_SP = __StackTop);
  } > DTCM
 
  .statck_seal (ORIGIN(DTCM) + LENGTH(DTCM) - __STACKSEAL_SIZE) (NOLOAD) :
  {
    . = ALIGN(8);
    PROVIDE(__StackSeal = .);
    PROVIDE(__STACK_SEAL = __StackSeal);
    PROVIDE(__stack_seal = __StackSeal);
    . = . + __STACKSEAL_SIZE;
    . = ALIGN(8);
  }
  PROVIDE(__StackSeal = __StackTop);

  /* Check if data + heap + stack exceeds DTCM limit */
  ASSERT(__StackLimit >= __HeapLimit, "region DTCM overflowed with stack")
}
