/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: link.ld
 * Description: Linker script of the co-simulation programs: one flat image
 *              from address 0.
 */

OUTPUT_FORMAT("elf32-m68k")
ENTRY(_start)
SECTIONS
{
    . = 0;
    .text : { *(.text) }
    /DISCARD/ : { *(.comment) *(.note*) }
}
