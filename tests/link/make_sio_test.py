#!/usr/bin/env python3
"""Writes sio_test.ngc, a tiny cartridge for the link proof.

With interrupts off it loops forever: it copies SC0BUF, the last byte the
cable delivered, to 0x4100, counts in 0x4102, writes the count plus the buttons held to
SC0BUF (which sends it) and waits about 9000 ticks, so each console sends a byte
every few scanlines and keeps what the other sent in its work RAM.

    python3 make_sio_test.py OUT.ngc
"""
import struct
import sys

code = bytearray()
code += bytes([0x06, 0x07])                    # DI
loop = len(code)
code += bytes([0xC0, 0x50, 0x21])              # LD A,(0x50)
code += bytes([0xF1, 0x00, 0x41, 0x41])        # LD (0x4100),A
code += bytes([0xC1, 0x02, 0x41, 0x21])        # LD A,(0x4102)
code += bytes([0xC9, 0x61])                    # INC 1,A
code += bytes([0xF1, 0x02, 0x41, 0x41])        # LD (0x4102),A
code += bytes([0xC1, 0x82, 0x6F, 0x81])        # ADD A,(0x6F82): the buttons
code += bytes([0xF0, 0x50, 0x41])              # LD (0x50),A
code += bytes([0x22, 0x03])                    # LD B,3
outer = len(code)
code += bytes([0x20, 0x00])                    # LD W,0
inner = len(code)
code += bytes([0xC8, 0x1C, (inner - (len(code) + 3)) & 0xFF])   # DJNZ W,inner
code += bytes([0xCA, 0x1C, (outer - (len(code) + 3)) & 0xFF])   # DJNZ B,outer
code += bytes([0x68, (loop - (len(code) + 2)) & 0xFF])          # JR T,loop

rom = bytearray(0x10000)
rom[0:28] = b"COPYRIGHT BY SNK CORPORATION"
rom[0x1C:0x20] = struct.pack("<I", 0x200040)  # start PC
rom[0x20:0x22] = struct.pack("<H", 0x7777)    # catalog: no title's
rom[0x22] = 0
rom[0x23] = 0x10                              # colour
rom[0x24:0x30] = b"LINKTEST    "
rom[0x40:0x40 + len(code)] = code

with open(sys.argv[1], "wb") as f:
    f.write(rom)
