/*

MIT License

Copyright (c) 2026 PCSX-Redux authors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

*/

#pragma once

#include <stdint.h>

#include "z80.hh"

// A Sega Master System: a Z80, a VDP in mode 4, the SN76489 PSG and two
// controller ports. The memory is a 48K ROM in the three 16K slots, 8K of RAM
// mirrored into the top, and the Sega mapper registers at the very top. The FM
// chip, the light phaser and the second mapper styles are not modelled.

namespace sms {

constexpr uint32_t c_clock = 3579545;   // NTSC Z80 clock
constexpr uint32_t c_lineCycles = 228;  // 3579545 / 60 / 262, rounded
constexpr uint32_t c_lines = 262;       // NTSC
constexpr uint32_t c_activeLines = 192;
constexpr uint32_t c_frameCycles = c_lineCycles * c_lines;

// A VDP register write, as the line it happened on. The renderer uses these for
// raster splits (a status bar locked while the field scrolls).
struct RegWrite {
    uint16_t line;
    uint8_t reg;
    uint8_t value;
};
constexpr uint32_t c_maxRegWrites = 512;

struct VDP {
    uint8_t vram[0x4000];
    uint16_t cram[32];  // 6-bit BGR, one per colour
    uint8_t reg[16];
    uint16_t addr;
    uint8_t code;
    uint8_t readBuffer;
    uint8_t status;
    bool latched;      // the control port is mid pair
    uint8_t lineLeft;  // the line-interrupt counter
    bool frameIrq;
    bool lineIrq;
};

struct Bus {
    static inline uint32_t read(const uint8_t* mem, uint32_t a) { return mem[a]; }
    static bool write(uint8_t* mem, uint32_t a, uint32_t v);
    static uint32_t in(z80::State& st, uint32_t port, uint32_t cyc);
    static bool out(z80::State& st, uint32_t port, uint32_t v, uint32_t cyc);
};

typedef z80::Stop (*Core)(z80::State& st, uint32_t budget);

extern uint8_t g_mem[65540];
extern z80::State* g_cpu;
extern VDP g_vdp;
extern RegWrite g_regWrites[c_maxRegWrites];
extern uint32_t g_regWriteCount;
extern uint8_t g_port1;  // controller port A, active-low (U D L R TL TR ..)
extern uint8_t g_port2;  // controller port B
extern uint32_t g_frame;

z80::Stop interpCore(z80::State& st, uint32_t budget);

// Loads a .sms image (<= 48K). The state can live in the scratchpad.
void init(z80::State* cpu, Core core, const uint8_t* rom, uint32_t romSize);
void runFrame();

}  // namespace sms
