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
// mirrored into the top. Bank switching, sprite zoom, sprite collision, the FM
// chip and the light phaser are not modelled. Neither is reading at e000 what was
// written at c000, only the other way round.

namespace sms {

constexpr uint32_t c_clock = 3579545;   // NTSC Z80 clock
constexpr uint32_t c_lineCycles = 228;
constexpr uint32_t c_lines = 262;       // NTSC
constexpr uint32_t c_activeLines = 192;
constexpr uint32_t c_frameCycles = c_lineCycles * c_lines;

// The VDP as the picture sees it, from a line on. A new one starts wherever a
// register that matters to the picture changes.
struct Span {
    uint16_t line;
    uint8_t mode;     // register 0
    uint8_t control;  // register 1
    uint8_t names;    // register 2
    uint8_t backdrop; // register 7
    uint8_t scrollX;  // register 8
};
constexpr uint32_t c_maxSpans = 193;

struct VDP {
    uint8_t vram[0x4000] __attribute__((aligned(4)));
    uint8_t cram[32];       // --BBGGRR
    uint8_t reg[16];
    uint16_t addr;
    uint8_t code;
    uint8_t readBuffer;
    bool latched;           // the control port is mid pair
    uint8_t lineLeft;       // the line interrupt counter
    bool frameIrq;
    bool lineIrq;
    uint8_t scrollY;        // register 9, which only counts from the next frame
    bool cramChanged;
    uint8_t patternChanged[512] __attribute__((aligned(4)));  // any 32 bytes of VRAM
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
extern Span g_spans[c_maxSpans];
extern uint32_t g_spanCount;
extern uint8_t g_port1;  // controller port A, active-low (U D L R TL TR ..)
extern uint8_t g_port2;  // controller port B
extern uint32_t g_frame;

z80::Stop interpCore(z80::State& st, uint32_t budget);

// A .sms image of up to 48K. The state can live in the scratchpad. The recompiler
// has to be told that pages 00 to bf and e0 to ff are slow, since their stores are
// not plain ones.
void init(z80::State* cpu, Core core, const uint8_t* rom, uint32_t romSize);
void runFrame();
// The button on the console.
void pause();

}  // namespace sms
