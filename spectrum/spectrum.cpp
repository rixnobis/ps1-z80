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

#include "spectrum.hh"

namespace zx {

uint8_t g_mem[65540] __attribute__((aligned(16)));
z80::State* g_cpu;
Event g_events[c_maxEvents];
uint32_t g_eventCount;
uint8_t g_ulaStart, g_ula;
uint8_t g_keys[8];
uint8_t g_joystick;
uint32_t g_frame;

static Core s_core;
static uint32_t s_frameStart;

uint32_t Bus::in(z80::State&, uint32_t port, uint32_t) {
    if (!(port & 1)) {
        uint32_t v = 0x1f;
        for (uint32_t r = 0; r < 8; r++) {
            if (!((port >> (8 + r)) & 1)) v &= g_keys[r];
        }
        // With no tape playing, EAR follows the speaker bit.
        return v | 0xa0 | ((g_ula & 0x10) << 2);
    }
    if (!(port & 0x20)) return g_joystick;
    return 0xff;
}

bool Bus::out(z80::State&, uint32_t port, uint32_t v, uint32_t cyc) {
    if (port & 1) return false;
    v &= 0x1f;
    if (((v ^ g_ula) & 0x17) && g_eventCount < c_maxEvents) {
        g_events[g_eventCount].t = cyc - s_frameStart;
        g_events[g_eventCount++].v = v;
    }
    g_ula = v;
    return false;
}

void init(z80::State* cpu, Core core, const uint8_t* rom) {
    g_cpu = cpu;
    s_core = core;
    uint8_t* p = (uint8_t*)cpu;
    for (uint32_t i = 0; i < sizeof(*cpu); i++) p[i] = 0;
    for (uint32_t i = 0; i < 65540; i++) g_mem[i] = 0;
    for (uint32_t i = 0; i < 16384; i++) g_mem[i] = rom[i];
    // The recompiler reads a pair at ffff as two adjacent bytes.
    g_mem[0x10000] = g_mem[0];
    for (uint32_t r = 0; r < 8; r++) g_keys[r] = 0x1f;
    g_joystick = 0;
    g_ula = g_ulaStart = 7;
    g_frame = g_eventCount = 0;
    s_frameStart = 0;
    cpu->mem = g_mem;
    cpu->af = cpu->sp = 0xffff;
}

bool loadSna(const uint8_t* s, uint32_t size) {
    if (size != 49179) return false;
    z80::State& c = *g_cpu;
    auto w = [&](uint32_t at) -> uint16_t { return s[at] | (s[at + 1] << 8); };
    c.i = s[0];
    c.hl2 = w(1), c.de2 = w(3), c.bc2 = w(5), c.af2 = w(7);
    c.hl = w(9), c.de = w(11), c.bc = w(13), c.iy = w(15), c.ix = w(17);
    c.iff1 = c.iff2 = (s[19] >> 2) & 1;
    c.r = s[20];
    c.af = w(21);
    c.sp = w(23);
    c.im = s[25];
    g_ula = g_ulaStart = s[26] & 7;
    for (uint32_t i = 0; i < 49152; i++) g_mem[0x4000 + i] = s[27 + i];
    // The program counter is on the stack.
    c.pc = g_mem[c.sp] | (g_mem[(c.sp + 1) & 0xffff] << 8);
    c.sp += 2;
    c.halted = 0;
    return true;
}

void runFrame() {
    z80::State& c = *g_cpu;
    const uint32_t end = s_frameStart + c_frameCycles;
    g_ulaStart = g_ula;
    g_eventCount = 0;
    // The interrupt line is held for 32 T-states.
    while ((int32_t)(s_frameStart + 32 - c.cycles) > 0) {
        if (z80::interrupt(c)) break;
        if (s_core(c, 1) == z80::Stop::Halt) z80::skipHalt(c, 4);
    }
    while ((int32_t)(end - c.cycles) > 0) {
        if (s_core(c, end - c.cycles) == z80::Stop::Halt) z80::skipHalt(c, end - c.cycles);
    }
    s_frameStart = end;
    g_frame++;
}

}  // namespace zx
