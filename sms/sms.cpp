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

#include "sms.hh"

#include "psg.hh"

namespace sms {

uint8_t g_mem[65540] __attribute__((aligned(16)));
z80::State* g_cpu;
VDP g_vdp;
Span g_spans[c_maxSpans];
uint32_t g_spanCount;
uint8_t g_port1 = 0xff, g_port2 = 0xff;
uint32_t g_frame;

static Core s_core;
static uint32_t s_frameStart;
static bool s_pause;

z80::Stop interpCore(z80::State& st, uint32_t budget) { return z80::run<false, false, Bus>(st, budget); }

static inline uint32_t lineAt(uint32_t cyc) { return (cyc - s_frameStart) / c_lineCycles; }

static void openSpan(uint32_t line) {
    const VDP& v = g_vdp;
    if (g_spanCount && g_spans[g_spanCount - 1].line == line) g_spanCount--;
    g_spans[g_spanCount++] = {(uint16_t)line, v.reg[0], v.reg[1], v.reg[2], v.reg[7], v.reg[8]};
}

// Returns true if the interrupts have to be looked at again.
static bool writeRegister(uint32_t r, uint8_t value, uint32_t line) {
    VDP& v = g_vdp;
    const uint8_t old = v.reg[r];
    if (old == value) return false;
    v.reg[r] = value;
    // What is written during a line shows from the next one.
    if ((r <= 2 || r == 7 || r == 8) && line + 1 < c_activeLines) openSpan(line + 1);
    return (r == 0 && (value & ~old & 0x10)) || (r == 1 && (value & ~old & 0x20)) || r == 10;
}

uint32_t Bus::in(z80::State&, uint32_t port, uint32_t cyc) {
    VDP& v = g_vdp;
    switch (port & 0xc1) {
        case 0x40: {
            const uint32_t line = lineAt(cyc);
            return (line <= 0xda ? line : line - 6) & 0xff;
        }
        case 0x80: {
            const uint8_t r = v.readBuffer;
            v.readBuffer = v.vram[v.addr];
            v.addr = (v.addr + 1) & 0x3fff;
            v.latched = false;
            return r;
        }
        case 0x81: {
            const uint8_t r = v.frameIrq ? 0x9f : 0x1f;
            v.latched = v.frameIrq = v.lineIrq = false;
            return r;
        }
        case 0xc0:
            return g_port1;
        case 0xc1:
            return g_port2;
        default:
            return 0xff;
    }
}

bool Bus::out(z80::State&, uint32_t port, uint32_t value, uint32_t cyc) {
    VDP& v = g_vdp;
    switch (port & 0xc1) {
        case 0x40:
        case 0x41:
            psg::write(value);
            return false;
        case 0x80: {
            v.latched = false;
            v.readBuffer = value;
            const uint32_t a = v.addr;
            v.addr = (a + 1) & 0x3fff;
            if (v.code == 3) {
                v.cram[a & 0x1f] = value & 0x3f;
                v.cramChanged = true;
            } else if (v.vram[a] != value) {
                v.vram[a] = value;
                v.patternChanged[a >> 5] = 1;
            }
            return false;
        }
        case 0x81:
            if (!v.latched) {
                v.addr = (v.addr & 0x3f00) | value;
                v.latched = true;
                return false;
            }
            v.latched = false;
            v.addr = (v.addr & 0xff) | ((value & 0x3f) << 8);
            v.code = value >> 6;
            if (v.code == 0) {
                v.readBuffer = v.vram[v.addr];
                v.addr = (v.addr + 1) & 0x3fff;
            } else if (v.code == 2) {
                return writeRegister(value & 0x0f, v.addr & 0xff, lineAt(cyc));
            }
            return false;
        default:
            return false;
    }
}

bool Bus::write(uint8_t* mem, uint32_t a, uint32_t v) {
    if (a < 0xc000) return false;
    mem[a] = v;
    if (a >= 0xe000) mem[a - 0x2000] = v;
    return false;
}

void init(z80::State* cpu, Core core, const uint8_t* rom, uint32_t romSize) {
    g_cpu = cpu;
    s_core = core;
    uint8_t* p = (uint8_t*)cpu;
    for (uint32_t i = 0; i < sizeof(*cpu); i++) p[i] = 0;
    for (uint32_t i = 0; i < 65540; i++) g_mem[i] = 0;
    if (romSize > 0xc000) romSize = 0xc000;
    for (uint32_t i = 0; i < romSize; i++) g_mem[i] = rom[i];
    g_mem[0x10000] = g_mem[0];
    p = (uint8_t*)&g_vdp;
    for (uint32_t i = 0; i < sizeof(g_vdp); i++) p[i] = 0;
    for (uint32_t i = 0; i < 512; i++) g_vdp.patternChanged[i] = 1;
    g_vdp.cramChanged = true;
    cpu->mem = g_mem;
    cpu->af = 0xffff;
    cpu->sp = 0xdff0;
    g_frame = g_spanCount = 0;
    s_frameStart = 0;
    s_pause = false;
}

void pause() { s_pause = true; }

void runFrame() {
    z80::State& c = *g_cpu;
    VDP& v = g_vdp;
    g_spanCount = 0;
    openSpan(0);
    v.scrollY = v.reg[9];
    if (s_pause) {
        s_pause = false;
        z80::nmi(c);
    }
    uint32_t started = 0;  // lines
    for (;;) {
        const uint32_t now = lineAt(c.cycles);
        for (; started <= now && started < c_lines; started++) {
            // The line counter goes down on the active lines and the one after,
            // and is held at its reload value on the others.
            if (started > c_activeLines) {
                v.lineLeft = v.reg[10];
            } else if (v.lineLeft == 0) {
                v.lineLeft = v.reg[10];
                v.lineIrq = true;
            } else {
                v.lineLeft--;
            }
            if (started == c_activeLines + 1) v.frameIrq = true;
        }
        if (now >= c_lines) break;

        uint32_t until = now <= c_activeLines ? c_activeLines + 1 : c_lines;
        if ((v.frameIrq && (v.reg[1] & 0x20)) || (v.lineIrq && (v.reg[0] & 0x10))) {
            if (!z80::interrupt(c) && c.iff1) {
                // Right after an EI.
                if (s_core(c, 1) == z80::Stop::Halt) z80::skipHalt(c, 4);
                continue;
            }
            // Until the program has dealt with it.
            until = now + 1;
        } else if (v.reg[0] & 0x10) {
            const uint32_t next = now + 1 + v.lineLeft;
            if (next < until) until = next;
        }
        const uint32_t end = s_frameStart + until * c_lineCycles;
        if (s_core(c, end - c.cycles) == z80::Stop::Halt && (int32_t)(end - c.cycles) > 0) {
            z80::skipHalt(c, end - c.cycles);
        }
    }
    s_frameStart += c_frameCycles;
    g_frame++;
}

}  // namespace sms
