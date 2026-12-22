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
RegWrite g_regWrites[c_maxRegWrites];
uint32_t g_regWriteCount;
uint8_t g_port1 = 0xff, g_port2 = 0xff;
uint32_t g_frame;

static Core s_core;
static uint32_t s_frameStart;
static uint32_t s_curLine;

z80::Stop interpCore(z80::State& st, uint32_t budget) { return z80::run<false, false, Bus>(st, budget); }

static void writeReg(uint8_t r, uint8_t value, uint32_t line) {
    g_vdp.reg[r] = value;
    if (g_regWriteCount < c_maxRegWrites) {
        g_regWrites[g_regWriteCount++] = {(uint16_t)line, r, value};
    }
}

uint32_t Bus::in(z80::State& st, uint32_t port, uint32_t cyc) {
    VDP& v = g_vdp;
    if ((port & 0xc0) == 0x80) {
        if (port & 1) {
            // Status: the three flags, then everything clears.
            const uint8_t s = v.status | 0x1f;
            v.status = 0;
            v.latched = false;
            v.frameIrq = v.lineIrq = false;
            return s;
        }
        const uint8_t r = v.readBuffer;
        v.readBuffer = v.vram[v.addr & 0x3fff];
        v.addr = (v.addr + 1) & 0x3fff;
        return r;
    }
    if ((port & 0xc0) == 0x40) {
        // 0x7e: V counter (the line). 0x7f: H counter, unimplemented.
        if (port & 1) return 0;
        const uint32_t line = (cyc - s_frameStart) / c_lineCycles;
        return line < 0xdb ? line : line - 6;  // NTSC foldback above 0xda
    }
    if ((port & 0xc0) == 0xc0) return (port & 1) ? g_port2 : g_port1;
    return 0xff;
}

bool Bus::out(z80::State& st, uint32_t port, uint32_t v, uint32_t cyc) {
    VDP& vdp = g_vdp;
    if ((port & 0xc0) == 0x40) {
        psg::write(v, cyc - s_frameStart);
        return false;
    }
    if ((port & 0xc0) == 0x80) {
        if (port & 1) {
            // Control port: a latched pair.
            if (!vdp.latched) {
                vdp.addr = (vdp.addr & 0x3f00) | v;
                vdp.latched = true;
            } else {
                vdp.latched = false;
                vdp.addr = (vdp.addr & 0xff) | ((v & 0x3f) << 8);
                vdp.code = v >> 6;
                if (vdp.code == 0) {
                    vdp.readBuffer = vdp.vram[vdp.addr & 0x3fff];
                    vdp.addr = (vdp.addr + 1) & 0x3fff;
                } else if (vdp.code == 2) {
                    writeReg((vdp.addr >> 8) & 0x0f, vdp.addr & 0xff, (cyc - s_frameStart) / c_lineCycles);
                }
            }
        } else {
            vdp.latched = false;
            if (vdp.code == 3) {
                vdp.cram[vdp.addr & 0x1f] = v;
            } else {
                vdp.vram[vdp.addr & 0x3fff] = v;
            }
            vdp.readBuffer = v;
            vdp.addr = (vdp.addr + 1) & 0x3fff;
        }
        return false;
    }
    // 0x3e/0x3f memory and I/O control, and anything else: ignored.
    return false;
}

bool Bus::write(uint8_t* mem, uint32_t a, uint32_t v) {
    if (a >= 0xc000) mem[a] = v;  // 8K RAM and the mapper image; ROM is read-only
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
    VDP& v = g_vdp;
    for (uint32_t i = 0; i < sizeof(v); i++) ((uint8_t*)&v)[i] = 0;
    cpu->mem = g_mem;
    cpu->af = cpu->bc = cpu->de = cpu->hl = cpu->ix = cpu->iy = 0xffff;
    cpu->sp = 0xdff0;
    cpu->pc = 0;
    g_frame = g_regWriteCount = 0;
    s_frameStart = 0;
    psg::start();
}

void runFrame() {
    z80::State& c = *g_cpu;
    VDP& v = g_vdp;
    g_regWriteCount = 0;
    for (uint32_t line = 0; line < c_lines; line++) {
        s_curLine = line;
        const uint32_t lineEnd = s_frameStart + (line + 1) * c_lineCycles;
        // The line-interrupt counter runs over the active lines and the first
        // blanking one, then reloads through the rest of the frame.
        if (line <= c_activeLines) {
            if (v.lineLeft == 0) {
                v.lineLeft = v.reg[10];
                v.lineIrq = true;
            } else {
                v.lineLeft--;
            }
        } else {
            v.lineLeft = v.reg[10];
        }
        if (line == c_activeLines) {
            v.status |= 0x80;
            v.frameIrq = true;
        }
        const bool want = (v.frameIrq && (v.reg[1] & 0x20)) || (v.lineIrq && (v.reg[0] & 0x10));
        if (want) z80::interrupt(c);
        while ((int32_t)(lineEnd - c.cycles) > 0) {
            if (s_core(c, lineEnd - c.cycles) == z80::Stop::Halt) {
                z80::skipHalt(c, lineEnd - c.cycles);
            }
        }
    }
    psg::frame();
    s_frameStart += c_frameCycles;
    g_frame++;
}

}  // namespace sms
