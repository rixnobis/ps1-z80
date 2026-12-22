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

z80::Stop interpCore(z80::State& st, uint32_t budget) {
    return z80::run<false, false, Bus>(st, budget);
}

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
    if (rom) {
        for (uint32_t i = 0; i < 16384; i++) g_mem[i] = rom[i];
    } else {
        // Any call returns. 0000: DI; HALT, for a program that ends or resets.
        // 0038: EI; RET.
        for (uint32_t i = 0; i < 16384; i++) g_mem[i] = 0xc9;
        g_mem[0] = 0xf3, g_mem[1] = 0x76;
        g_mem[0x38] = 0xfb, g_mem[0x39] = 0xc9;
    }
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

namespace {

// The blocks of a tape image, one after the other.
struct Tape {
    const uint8_t* p;
    const uint8_t* end;
    const uint8_t* data = nullptr;  // past the flag byte
    uint32_t size = 0;              // without flag and checksum
    bool next(uint8_t flag) {
        if (end - p < 2) return false;
        const uint32_t n = p[0] | (p[1] << 8);
        p += 2;
        if (n < 2 || n > (uint32_t)(end - p) || p[0] != flag) return false;
        uint8_t sum = 0;
        for (uint32_t i = 0; i < n; i++) sum ^= p[i];
        if (sum) return false;
        data = p + 1;
        size = n - 2;
        p += n;
        return true;
    }
    // A header of the given type and its data. Returns the header.
    const uint8_t* file(uint8_t type) {
        if (!next(0) || size != 17 || data[0] != type) return nullptr;
        const uint8_t* const h = data;
        const uint32_t len = h[11] | (h[12] << 8);
        return next(0xff) && size == len ? h : nullptr;
    }
};

enum Token : uint8_t {
    T_SCREEN = 0xaa,
    T_CODE = 0xaf,
    T_USR = 0xc0,
    T_LOAD = 0xef,
    T_POKE = 0xf4,
    T_RANDOMIZE = 0xf9,
    T_CLEAR = 0xfd,
    T_NUMBER = 0x0e,
};

}  // namespace

bool loadTap(const uint8_t* tap, uint32_t size) {
    Tape tape{tap, tap + size};
    if (!tape.file(0)) return false;
    const uint8_t* const basic = tape.data;
    const uint32_t basicSize = tape.size;
    z80::State& c = *g_cpu;
    uint32_t clear = 0xff57;  // where a 48K machine starts out
    uint32_t line = 0;
    while (line + 4 <= basicSize) {
        const uint8_t* s = basic + line + 4;
        line += 4 + (basic[line + 2] | (basic[line + 3] << 8));
        const uint8_t* const e = basic + (line < basicSize ? line : basicSize);
        while (s < e) {
            // One statement: the keyword, what it applies to, and its numbers.
            uint8_t word = 0, kind = 0;
            uint32_t num[2] = {0, 0}, nums = 0;
            bool quoted = false;
            for (; s < e && *s != 0x0d && (quoted || *s != ':'); s++) {
                if (*s == '"') quoted = !quoted;
                if (quoted) continue;
                if (*s == T_NUMBER) {
                    // Only the integer form: 0, sign, low, high, 0.
                    if (e - s < 6 || s[1] || s[2]) return false;
                    if (nums < 2) num[nums++] = s[3] | (s[4] << 8);
                    s += 5;
                } else if (*s >= 0xa5) {
                    if (!word) {
                        word = *s;
                    } else {
                        kind = *s;
                    }
                }
            }
            s++;
            if (word == T_CLEAR && nums) {
                clear = num[0];
            } else if (word == T_POKE && nums == 2) {
                if (num[0] >= 0x4000) g_mem[num[0]] = num[1];
            } else if (word == T_LOAD) {
                const uint8_t* const h = tape.file(3);
                if (!h || (kind != T_CODE && kind != T_SCREEN)) return false;
                const uint32_t to = kind == T_SCREEN ? 0x4000 : nums ? num[0] : (h[13] | (h[14] << 8));
                for (uint32_t i = 0; i < tape.size; i++) {
                    const uint32_t a = to + i;
                    if (a >= 0x4000 && a < 0x10000) g_mem[a] = tape.data[i];
                }
            } else if (word == T_RANDOMIZE && kind == T_USR && nums) {
                c.pc = c.bc = num[0];
                c.sp = clear - 5;  // and a return address of 0
                c.iy = 0x5c3a;     // the system variables
                c.hl2 = 0x2758;
                c.i = 0x3f;
                c.im = 1;
                c.iff1 = c.iff2 = 1;
                c.halted = 0;
                g_ula = g_ulaStart = 0;
                return true;
            }
        }
    }
    return false;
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
