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

// Runs a Spectrum program on the interpreter, on the host: which addresses of the
// ROM it uses, and what the screen looks like.
//
//     zx game.tap frames [-k frame:key[:frames]]... [-j frame:bits[:frames]]... [-p frame:out.ppm]...
//
// A key is its row times 5 plus its bit (0 is CAPS SHIFT, 35 is SPACE).

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <map>
#include <vector>

#include "../spectrum/spectrum.hh"

static std::map<uint32_t, uint32_t> s_romReads, s_romFetches;
static uint32_t s_pc;

struct WatchBus : zx::Bus {
    static inline uint32_t read(const uint8_t* mem, uint32_t a) {
        if (a < 0x4000 && s_pc >= 0x4000) s_romReads[a]++;
        return mem[a];
    }
};

static z80::Stop watch(z80::State& st, uint32_t budget) {
    const uint32_t end = st.cycles + budget;
    while ((int32_t)(end - st.cycles) > 0) {
        s_pc = st.pc;
        if (st.pc < 0x4000) s_romFetches[st.pc]++;
        const z80::Stop r = z80::run<false, false, WatchBus>(st, 1);
        if (r == z80::Stop::Halt) return r;
    }
    return z80::Stop::Budget;
}

struct Input {
    uint32_t from, to, what;
    bool key;
};

static void screenshot(const char* name) {
    FILE* f = fopen(name, "wb");
    if (!f) return;
    fprintf(f, "P6\n256 192\n255\n");
    for (uint32_t y = 0; y < 192; y++) {
        for (uint32_t x = 0; x < 256; x++) {
            const uint8_t at = zx::g_mem[0x5800 + (y >> 3) * 32 + (x >> 3)];
            const bool on = (zx::g_mem[zx::pixelAddress(y) + (x >> 3)] >> (7 - (x & 7))) & 1;
            const uint8_t c = on != ((at & 0x80) && (zx::g_frame & 16)) ? at & 7 : (at >> 3) & 7;
            const uint8_t v = at & 0x40 ? 0xff : 0xd7;
            const uint8_t rgb[3] = {uint8_t(c & 2 ? v : 0), uint8_t(c & 4 ? v : 0), uint8_t(c & 1 ? v : 0)};
            fwrite(rgb, 1, 3, f);
        }
    }
    fclose(f);
}

int main(int argc, char** argv) {
    static uint8_t image[1 << 20];
    static z80::State cpu;
    if (argc < 3) return 2;
    FILE* f = fopen(argv[1], "rb");
    if (!f) return 2;
    const size_t n = fread(image, 1, sizeof(image), f);
    fclose(f);
    z80::initTables();
    zx::init(&cpu, watch);
    if (!zx::loadTap(image, n) && !zx::loadSna(image, n)) {
        puts("cannot load this file");
        return 1;
    }
    const uint32_t frames = atoi(argv[2]);
    std::vector<Input> inputs;
    std::map<uint32_t, const char*> shots;
    for (int i = 3; i + 1 < argc; i += 2) {
        char* p = argv[i + 1];
        const uint32_t at = strtoul(p, &p, 0);
        if (argv[i][1] == 'p') {
            shots[at] = p + 1;
            continue;
        }
        const uint32_t what = strtoul(p + 1, &p, 0);
        const uint32_t len = *p == ':' ? strtoul(p + 1, &p, 0) : 5;
        inputs.push_back({at, at + len, what, argv[i][1] == 'k'});
    }
    uint32_t events = 0, busiest = 0;
    for (uint32_t i = 0; i < frames; i++) {
        memset(zx::g_keys, 0x1f, 8);
        zx::g_joystick = 0;
        for (const Input& in : inputs) {
            if (i < in.from || i >= in.to) continue;
            if (in.key) {
                zx::g_keys[in.what / 5] &= ~(1 << (in.what % 5));
            } else {
                zx::g_joystick |= in.what;
            }
        }
        zx::runFrame();
        events += zx::g_eventCount;
        if (zx::g_eventCount > busiest) busiest = zx::g_eventCount;
        if (shots.count(i)) screenshot(shots[i]);
    }
    printf("%u frames, pc %04x, im %u, %u port writes, %u in the busiest frame\n", frames, cpu.pc, cpu.im, events, busiest);
    uint32_t n0 = 0;
    for (auto& [a, k] : s_romFetches) {
        if (n0++ < 20) printf("ROM fetch %04x x%u\n", a, k);
    }
    uint32_t n1 = 0;
    for (auto& [a, k] : s_romReads) {
        if (n1++ < 20) printf("ROM read %04x x%u\n", a, k);
    }
    printf("%u ROM addresses run, %u read\n", n0, n1);
    return 0;
}
