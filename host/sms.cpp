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

// Runs a Master System program on the interpreter, on the host, and draws its
// screen a pixel at a time. The PlayStation draws the same with rectangles.
//
//     sms game.sms frames [-j frame:bits[:frames]]... [-p frame:out.ppm]...
//
// The bits are up, down, left, right, button 1 and button 2, and 64 for pause.

#include <stdio.h>
#include <stdlib.h>

#include <map>
#include <vector>

#include "../sms/psg.hh"
#include "../sms/sms.hh"

static unsigned s_psgWrites;
void psg::write(uint8_t) { s_psgWrites++; }

static uint8_t pixel(const uint8_t* vram, uint32_t pattern, uint32_t x, uint32_t y) {
    const uint8_t* p = vram + pattern * 32 + y * 4;
    uint8_t c = 0;
    for (int b = 0; b < 4; b++) c |= ((p[b] >> (7 - x)) & 1) << b;
    return c;
}

static void screenshot(const char* name) {
    FILE* f = fopen(name, "wb");
    if (!f) return;
    fprintf(f, "P6\n256 192\n255\n");
    const sms::VDP& v = sms::g_vdp;
    unsigned span = 0;
    for (uint32_t y = 0; y < 192; y++) {
        while (span + 1 < sms::g_spanCount && sms::g_spans[span + 1].line <= y) span++;
        const sms::Span& s = sms::g_spans[span];
        uint8_t sprite[256] = {};
        const uint8_t* sat = v.vram + ((v.reg[5] & 0x7e) << 7);
        const int h = (v.reg[1] & 2) ? 16 : 8;
        for (int i = 0, n = 0; i < 64 && n < 8 && sat[i] != 0xd0; i++) {
            const int top = sat[i] + 1 > 0xf0 ? sat[i] + 1 - 256 : sat[i] + 1;
            const int r = (int)y - top;
            if (r < 0 || r >= h) continue;
            n++;
            uint32_t pattern = sat[129 + i * 2] | ((v.reg[6] & 4) << 6);
            if (h == 16) pattern = (pattern & ~1) + (r >> 3);
            for (int k = 0; k < 8; k++) {
                const int x = sat[128 + i * 2] + k - ((v.reg[0] & 8) ? 8 : 0);
                const uint8_t c = pixel(v.vram, pattern, k, r & 7);
                if (x >= 0 && x < 256 && c && !sprite[x]) sprite[x] = 16 + c;
            }
        }
        for (uint32_t x = 0; x < 256; x++) {
            uint32_t c = 16 + (s.backdrop & 15);
            if ((s.control & 0x40) && !((s.mode & 0x20) && x < 8)) {
                const uint32_t scroll = (s.mode & 0x40) && y < 16 ? 0 : s.scrollX;
                const uint32_t sx = (x - scroll) & 255;
                // Whole columns are locked, wherever the scrolling puts them.
                const bool locked = (s.mode & 0x80) && x >= 192 + (scroll & 7);
                const uint32_t sy = locked ? y : (y + v.scrollY) % 224;
                const uint8_t* e = v.vram + ((s.names & 0x0e) << 10) + (sy >> 3) * 64 + (sx >> 3) * 2;
                const uint32_t w = e[0] | (e[1] << 8);
                const uint8_t b = pixel(v.vram, w & 0x1ff, (w & 0x200) ? 7 - (sx & 7) : sx & 7,
                                        (w & 0x400) ? 7 - (sy & 7) : sy & 7);
                c = sprite[x] && !((w & 0x1000) && b) ? sprite[x] : b + ((w & 0x800) ? 16 : 0);
            }
            const uint8_t m = v.cram[c];
            const uint8_t rgb[3] = {uint8_t((m & 3) * 0x55), uint8_t(((m >> 2) & 3) * 0x55), uint8_t(((m >> 4) & 3) * 0x55)};
            fwrite(rgb, 1, 3, f);
        }
    }
    fclose(f);
}

int main(int argc, char** argv) {
    static uint8_t image[0xc000];
    static z80::State cpu;
    if (argc < 3) return 2;
    FILE* f = fopen(argv[1], "rb");
    if (!f) return 2;
    const size_t n = fread(image, 1, sizeof(image), f);
    fclose(f);
    z80::initTables();
    sms::init(&cpu, sms::interpCore, image, n);
    struct Input {
        uint32_t from, to, bits;
    };
    std::vector<Input> inputs;
    std::map<uint32_t, const char*> shots;
    for (int i = 3; i + 1 < argc; i += 2) {
        char* p = argv[i + 1];
        const uint32_t at = strtoul(p, &p, 0);
        if (argv[i][1] == 'p') {
            shots[at] = p + 1;
            continue;
        }
        const uint32_t bits = strtoul(p + 1, &p, 0);
        inputs.push_back({at, at + (*p == ':' ? (uint32_t)strtoul(p + 1, &p, 0) : 5), bits});
    }
    const uint32_t frames = atoi(argv[2]);
    for (uint32_t i = 0; i < frames; i++) {
        uint32_t bits = 0;
        for (const Input& in : inputs) {
            if (i >= in.from && i < in.to) bits |= in.bits;
            if (i == in.from && (in.bits & 64)) sms::pause();
        }
        sms::g_port1 = ~(bits & 63);
        sms::runFrame();
        if (shots.count(i)) screenshot(shots[i]);
    }
    printf("%u frames, pc %04x, %u PSG writes, registers", frames, cpu.pc, s_psgWrites);
    for (int i = 0; i < 11; i++) printf(" %02x", sms::g_vdp.reg[i]);
    printf(", %u spans\n", sms::g_spanCount);
    return 0;
}
