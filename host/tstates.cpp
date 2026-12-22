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

// Checks the interpreter's T-states against tests/tstates.txt, which was
// transcribed from the timing given for each instruction in Zilog's UM0080.
// Each opcode runs under every flag value and a few register values, and the set
// of totals seen has to be exactly the documented one.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <set>

#include "z80.hh"

static uint8_t s_mem[65536];

int main(int argc, char** argv) {
    FILE* f = fopen(argv[1], "r");
    if (!f) return 2;
    z80::initTables();
    char line[256], hex[16], name[64];
    int lo, hi, count = 0, bad = 0;
    while (fgets(line, sizeof(line), f)) {
        if (sscanf(line, "%15s %d %d %63[^\n]", hex, &lo, &hi, name) != 4) continue;
        uint8_t op[4];
        const int n = strlen(hex) / 2;
        for (int i = 0; i < n; i++) {
            unsigned b;
            sscanf(hex + i * 2, "%2x", &b);
            op[i] = b;
        }
        std::set<int> seen;
        for (int k = 0; k < 256 * 4; k++) {
            memset(s_mem, 0, sizeof(s_mem));
            z80::State st = {};
            st.mem = s_mem;
            st.pc = 0x100;
            st.sp = 0x4000;
            st.af = (k & 0xff) | 0x100;
            // BC = 0001, 0100, 0101, 0202: last and not last for every repeat.
            static const uint16_t bcs[] = {0x0001, 0x0100, 0x0101, 0x0202};
            st.bc = bcs[k >> 8];
            st.hl = 0x5000;
            st.de = 0x6000;
            st.ix = 0x7000;
            st.iy = 0x7100;
            uint8_t* p = &s_mem[0x100];
            if (n == 3 && op[1] == 0xcb) {
                p[0] = op[0], p[1] = op[1], p[2] = 5, p[3] = op[2];
            } else {
                memcpy(p, op, n);
                p[n] = 5;
            }
            z80::run<false, false, z80::FlatBus>(st, 1);
            seen.insert(st.cycles);
        }
        const std::set<int> want = {lo, hi};
        count++;
        if (seen != want) {
            bad++;
            printf("%s %s: documented %d/%d, got", hex, name, lo, hi);
            for (int s : seen) printf(" %d", s);
            printf("\n");
        }
    }
    printf("%d opcodes, %d mismatches\n", count, bad);
    return bad || !count;
}
