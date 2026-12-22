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

// Runs z80test on the interpreter, on the host.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../bench/testbus.hh"

static uint8_t s_mem[65536];
static z80::State s_st;

bool TestBus::out(z80::State&, uint32_t port, uint32_t v, uint32_t) {
    if ((port & 0xff) != 1) return false;
    static int skip = 0;
    if (skip) {
        skip--;
        return false;
    }
    if (v == 23) {
        skip = 2;
        putchar(' ');
    } else if (v == 13) {
        putchar('\n');
    } else if (v >= 32 && v < 127) {
        putchar(v);
    }
    return false;
}

int main(int argc, char** argv) {
    static uint8_t image[65536];
    FILE* f = fopen(argv[1], "rb");
    if (!f) return 2;
    const size_t n = fread(image, 1, sizeof(image), f);
    fclose(f);
    z80::initTables();
    loadTest(s_st, s_mem, image, n);
    unsigned long long total = 0;
    while (!s_st.halted) {
        const uint32_t c0 = s_st.cycles;
        z80::run<false, false, TestBus>(s_st, 100000);
        total += s_st.cycles - c0;
    }
    printf("T-states: %llu\n", total);
    return 0;
}
