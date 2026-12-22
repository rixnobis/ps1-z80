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

#include "z80.hh"

// The little of a ZX Spectrum that z80test needs: RST 10h prints A, 1601h is a
// no-op, and port FEh reads as BFh (no key, MIC low). RST 10h is an OUT to port 1.
struct TestBus {
    static inline uint32_t read(const uint8_t* mem, uint32_t a) { return mem[a]; }
    static inline bool write(uint8_t* mem, uint32_t a, uint32_t v) {
        mem[a] = v;
        // The recompiler reads a pair at ffff as two adjacent bytes.
        if (a == 0) mem[0x10000] = v;
        return false;
    }
#ifdef Z80JIT_HOST
    // Results that depend on everything, and requests to stop now and then.
    static inline uint32_t s_log[2];
    static inline const z80::State* s_first;
    static inline bool s_fuzz;
    static uint32_t in(z80::State& st, uint32_t port, uint32_t cyc) {
        if (!s_fuzz) return (port & 1) ? 0xff : 0xbf;
        uint32_t& h = s_log[&st == s_first];
        h = (h ^ port ^ (cyc << 8)) * 16777619u;
        return (h >> 13) & 0xff;
    }
    static bool out(z80::State& st, uint32_t port, uint32_t v, uint32_t cyc) {
        if (s_fuzz) {
            uint32_t& h = s_log[&st == s_first];
            h = (h ^ port ^ (v << 16) ^ (cyc << 8)) * 16777619u;
            return (h >> 13 & 7) == 0;
        }
#else
    static inline uint32_t in(z80::State&, uint32_t port, uint32_t) { return (port & 1) ? 0xff : 0xbf; }
    static bool out(z80::State&, uint32_t port, uint32_t v, uint32_t) {
#endif
        if ((port & 0xff) == 1) print(v);
        return false;
    }
    static void print(uint32_t v);
};

inline uint32_t g_testFailures;
inline bool g_testPassed;
void testLine(const char* line);

// Collects a line at a time. 23 is TAB, followed by two bytes. The test ends
// with "Result: all tests passed." or a count.
inline void TestBus::print(uint32_t v) {
    static char line[80];
    static unsigned n = 0, skip = 0;
    if (skip) {
        skip--;
        return;
    }
    if (v == 23) {
        skip = 2;
        v = ' ';
    }
    if (v != 13) {
        if (n < sizeof(line) - 1 && v >= 32 && v < 127) line[n++] = v;
        return;
    }
    line[n] = 0;
    auto endsWith = [&](const char* s, unsigned len) {
        if (n < len) return false;
        for (unsigned i = 0; i < len; i++) {
            if (line[n - len + i] != s[i]) return false;
        }
        return true;
    };
    const bool ok = endsWith(" OK", 3);
    if (endsWith("FAILED", 6)) g_testFailures++;
    if (endsWith("all tests passed.", 17)) g_testPassed = true;
    if (n && !ok) testLine(line);
    n = 0;
}

// Resets st and installs the stubs and the test image. The test returns to 0,
// which holds a HALT.
inline void loadTest(z80::State& st, uint8_t* mem, const uint8_t* image, uint32_t size) {
    for (uint32_t i = 0; i < 65536; i++) mem[i] = 0;
    for (uint32_t i = 0; i < size; i++) mem[0x8000 + i] = image[i];
    mem[0x0000] = 0x76;
    mem[0x0010] = 0xd3;
    mem[0x0011] = 0x01;
    mem[0x0012] = 0xc9;
    mem[0x1601] = 0xc9;
    st.mem = mem;
    st.pc = 0x8000;
    st.sp = 0x7ff0;
    mem[0x7ff0] = mem[0x7ff1] = 0;
}
