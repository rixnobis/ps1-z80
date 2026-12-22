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

// Runs the recompiler on the host against the interpreter: z80test, the game
// workload, and random programs. Built with -m32, see mips.hh.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../bench/testbus.hh"
#include "mips.hh"
#include "z80jit.hh"

static Mips s_mips;
extern "C" void flushCache() {}
static void checkExit(uint32_t start);
void hostEnter(uint32_t entry, uint32_t a0, uint32_t a1) {
    const uint32_t start = ((const z80::State*)a1)->pc;
    s_mips.calls = z80jit::g_busCall;
    s_mips.numCalls = 2;
    s_mips.run(entry, a0, a1);
    if (z80jit::g_noChain) checkExit(start);
}

static bool s_quiet;
void testLine(const char* line) {
    if (!s_quiet) puts(line);
}

// mem[0x10000] mirrors mem[0], for a pair read at 0xffff.
static uint8_t s_memI[65540] __attribute__((aligned(16)));
static uint8_t s_memJ[65540] __attribute__((aligned(16)));
static z80::State s_i, s_j;

static void initJit() {
    z80jit::init(s_j);
    z80jit::setSlowPage(s_j, 0, true);
}

static void printStats(uint32_t cycles) {
    const auto& t = z80jit::stats();
    printf("  %.2f MIPS instructions per T-state, %.3f loads, %.3f stores\n", (double)s_mips.count / cycles,
           (double)s_mips.loads / cycles, (double)s_mips.stores / cycles);
    printf("  compiled %u failed %u words %u flushes %u inval %u killed %u\n", t.compiled, t.compileFailed, t.codeWords,
           t.flushes, t.invalidations, t.blocksKilled);
    printf("  exits: chain %u budget %u slow %u repeat %u; interp blocks %u cycles %u steps %u\n", t.exitsChain,
           t.exitsBudget, t.exitsSlow, t.exitsRepeat, t.interpBlocks, t.interpCycles, t.singleSteps);
}

static bool compare(const char* what) {
    bool ok = true;
#define CMP(f)                                                            \
    if (s_i.f != s_j.f) {                                                 \
        printf("%s: " #f " is %x, should be %x\n", what, s_j.f, s_i.f);   \
        ok = false;                                                       \
    }
    CMP(cycles) CMP(pc) CMP(sp) CMP(bc) CMP(de) CMP(hl) CMP(ix) CMP(iy) CMP(af2) CMP(bc2) CMP(de2) CMP(hl2)
    CMP(iff1) CMP(iff2) CMP(im) CMP(i) CMP(halted) CMP(eiShadow)
    if (s_i.usesR) CMP(r)
    if (TestBus::s_log[0] != TestBus::s_log[1]) {
        printf("%s: the port accesses differ\n", what);
        ok = false;
    }
    if ((s_i.af ^ s_j.af) & (0xff00 | z80jit::liveFlags(s_i))) {
        printf("%s: af is %04x, should be %04x, live %02x\n", what, s_j.af, s_i.af, z80jit::liveFlags(s_i));
        ok = false;
    }
    for (int a = 0; a < 65536; a++) {
        if (s_memI[a] != s_memJ[a]) {
            printf("%s: mem[%04x] is %02x, should be %02x\n", what, a, s_memJ[a], s_memI[a]);
            ok = false;
            break;
        }
    }
    return ok;
}

// With g_noChain, brings the interpreter to where a block just stopped.
static uint32_t s_limit;
static void checkExit(uint32_t start) {
    const z80::State before = s_i;
    const uint32_t to = s_limit - s_j.budget;
    s_j.cycles = to;
    while ((int32_t)(to - s_i.cycles) > 0 && !s_i.halted) z80::run<false, false, TestBus>(s_i, 1);
    s_memI[0x10000] = s_memI[0];
    s_i.eiShadow = s_j.eiShadow;
    if (!compare("block")) {
        printf("block at %04x, af %04x bc %04x de %04x hl %04x ix %04x iy %04x sp %04x cycles %u:", start, before.af,
               before.bc, before.de, before.hl, before.ix, before.iy, before.sp, before.cycles);
        for (int k = 0; k < 40; k++) printf(" %02x", s_memJ[(start + k) & 0xffff]);
        printf("\nstopped at %04x, reason %u\n", s_j.pc, s_j.reason);
        exit(1);
    }
}

static uint32_t s_seed = 1;
static uint32_t rnd() {
    s_seed ^= s_seed << 13;
    s_seed ^= s_seed >> 17;
    s_seed ^= s_seed << 5;
    return s_seed;
}

// A random program: mostly valid runs of instructions with short jumps, calls
// and loops inside a small area, and data accesses that sometimes hit it.
static bool fuzz(uint32_t seed, bool verbose) {
    s_seed = seed * 2654435761u + 1;
    for (int k = 0; k < 8; k++) rnd();
    memset(s_memI, 0, sizeof(s_memI));
    const bool wild = rnd() % 4 == 0;
    uint32_t p = 0x8000;
    auto b = [&](uint32_t v) { s_memI[p++] = v; };
    const uint32_t end = 0x8000 + 40 + rnd() % 400;
    auto target = [&]() { return 0x8000 + rnd() % (end - 0x8000); };
    auto data = [&]() -> uint32_t {
        const uint32_t k = rnd() % 32;
        if (k == 0) return target();
        if (k == 1) return rnd() & 0xffff;
        return 0x9000 + rnd() % 0x200;
    };
    while (p < end) {
        const uint32_t k = rnd() % 100;
        if (wild && k < 10) {
            b(rnd());
        } else if (k < 40) {
            uint32_t op;
            do op = rnd() & 0xff; while (op == 0x76 || (op & 0xc7) == 0xc7 || op == 0xcb || op == 0xdd || op == 0xed || op == 0xfd || op == 0xf9 || op == 0x31 || op == 0xfb);
            b(op);
            if ((op & 0xc7) == 0x06 || (op & 0xc7) == 0xc6 || op == 0xd3 || op == 0xdb) b(rnd());
            else if ((op & 0xe7) == 0x20 || op == 0x10 || op == 0x18) b(rnd() % 40 - 24);
            else if ((op & 0xcf) == 0x01 || (op & 0xe7) == 0x22) { const uint32_t d = data(); b(d); b(d >> 8); }
            else if ((op & 0xc7) == 0xc2 || (op & 0xc7) == 0xc4 || op == 0xc3 || op == 0xcd) { const uint32_t d = target(); b(d); b(d >> 8); }
        } else if (k < 50) {
            b(0xcb);
            b(rnd());
        } else if (k < 65) {
            static const uint8_t ops[] = {0x42,0x52,0x62,0x72,0x4a,0x5a,0x6a,0x7a,0x43,0x53,0x63,0x4b,0x5b,0x6b,0x44,0x67,0x6f,0xa0,0xa8,0xa1,0xa9,0xb0,0xb8,0xb1,0xb9,0x57,0x47,0xa2,0xa3,0x4f,0x5f,0x40,0x41,0xb3,0xbb,0x48,0x50,0x58,0x60,0x68,0x70,0x78,0x49,0x51,0x59,0x61,0x69,0x71,0x79};
            uint32_t op = ops[rnd() % sizeof(ops)];
            if ((op == 0x4f || op == 0x5f) && (seed & 7)) op = 0x44;
            b(0xed);
            b(op);
            if ((op & 0xc7) == 0x43) { const uint32_t d = data(); b(d); b(d >> 8); }
        } else if (k < 85) {
            b(rnd() & 1 ? 0xdd : 0xfd);
            static const uint8_t ops[] = {0x21,0x22,0x2a,0x23,0x2b,0x24,0x25,0x26,0x2c,0x2d,0x2e,0x09,0x19,0x29,0x39,0x34,0x35,0x36,0x46,0x4e,0x56,0x5e,0x66,0x6e,0x7e,0x70,0x71,0x72,0x73,0x74,0x75,0x77,0x44,0x4d,0x60,0x63,0x64,0x65,0x67,0x68,0x6b,0x6c,0x6f,0x7c,0x84,0x8d,0x94,0x9d,0xa4,0xad,0xb4,0xbd,0x86,0x8e,0x96,0x9e,0xa6,0xae,0xb6,0xbe,0xe1,0xe5,0xe3,0xcb,0xcb,0xcb,0x00,0xdd,0x47};
            const uint32_t op = ops[rnd() % sizeof(ops)];
            b(op);
            if (op == 0x21 || op == 0x22 || op == 0x2a) { const uint32_t d = data(); b(d); b(d >> 8); }
            else if (op == 0x26 || op == 0x2e) b(rnd());
            else if (op == 0x36) { b(rnd()); b(rnd()); }
            else if (op == 0xcb) { b(rnd()); b(rnd() % 4 ? (rnd() & 0xff & ~1) | 6 : rnd()); }
            else if (op == 0x34 || op == 0x35 || ((op & 7) == 6 && op >= 0x46) || (op >= 0x70 && op < 0x78)) b(rnd());
        } else if (k < 92) {
            // Point a pair somewhere useful.
            static const uint8_t ops[] = {0x01, 0x11, 0x21, 0x21, 0x11};
            b(ops[rnd() % 5]);
            const uint32_t d = data();
            b(d);
            b(d >> 8);
        } else if (k < 94) {
            b(0x31);
            const uint32_t d = rnd() % 8 ? 0xa000 + (rnd() & 0xff) : data();
            b(d);
            b(d >> 8);
        } else if (k < 96) {
            b(0xc7 | (rnd() & 0x38));
        } else {
            b(0xc5 | (rnd() & 0x30));
        }
    }
    b(0xc3);
    b(0x00);
    b(0x80);
    for (int a = 0; a < 0x40; a++) s_memI[a] = 0x04 + a % 3;
    s_memI[0x3f] = 0xc9;
    for (int a = 0x9000; a < 0x9300; a++) s_memI[a] = rnd();
    s_memI[0x10000] = s_memI[0];
    memcpy(s_memJ, s_memI, sizeof(s_memI));
    memset(&s_i, 0, sizeof(s_i));
    s_i.pc = 0x8000;
    s_i.sp = 0xa000;
    s_i.af = rnd(), s_i.bc = rnd(), s_i.de = 0x9000 + (rnd() & 0xff), s_i.hl = 0x9100 + (rnd() & 0xff);
    s_i.ix = 0x9100 + (rnd() & 0xff), s_i.iy = 0x9100 + (rnd() & 0xff);
    s_i.r = rnd() & 0xff;
    s_i.usesR = 1;
    s_j = s_i;
    s_i.mem = s_memI;
    s_j.mem = s_memJ;
    TestBus::s_fuzz = true;
    TestBus::s_first = &s_i;
    TestBus::s_log[0] = TestBus::s_log[1] = seed;
    initJit();
    const uint32_t steps = 60;
    for (uint32_t s = 0; s < steps; s++) {
        const uint32_t budget = 1 + rnd() % (rnd() % 4 ? 3000 : 60);
        const uint32_t to = s_i.cycles + budget;
        s_limit = to;
        if (!z80jit::g_noChain) {
            while ((int32_t)(to - s_i.cycles) > 0 && !s_i.halted) {
                z80::run<false, false, TestBus>(s_i, to - s_i.cycles);
            }
        }
        while ((int32_t)(to - s_j.cycles) > 0 && !s_j.halted) z80jit::run(s_j, to - s_j.cycles);
        while ((int32_t)(to - s_i.cycles) > 0 && !s_i.halted) z80::run<false, false, TestBus>(s_i, to - s_i.cycles);
        s_memI[0x10000] = s_memI[0];
        char what[40];
        sprintf(what, "seed %u step %u", seed, s);
        if (!compare(what)) {
            printf("seed %u: %u translated bytes were overwritten\n", seed, z80jit::stats().invalidations);
            if (verbose) {
                printf("budget %u\n", budget);
                FILE* f = fopen("host/out/fail.bin", "wb");
                fwrite(s_memI + 0x8000, 1, end + 3 - 0x8000, f);
                fclose(f);
            }
            return false;
        }
        if (s_i.halted) break;
    }
    return true;
}

static size_t load(const char* name, uint8_t* to) {
    FILE* f = fopen(name, "rb");
    if (!f) exit(2);
    const size_t n = fread(to, 1, 65536, f);
    fclose(f);
    return n;
}

int main(int argc, char** argv) {
    static uint8_t image[65536];
    z80::initTables();
    if (argc < 2) return 2;
    z80jit::g_noChain = !strcmp(argv[1], "trace");
    if (!strcmp(argv[1], "fuzz") || z80jit::g_noChain) {
        const uint32_t from = atoi(argv[2]), count = atoi(argv[3]);
        s_quiet = true;
        uint32_t bad = 0;
        uint32_t badSmc = 0, smc = 0;
        for (uint32_t s = from; s < from + count && bad < 5; s++) {
            const bool ok = fuzz(s, count == 1);
            const bool selfModifying = z80jit::stats().invalidations;
            smc += selfModifying;
            if (!ok) (selfModifying ? badSmc : bad)++;
        }
        printf("fuzz: %u programs from %u, %u of them self-modifying\n", count, from, smc);
        printf("fuzz: %u failures, and %u in self-modifying programs\n", bad, badSmc);
        return bad != 0;
    }
    if (!strcmp(argv[1], "game")) {
        const size_t n = load(argv[2], image);
        bool ok = true;
        for (int k = 0; k < 9; k++) {
            auto start = [&](z80::State& st, uint8_t* mem) {
                memset(mem, 0, 65540);
                memcpy(mem + 0x8000, image, n);
                memset(&st, 0, sizeof(st));
                st.mem = mem;
                st.pc = 0x8000;
                st.af = k << 8;
                st.de = 100;
            };
            start(s_i, s_memI);
            start(s_j, s_memJ);
            initJit();
            s_mips = {};
            while (!s_i.halted) z80::run<false, false, TestBus>(s_i, 20000);
            while (!s_j.halted) z80jit::run(s_j, 20000);
            const bool same = compare("game");
            ok = ok && same;
            printf("kernel %d: %u T-states, %s\n", k, s_j.cycles, same ? "same" : "DIFFERENT");
            printStats(s_j.cycles);
        }
        return !ok;
    }
    const size_t n = load(argv[1], image);
    loadTest(s_j, s_memJ, image, n);
    initJit();
    while (!s_j.halted) z80jit::run(s_j, 20000);
    printf("T-states: %u\n", s_j.cycles);
    printStats(s_j.cycles);
    return g_testPassed && !g_testFailures ? 0 : 1;
}
