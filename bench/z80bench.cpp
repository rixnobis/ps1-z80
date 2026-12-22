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

// Measures the Z80 cores on real hardware: z80test for correctness and as one
// workload, and game/game.bin as a second one that looks like a game's code.

#include <stdint.h>

#include "common/hardware/counters.h"
#include "common/hardware/pcsxhw.h"
#include "common/syscalls/syscalls.h"
#include "gen/images.h"
#include "psyqo/application.hh"
#include "psyqo/gpu.hh"
#include "psyqo/scene.hh"
#include "testbus.hh"
#ifndef NOJIT
#include "z80jit.hh"
#endif

namespace {

uint8_t s_ram[65540] __attribute__((aligned(16)));
#define s_cpu (*(z80::State*)0x1f800000)

class Bench final : public psyqo::Application {
    void prepare() override;
    void createScene() override;
};

class BenchScene final : public psyqo::Scene {
    void frame() override;
    bool m_done = false;
};

Bench g_app;
BenchScene g_scene;

uint16_t s_lastTick, s_lastHblank;
uint32_t s_ticks, s_hblanks;

void clockReset() {
    s_ticks = s_hblanks = 0;
    s_lastTick = COUNTERS[2].value;
    s_lastHblank = COUNTERS[1].value;
}
void clockAccumulate() {
    const uint16_t now = COUNTERS[2].value;
    s_ticks += (uint16_t)(now - s_lastTick);
    s_lastTick = now;
    const uint16_t h = COUNTERS[1].value;
    s_hblanks += (uint16_t)(h - s_lastHblank);
    s_lastHblank = h;
}

// Runs until the guest halts. Returns the T-states.
uint32_t runToHalt(bool jit) {
    // System clock / 8 wraps every 15.5 ms; a chunk stays under that down to
    // 1.3 MHz. Counter 1 counts hblanks and cannot wrap within a chunk, so it
    // catches a chunk that ran long.
    constexpr uint32_t c_chunk = 20000;
    COUNTERS[2].mode = 0x0200;
    clockReset();
    while (!s_cpu.halted) {
#ifndef NOJIT
        if (jit) {
            z80jit::run(s_cpu, c_chunk);
        } else
#endif
        {
            z80::run<false, false, TestBus>(s_cpu, c_chunk);
        }
        clockAccumulate();
    }
    return s_cpu.cycles;
}

void report(const char* core, const char* what, uint32_t cycles) {
    uint32_t ms = s_ticks / 4234;
    const uint32_t hms = (s_hblanks / 15736) * 1000 + (s_hblanks % 15736) * 1000 / 15736;
    if (ms == 0) ms = 1;
    // Within 1% unless counter 2 wrapped; then the hblank figure stands.
    const bool wrapped = hms > ms + ms / 100 + 2;
    const uint32_t kHz = cycles / (wrapped ? hms : ms);
    ramsyscall_printf("Z80 %s %s: %u.%03u MHz (T %u, ms %u, hblank ms %u%s)\n", core, what, kHz / 1000, kHz % 1000,
                      cycles, ms, hms, wrapped ? ", counter 2 wrapped" : "");
}

void clearCpu() {
    uint8_t* p = (uint8_t*)&s_cpu;
    for (uint32_t i = 0; i < sizeof(z80::State); i++) p[i] = 0;
}

bool runTest(bool jit) {
    clearCpu();
    loadTest(s_cpu, s_ram, c_z80doc, c_z80doc_len);
#ifndef NOJIT
    if (jit) z80jit::init(s_cpu);
#endif
    g_testFailures = 0;
    g_testPassed = false;
    const uint32_t cycles = runToHalt(jit);
    const char* const core = jit ? "JIT" : "INTERP";
    report(core, "z80doc", cycles);
    const bool pass = g_testPassed && !g_testFailures && cycles == 1139732412;
    ramsyscall_printf("Z80 %s z80doc: PASS=%d\n", core, pass);
    return pass;
}

const char* const c_kernels[] = {"frame", "tiles", "sprites", "entities", "collide", "blit", "status", "clear", "shift"};
// Repeats, for a few seconds at real speed each.
const uint16_t c_repeats[] = {200, 200, 300, 2000, 1000, 200, 3000, 700, 2000};

uint32_t hashRam() {
    uint32_t h = 2166136261u;
    for (uint32_t i = 0; i < 65536; i++) h = (h ^ s_ram[i]) * 16777619u;
    return h;
}

struct Result {
    uint32_t cycles, hash;
};

Result runGame(unsigned kernel, bool jit) {
    clearCpu();
    for (uint32_t i = 0; i < 65536; i++) s_ram[i] = 0;
    for (uint32_t i = 0; i < c_game_len; i++) s_ram[0x8000 + i] = c_game[i];
    s_cpu.mem = s_ram;
    s_cpu.pc = 0x8000;
    s_cpu.af = kernel << 8;
    s_cpu.de = c_repeats[kernel];
#ifndef NOJIT
    if (jit) z80jit::init(s_cpu);
#endif
    const uint32_t cycles = runToHalt(jit);
    report(jit ? "JIT" : "INTERP", c_kernels[kernel], cycles);
    return {cycles, hashRam()};
}

bool runBench() {
    bool pass = true;
    z80::initTables();
#ifdef MEASURE
    for (unsigned k = 0; k < 9; k++) (void)runGame(k, true);
    pass = runTest(true);
#else
    for (unsigned k = 0; k < 9; k++) {
        const Result i = runGame(k, false);
#ifndef NOJIT
        const Result j = runGame(k, true);
        const bool same = i.cycles == j.cycles && i.hash == j.hash;
        ramsyscall_printf("Z80 %s: same=%d hash %08x %08x\n", c_kernels[k], same, i.hash, j.hash);
        pass = pass && same;
#else
        ramsyscall_printf("Z80 %s: hash %08x\n", c_kernels[k], i.hash);
#endif
    }
#ifndef NOJIT
    pass = runTest(true) && pass;
#endif
#ifndef NOTESTINTERP
    pass = runTest(false) && pass;
#endif
#endif
    ramsyscall_printf("Z80: end PASS=%d\n", pass);
    return pass;
}

void Bench::prepare() {
    psyqo::GPU::Configuration config;
    config.set(psyqo::GPU::Resolution::W320)
        .set(psyqo::GPU::VideoMode::AUTO)
        .set(psyqo::GPU::ColorMode::C15BITS)
        .set(psyqo::GPU::Interlace::PROGRESSIVE);
    gpu().initialize(config);
}

void Bench::createScene() { pushScene(&g_scene); }

void BenchScene::frame() {
    if (m_done) return;
    m_done = true;
    pcsx_exit(runBench() ? 0 : 1);
}

}  // namespace

void testLine(const char* line) { ramsyscall_printf("  %s\n", line); }

int main() { return g_app.run(); }
