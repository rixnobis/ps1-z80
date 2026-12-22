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

#include <stdint.h>

#include "z80.hh"

// A 48K ZX Spectrum: 312 lines of 224 T-states, an interrupt at the start of
// each frame, the ULA port and a Kempston joystick. The ULA's memory contention
// and the floating bus are not modelled.

namespace zx {

constexpr uint32_t c_clock = 3500000;
constexpr uint32_t c_lineCycles = 224;
constexpr uint32_t c_lines = 312;
constexpr uint32_t c_frameCycles = c_lineCycles * c_lines;
constexpr uint32_t c_firstLine = 64;  // of the 192 with pixels

// Writes to port feh, as T-states into the frame and the value.
struct Event {
    uint32_t t : 24;
    uint32_t v : 8;
};
constexpr uint32_t c_maxEvents = 4096;

// The ULA answers four times in its half of the port space, and the rest reads
// as ff except for the joystick.
struct Bus {
    static inline uint32_t read(const uint8_t* mem, uint32_t a) { return mem[a]; }
    static inline bool write(uint8_t* mem, uint32_t a, uint32_t v) {
        if (a >= 0x4000) mem[a] = v;
        return false;
    }
    static uint32_t in(z80::State& st, uint32_t port, uint32_t cyc);
    static bool out(z80::State& st, uint32_t port, uint32_t v, uint32_t cyc);
};

typedef z80::Stop (*Core)(z80::State& st, uint32_t budget);
z80::Stop interpCore(z80::State& st, uint32_t budget);

extern uint8_t g_mem[65540];
extern z80::State* g_cpu;
extern Event g_events[c_maxEvents];
extern uint32_t g_eventCount;
extern uint8_t g_ulaStart;  // port feh at the start of the frame
extern uint8_t g_ula;       // and now
extern uint8_t g_keys[8];   // rows from CAPS-V to B-SPACE, 0 for a held key
extern uint8_t g_joystick;  // Kempston: right, left, down, up, fire
extern uint32_t g_frame;

// The state can live in the scratchpad, so the caller provides it. Without a ROM
// every call into the first 16K just returns, which is enough for a game that
// brings its own interrupt handler, keyboard routine and font.
void init(z80::State* cpu, Core core, const uint8_t* rom = nullptr);
// A 48K SNA snapshot. Returns false if it is not one.
bool loadSna(const uint8_t* sna, uint32_t size);
// A tape image whose BASIC loader is the usual CLEAR, LOAD "" CODE or SCREEN$, and
// RANDOMIZE USR. The loader is carried out here, not by the ROM. Returns false on
// a tape that needs more than that.
bool loadTap(const uint8_t* tap, uint32_t size);
void runFrame();

inline uint32_t pixelAddress(uint32_t y) { return 0x4000 | ((y & 0xc0) << 5) | ((y & 7) << 8) | ((y & 0x38) << 2); }

}  // namespace zx
