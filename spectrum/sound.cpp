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

#include "sound.hh"

#include "common/hardware/counters.h"
#include "common/hardware/spu.h"
#include "psyqo/spu.hh"
#include "spectrum.hh"

namespace zxsound {

uint32_t g_underruns;

static constexpr uint32_t c_groupBytes = 128;
static constexpr uint32_t c_blocksPerGroup = c_groupBytes / 16;
static constexpr uint32_t c_spuAddress = 0x2000;
static uint8_t s_group[c_groupBytes] __attribute__((aligned(4)));
static uint32_t s_fill;     // samples in s_group
static uint32_t s_inBlock;  // and in its current ADPCM block
static uint8_t* s_at;       // whose samples start here
static uint32_t s_queued;   // samples in the SPU, ever
static uint32_t s_ticks;    // system clock / 8 since start, 96 per sample
static uint16_t s_lastTick;
static uint32_t s_lastHblank;

// Counter 2 wraps in less than a video frame. Counter 1 says roughly how long it
// has been, which settles how many times.
static void tick() {
    const uint16_t now = COUNTERS[2].value;
    const uint32_t h = COUNTERS[1].value;
    const uint32_t rough = ((h - s_lastHblank) & 0xffff) * 269;  // 4233600 / 15734
    uint32_t d = (uint16_t)(now - s_lastTick);
    while (d + 0x8000 < rough) d += 0x10000;
    s_ticks += d;
    s_lastTick = now;
    s_lastHblank = h;
}

static void clearGroup() {
    uint32_t* const w = reinterpret_cast<uint32_t*>(s_group);
    for (uint32_t i = 0; i < c_groupBytes / 4; i++) w[i] = 0;
    s_fill = s_inBlock = 0;
    s_at = s_group + 2;
}

static void flush() {
    const uint32_t g = (s_queued / c_groupSamples) % c_ringGroups;
    for (uint32_t b = 0; b < c_blocksPerGroup; b++) {
        s_group[b * 16] = 1;  // no filter, half scale
        s_group[b * 16 + 1] =
            g == 0 && b == 0 ? 4 : g == c_ringGroups - 1 && b == c_blocksPerGroup - 1 ? 3 : 2;
    }
    // Block size 0 lets the SPU pick the largest valid one; the group is bigger
    // than the maximum DMA block, so one call still sends it in a couple blocks.
    psyqo::SPU::dmaWrite(c_spuAddress + g * c_groupBytes, s_group, c_groupBytes, 0);
    s_queued += c_groupSamples;
    clearGroup();
}

// Adds samples of one level. s_at is the byte the next one goes to.
static void put(uint32_t level, uint32_t count) {
    const uint8_t both = level | (level << 4);
    while (count) {
        uint32_t n = 28 - s_inBlock;
        if (n > count) n = count;
        count -= n;
        s_fill += n;
        uint32_t k = s_inBlock;
        s_inBlock += n;
        if (level) {
            uint8_t* p = s_at + (k >> 1);
            if (k & 1) {
                *p++ |= level << 4;
                n--;
            }
            for (; n >= 2; n -= 2) *p++ = both;
            if (n) *p = level;
        }
        if (s_inBlock == 28) {
            s_inBlock = 0;
            s_at += 16;
            if (s_fill == c_groupSamples) flush();
        }
    }
}

void start() {
    COUNTERS[2].mode = 0x0200;
    clearGroup();
    s_queued = 0;
    // Half a ring of silence to begin with.
    for (uint32_t i = 0; i < c_ringGroups; i++) flush();
    s_queued = c_ringGroups / 2 * c_groupSamples;
    psyqo::SPU::ChannelPlaybackConfig config;
    config.sampleRate.value = 0x1000;
    config.volumeLeft = config.volumeRight = 0x1800;
    config.adsr = 0x000000ff;  // attack at once and stay there
    psyqo::SPU::playADPCM(0, c_spuAddress, config, true);
    s_ticks = 0;
    s_lastTick = COUNTERS[2].value;
    s_lastHblank = COUNTERS[1].value;
}

uint32_t samplesPlayed() {
    tick();
    return s_ticks / 96;
}
uint32_t samplesQueued() { return s_queued + s_fill; }

void frame() {
    // Sample boundaries in 1/1024 T-states: 3500000 / 44100.
    static constexpr uint32_t c_step = 81270;
    static uint32_t s_next = c_step;  // end of the current sample, from the frame start
    static uint32_t s_high = 0;       // how long the speaker was out in it
    if ((int32_t)(s_queued - s_ticks / 96) < 0) {
        g_underruns++;
        s_queued = (s_ticks / 96 / c_groupSamples + 4) * c_groupSamples;
    }
    uint32_t t = 0, i = 0;
    bool out = zx::g_ulaStart & 0x10;
    for (;;) {
        const bool last = i == zx::g_eventCount;
        const uint32_t to = (last ? zx::c_frameCycles : zx::g_events[i].t) << 10;
        while (s_next <= to) {
            if (out) s_high += s_next - t;
            // 361 / 2^22 is 7 / c_step.
            put((s_high * 361 + (1 << 21)) >> 22, 1);
            t = s_next;
            s_high = 0;
            s_next += c_step;
            // Whole samples until the speaker moves again.
            if (to >= s_next + 4 * c_step) {
                const uint32_t n = (to - t) / c_step;
                put(out ? 7 : 0, n);
                t += n * c_step;
                s_next += n * c_step;
            }
        }
        if (to > t) {
            if (out) s_high += to - t;
            t = to;
        }
        if (last) break;
        out = zx::g_events[i++].v & 0x10;
    }
    s_next -= zx::c_frameCycles << 10;
}

}  // namespace zxsound
