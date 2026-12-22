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

#include "psg.hh"

#include "common/hardware/spu.h"
#include "psyqo/spu.hh"

namespace psg {

// Samples per step of the generators. One tone period is 2 steps of N, at
// 3579545 / 16 steps a second. Shorter periods get more of them in a block.
struct Wave {
    uint16_t minimum;  // N, for a pitch the SPU can do
    uint32_t pitch;    // times 1 / N
    uint32_t address;
};
constexpr uint32_t c_base = 0x2000;
static const Wave c_tones[3] = {
    {18, 290879, c_base},           // 28 samples a period
    {9, 145440, c_base + 32},       // 14
    {3, 41554, c_base + 64},        // 4
};
constexpr uint32_t c_whiteAddress = c_base + 0x100;
constexpr uint32_t c_whiteBlocks = 512;
constexpr uint32_t c_periodicAddress = c_whiteAddress + c_whiteBlocks * 16;
constexpr uint32_t c_periodicBlocks = 16;
constexpr uint32_t c_noisePitch = 41554;  // four samples a shift, times 1 / N

static uint16_t s_period[3];
static uint8_t s_noise;
static uint8_t s_attenuation[4];
static uint8_t s_latch;
static bool s_noiseWritten;
static uint32_t s_playing[4];
// 2 dB a step.
static const uint16_t c_volume[16] = {0x0fff, 3253, 2584, 2052, 1630, 1295, 1029, 817,
                                      649,    515,  409,  325,  258,  205,  163,  0};

static uint8_t s_blocks[512] __attribute__((aligned(4)));

// Uploads a loop whose samples come from next().
template <typename F>
static void upload(uint32_t address, uint32_t blocks, F&& next) {
    uint32_t fill = 0;
    for (uint32_t b = 0; b < blocks; b++) {
        uint8_t* p = s_blocks + fill;
        p[0] = 0;  // no filter, full scale
        p[1] = (b == 0 ? 4 : 0) | (b == blocks - 1 ? 3 : 2);
        for (uint32_t i = 0; i < 14; i++) {
            const uint32_t lo = next() ? 7 : 9;
            const uint32_t hi = next() ? 7 : 9;
            p[2 + i] = lo | (hi << 4);
        }
        fill += 16;
        if (fill == sizeof(s_blocks) || b == blocks - 1) {
            psyqo::SPU::dmaWrite(address, s_blocks, fill);
            address += fill;
            fill = 0;
        }
    }
}

static void play(uint32_t voice, uint32_t address) {
    if (s_playing[voice] == address) return;
    s_playing[voice] = address;
    psyqo::SPU::ChannelPlaybackConfig config;
    config.sampleRate.value = 0;
    config.volumeLeft = config.volumeRight = 0;
    config.adsr = 0x000000ff;  // attack at once and stay there
    psyqo::SPU::playADPCM(voice, address, config, false);
}

void start() {
    static const uint8_t c_half[3] = {14, 7, 2};
    for (uint32_t w = 0; w < 3; w++) {
        uint32_t n = 0;
        upload(c_tones[w].address, 2, [&]() { return (n++ / c_half[w]) & 1; });
    }
    uint32_t shift = 0x8000, n = 0;
    upload(c_whiteAddress, c_whiteBlocks, [&]() {
        const bool out = shift & 1;
        if ((++n & 3) == 0) shift = (shift >> 1) | (((shift ^ (shift >> 3)) & 1) << 15);
        return out;
    });
    shift = 0x8000, n = 0;
    upload(c_periodicAddress, c_periodicBlocks, [&]() {
        const bool out = shift & 1;
        if ((++n & 3) == 0) shift = (shift >> 1) | ((shift & 1) << 15);
        return out;
    });
    for (uint32_t i = 0; i < 3; i++) s_period[i] = 0;
    for (uint32_t i = 0; i < 4; i++) {
        s_attenuation[i] = 15;
        s_playing[i] = 0;
    }
    s_noise = s_latch = 0;
    s_noiseWritten = false;
}

void write(uint8_t v) {
    if (v & 0x80) s_latch = (v >> 4) & 7;
    const uint32_t channel = s_latch >> 1;
    if (s_latch & 1) {
        s_attenuation[channel] = v & 15;
    } else if (channel == 3) {
        s_noise = v & 7;
        s_noiseWritten = true;
    } else if (v & 0x80) {
        s_period[channel] = (s_period[channel] & 0x3f0) | (v & 15);
    } else {
        s_period[channel] = (s_period[channel] & 15) | ((v & 0x3f) << 4);
    }
}

void frame() {
    for (uint32_t i = 0; i < 3; i++) {
        const uint32_t n = s_period[i];
        uint32_t volume = c_volume[s_attenuation[i]];
        if (n < c_tones[2].minimum) {
            // A constant level, or past what can be heard.
            volume = 0;
        } else {
            const Wave& w = c_tones[n >= c_tones[0].minimum ? 0 : n >= c_tones[1].minimum ? 1 : 2];
            play(i, w.address);
            SPU_VOICES[i].sampleRate = w.pitch / n;
        }
        SPU_VOICES[i].volumeLeft = volume;
        SPU_VOICES[i].volumeRight = volume;
    }
    if (s_noiseWritten) {
        // Writing the register restarts the shift register.
        s_noiseWritten = false;
        s_playing[3] = 0;
    }
    play(3, (s_noise & 4) ? c_whiteAddress : c_periodicAddress);
    uint32_t n = (s_noise & 3) == 3 ? s_period[2] : 0x10 << (s_noise & 3);
    if (n < 3) n = 3;
    SPU_VOICES[3].sampleRate = c_noisePitch / n;
    SPU_VOICES[3].volumeLeft = c_volume[s_attenuation[3]];
    SPU_VOICES[3].volumeRight = c_volume[s_attenuation[3]];
}

}  // namespace psg
