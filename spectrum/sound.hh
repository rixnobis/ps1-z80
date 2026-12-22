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

// The speaker, streamed to a looping SPU voice. ADPCM without a predictor stores
// four bits per sample as they are, and a speaker that is either in or out only
// needs how much of each sample it was out for, so there is nothing to encode.

namespace zxsound {

constexpr uint32_t c_groupSamples = 224;  // eight ADPCM blocks, one DMA block
constexpr uint32_t c_ringGroups = 16;

void start();
// SPU samples since start().
uint32_t samplesPlayed();
uint32_t samplesQueued();
// Turns the frame just emulated into samples.
void frame();
extern uint32_t g_underruns;

}  // namespace zxsound
