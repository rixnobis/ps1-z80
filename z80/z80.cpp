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

#include "z80.hh"

namespace z80 {

uint8_t g_sz[256];
uint8_t g_szp[256];
uint8_t g_inc[256];
uint8_t g_dec[256];
uint8_t g_codeBits[8192];

void initTables() {
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t f = i & (SF | XF | YF);
        if (i == 0) f |= ZF;
        g_sz[i] = f;
        g_inc[i] = f | (i == 0x80 ? PF : 0) | ((i & 0xf) == 0 ? HF : 0);
        g_dec[i] = f | NF | (i == 0x7f ? PF : 0) | ((i & 0xf) == 0xf ? HF : 0);
        uint32_t p = i ^ (i >> 4);
        p ^= p >> 2;
        p ^= p >> 1;
        g_szp[i] = f | ((p & 1) ? 0 : PF);
    }
}

}  // namespace z80
