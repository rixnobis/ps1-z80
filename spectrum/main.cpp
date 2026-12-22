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

// A ZX Spectrum 48K on the PlayStation. The screen is turned into a 4bpp
// texture of its 256x192 bitmap once per frame and drawn as runs of cells, one
// CLUT per attribute. The border comes from the recorded port FEh writes, the
// beeper from the same writes through sound.cpp, and the pad is a Kempston
// joystick plus a few keys for the menu. The guest is paced to 50 Hz off the
// hblank counter, independent of the 60 Hz display.

#include <stdint.h>

#include "common/hardware/counters.h"
#include "common/syscalls/syscalls.h"
#include "game.h"
#include "psyqo/advancedpad.hh"
#include "psyqo/application.hh"
#include "psyqo/gpu.hh"
#include "psyqo/scene.hh"
#include "psyqo/spu.hh"
#include "sound.hh"
#include "spectrum.hh"
#include "z80jit.hh"

namespace {

// State lives at the start of the scratchpad, as the recompiler expects.
#define s_cpu (*(z80::State*)0x1f800000)

// Display: the 256x192 screen centred in 320x240, the rest border.
constexpr uint32_t c_originX = 32;
constexpr uint32_t c_originY = 24;

// VRAM. Two 4bpp screen textures (one being drawn while the other is filled),
// 256 texels = 64 VRAM columns each, and a column of 256 CLUTs.
constexpr uint32_t c_texX[2] = {512, 576};
constexpr uint32_t c_clutX = 512;
constexpr uint32_t c_clutY = 256;

static inline uint32_t tpageWord(uint32_t parity) { return 0xe1000000 | (c_texX[parity] / 64) | (1 << 10); }
static inline uint32_t clutField(uint32_t index) { return ((c_clutY + index) << 6) | (c_clutX >> 4); }

// A DMA chain node: up to 12 payload words, like the C64 renderer's.
struct Node {
    uintptr_t head;
    uint32_t words[12];
    uint32_t count;
    size_t getActualFragmentSize() const { return count; }
};
constexpr uint32_t c_maxNodes = 512;
static Node s_buf[2][c_maxNodes];
static Node* s_nodes;
static uint32_t s_count;
static uint32_t s_dropped;
static uint32_t s_parity;

static uint32_t* reserve(uint32_t words) {
    if (s_count == 0 || s_buf[s_parity][s_count - 1].count + words > 12) {
        if (s_count == c_maxNodes) {
            s_dropped++;
            return nullptr;
        }
        s_nodes[s_count++].count = 0;
    }
    Node& n = s_nodes[s_count - 1];
    uint32_t* p = n.words + n.count;
    n.count += words;
    return p;
}

// The 15-bit colour of each Spectrum colour at both brightnesses.
static uint16_t s_colour[16];
static inline uint16_t bgr15(uint32_t r, uint32_t g, uint32_t b) {
    uint16_t v = (r >> 3) | ((g >> 3) << 5) | ((b >> 3) << 10);
    return v ? v : 0x8000;
}

// The screen texture, built on the CPU then uploaded.
static uint16_t s_tex[64 * 192];

static void command(uint32_t word) {
    uint32_t* p = reserve(1);
    if (p) p[0] = word;
}

static void emitBorderRect(uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t colour) {
    uint32_t* p = reserve(3);
    if (!p) return;
    uint32_t c = s_colour[colour & 7];
    uint32_t r = (c & 0x1f) << 3, g = ((c >> 5) & 0x1f) << 3, b = ((c >> 10) & 0x1f) << 3;
    p[0] = 0x60000000 | (b << 16) | (g << 8) | r;
    p[1] = (y << 16) | x;
    p[2] = (h << 16) | w;
}

// A run of cells on one text row, all the same attribute.
static void emitCells(uint32_t row, uint32_t col, uint32_t cells, uint32_t clut) {
    uint32_t* p = reserve(4);
    if (!p) return;
    p[0] = 0x65808080;
    p[1] = ((c_originY + row * 8) << 16) | (c_originX + col * 8);
    p[2] = (clutField(clut) << 16) | ((row * 8) << 8) | (col * 8);
    p[3] = (8 << 16) | (cells * 8);
}

// Per display line, the border colour, from the port FEh events.
static uint8_t s_border[240];

static void buildBorder() {
    // PS1 line y shows Spectrum line (c_firstLine - c_originY) + y.
    const int32_t base = (int32_t)zx::c_firstLine - (int32_t)c_originY;
    uint8_t cur = zx::g_ulaStart & 7;
    uint32_t ev = 0;
    for (uint32_t y = 0; y < 240; y++) {
        const int32_t specLine = base + (int32_t)y;
        const uint32_t tEnd = specLine < 0 ? 0 : (uint32_t)specLine * zx::c_lineCycles;
        while (ev < zx::g_eventCount && zx::g_events[ev].t <= tEnd) cur = zx::g_events[ev++].v & 7;
        s_border[y] = cur;
    }
}

static void drawBorder() {
    // Top and bottom full-width bands, and left/right strips beside the screen,
    // each merged while the colour holds.
    const uint32_t screenTop = c_originY, screenBot = c_originY + 192;
    uint32_t y = 0;
    while (y < 240) {
        uint32_t h = 1;
        while (y + h < 240 && s_border[y + h] == s_border[y] && ((y + h < screenTop) == (y < screenTop)) &&
               ((y + h >= screenBot) == (y >= screenBot)))
            h++;
        if (y + h <= screenTop || y >= screenBot) {
            emitBorderRect(0, y, 320, h, s_border[y]);
        } else {
            emitBorderRect(0, y, c_originX, h, s_border[y]);
            emitBorderRect(c_originX + 256, y, 320 - c_originX - 256, h, s_border[y]);
        }
        y += h;
    }
}

static void buildTexture() {
    for (uint32_t ty = 0; ty < 192; ty++) {
        const uint32_t addr = zx::pixelAddress(ty);
        uint16_t* out = s_tex + ty * 64;
        for (uint32_t bc = 0; bc < 32; bc++) {
            const uint32_t b = zx::g_mem[addr + bc];
            // Eight pixels, leftmost in bit 7, into two 4bpp words.
            uint32_t w0 = 0, w1 = 0;
            for (uint32_t k = 0; k < 4; k++) {
                if (b & (0x80 >> k)) w0 |= 1u << (k * 4);
                if (b & (0x08 >> k)) w1 |= 1u << (k * 4);
            }
            out[bc * 2] = w0;
            out[bc * 2 + 1] = w1;
        }
    }
}

static void drawScreen(bool flashOn) {
    for (uint32_t row = 0; row < 24; row++) {
        const uint8_t* attrs = zx::g_mem + 0x5800 + row * 32;
        uint32_t col = 0;
        while (col < 32) {
            const uint8_t a = attrs[col];
            uint32_t clut = a & 0x7f;
            if ((a & 0x80) && flashOn) clut |= 0x80;  // flash: the swapped CLUT
            uint32_t run = 1;
            while (col + run < 32) {
                const uint8_t a2 = attrs[col + run];
                uint32_t c2 = a2 & 0x7f;
                if ((a2 & 0x80) && flashOn) c2 |= 0x80;
                if (c2 != clut) break;
                run++;
            }
            emitCells(row, col, run, clut);
            col += run;
        }
    }
}

class SpectrumApp final : public psyqo::Application {
    void prepare() override;
    void createScene() override;
};

class SpectrumScene final : public psyqo::Scene {
    void start(StartReason) override;
    void frame() override;
};

SpectrumApp g_app;
SpectrumScene g_scene;
psyqo::AdvancedPad g_pad;

void SpectrumApp::prepare() {
    psyqo::GPU::Configuration config;
    config.set(psyqo::GPU::Resolution::W320)
        .set(psyqo::GPU::VideoMode::NTSC)
        .set(psyqo::GPU::ColorMode::C15BITS)
        .set(psyqo::GPU::Interlace::PROGRESSIVE);
    gpu().initialize(config);
    psyqo::SPU::initialize();
    g_pad.initialize();
}

void SpectrumApp::createScene() { pushScene(&g_scene); }

static uint32_t s_lastHblank;
static uint32_t s_accum;         // hblanks x 50, carried between frames
static uint32_t s_guestTarget;   // guest frames that should have run by now

void SpectrumScene::start(StartReason) {
    // Spectrum colours: 0xd7 off, 0xff bright.
    for (uint32_t i = 0; i < 16; i++) {
        const uint32_t v = (i & 8) ? 0xff : 0xd7;
        const uint32_t c = i & 7;
        s_colour[i] = bgr15((c & 2) ? v : 0, (c & 4) ? v : 0, (c & 1) ? v : 0);
    }
    // 256 CLUTs: 0..127 are (ink, paper, bright) with entry 0 = paper, entry
    // 1 = ink; 128..255 the same with ink and paper swapped, for flash.
    static uint16_t cluts[256 * 16];
    for (uint32_t a = 0; a < 128; a++) {
        const uint32_t bright = (a >> 6) & 1;
        const uint16_t ink = s_colour[(a & 7) | (bright << 3)];
        const uint16_t paper = s_colour[((a >> 3) & 7) | (bright << 3)];
        cluts[a * 16 + 0] = paper;
        cluts[a * 16 + 1] = ink;
        cluts[(128 + a) * 16 + 0] = ink;
        cluts[(128 + a) * 16 + 1] = paper;
    }
    psyqo::Rect clutRect;
    clutRect.pos = {{.x = (int16_t)c_clutX, .y = (int16_t)c_clutY}};
    clutRect.size = {{.w = 16, .h = 256}};
    gpu().uploadToVRAM(cluts, clutRect);

    z80::initTables();
    zx::init(&s_cpu, z80jit::run);
    z80jit::init(s_cpu);
    zx::loadTap(c_tap, c_tap_len);
    zxsound::start();

    COUNTERS[1].mode = 0;  // hblank counter, free running
    s_lastHblank = COUNTERS[1].value;
    s_accum = 0;
    s_guestTarget = 0;
    ramsyscall_printf("Spectrum: loaded %u-byte tap, pc=%04x\n", c_tap_len, s_cpu.pc);
}

void SpectrumScene::frame() {
    // Pace the guest to 50 Hz off the hblank counter (15734 Hz): one Spectrum
    // frame is 314.68 hblanks. Run however many frames are due, at most two, so
    // a hitch never spirals.
    // One Spectrum frame is 15734 / 50 hblanks. Accumulate hblanks x 50 and take
    // one guest frame per 15734, which is exact 50 Hz with no 64-bit divide.
    const uint32_t now = COUNTERS[1].value;
    s_accum += (uint32_t)(uint16_t)(now - s_lastHblank) * 50;
    s_lastHblank = now;
    while (s_accum >= 15734) {
        s_accum -= 15734;
        s_guestTarget++;
    }
    if (s_guestTarget > zx::g_frame + 2) s_guestTarget = zx::g_frame + 2;

    // Pad: Kempston (right, left, down, up, fire) plus keys for the menu.
    using B = psyqo::AdvancedPad::Button;
    const auto p = psyqo::AdvancedPad::Pad::Pad1a;
    auto down = [&](B b) { return g_pad.isButtonPressed(p, b); };
    for (uint32_t r = 0; r < 8; r++) zx::g_keys[r] = 0x1f;
    zx::g_joystick = (down(B::Right) ? 1 : 0) | (down(B::Left) ? 2 : 0) | (down(B::Down) ? 4 : 0) |
                     (down(B::Up) ? 8 : 0) | (down(B::Cross) ? 16 : 0);
    // Start = SPACE (dismiss / any key), Triangle = 2 (Kempston), Square = 1
    // (keyboard), Circle = 3 (Sinclair). Row 3 is 1..5, row 7 bit 0 is SPACE.
    if (down(B::Start)) zx::g_keys[7] &= ~0x01;
    if (down(B::Square)) zx::g_keys[3] &= ~0x01;
    if (down(B::Triangle)) zx::g_keys[3] &= ~0x02;
    if (down(B::Circle)) zx::g_keys[3] &= ~0x04;

    uint32_t ran = 0;
    while (s_guestTarget > zx::g_frame && ran < 2) {
        zx::runFrame();
        zxsound::frame();
        ran++;
    }

    // Draw the frame just emulated.
    s_parity ^= 1;
    s_nodes = s_buf[s_parity];
    s_count = 0;

    buildTexture();
    psyqo::Rect texRect;
    texRect.pos = {{.x = (int16_t)c_texX[s_parity], .y = 0}};
    texRect.size = {{.w = 64, .h = 192}};
    gpu().uploadToVRAM(s_tex, texRect);

    buildBorder();
    drawBorder();
    command(0x01000000);  // flush the texture cache after the upload
    command(tpageWord(s_parity));
    drawScreen((zx::g_frame & 16) != 0);

    for (uint32_t i = 0; i < s_count; i++) gpu().chain(s_nodes[i]);
}

}  // namespace

int main() { return g_app.run(); }
