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

// A Sega Master System on the PlayStation. 60 Hz NTSC like the console, so one
// guest frame per display frame. The VDP's mode-4 screen is composited on the CPU
// into one 8bpp image, 256x192, the colour index being palette*16 + pixel, and
// drawn as a single textured rectangle whose CLUT is the VDP's CRAM.

#include <stdint.h>

#include "common/hardware/counters.h"
#include "common/syscalls/syscalls.h"
#include "game.h"
#include "psyqo/advancedpad.hh"
#include "psyqo/application.hh"
#include "psyqo/gpu.hh"
#include "psyqo/scene.hh"
#include "sms.hh"
#include "z80jit.hh"

namespace {

#define s_cpu (*(z80::State*)0x1f800000)

// VRAM: the 8bpp screen (256 texels = 128 columns) and a 256-entry CLUT.
constexpr uint32_t c_texX = 512;
constexpr uint32_t c_clutX = 512;
constexpr uint32_t c_clutY = 256;
// 8bpp texture page, colour-depth bits = 01.
constexpr uint32_t c_tpage = 0xe1000000 | (c_texX / 64) | (1 << 7) | (1 << 10);
constexpr uint32_t c_originX = 32;  // 256 centred in 320... W256 is 256 wide, so 0
constexpr uint32_t c_originY = 24;

static uint8_t s_screen[192][256];
static uint16_t s_tex[192][128];  // the same, two pixels to a word

static uint16_t bgr15(uint16_t cram) {
    // CRAM is --BBGGRR, two bits each; spread to five.
    const uint32_t r = (cram & 3) * 10, g = ((cram >> 2) & 3) * 10, b = ((cram >> 4) & 3) * 10;
    const uint16_t v = (r >> 1) | ((g >> 1) << 5) | ((b >> 1) << 10);
    return v ? v : 0x8000;
}

static void composite() {
    const sms::VDP& v = sms::g_vdp;
    const uint8_t* vram = v.vram;
    const uint32_t ntBase = (v.reg[2] & 0x0e) << 10;
    const uint32_t hscroll = v.reg[8];
    const uint32_t vscroll = v.reg[9];
    const bool lockTop = v.reg[0] & 0x40;   // top two rows ignore hscroll
    const bool lockRight = v.reg[0] & 0x80;  // right eight columns ignore vscroll

    for (uint32_t y = 0; y < 192; y++) {
        uint8_t* out = s_screen[y];
        for (uint32_t x = 0; x < 256; x++) {
            const uint32_t sx = (lockTop && y < 16) ? x : (x - hscroll) & 255;
            const uint32_t sy = (lockRight && x >= 192) ? y : (y + vscroll) % 224;
            const uint32_t cell = ntBase + (sy >> 3) * 64 + (sx >> 3) * 2;
            const uint32_t e = vram[cell] | (vram[cell + 1] << 8);
            uint32_t tx = sx & 7, ty = sy & 7;
            if (e & 0x200) tx = 7 - tx;
            if (e & 0x400) ty = 7 - ty;
            const uint8_t* p = vram + (e & 0x1ff) * 32 + ty * 4;
            const uint32_t bit = 7 - tx;
            const uint32_t idx = ((p[0] >> bit) & 1) | (((p[1] >> bit) & 1) << 1) | (((p[2] >> bit) & 1) << 2) |
                                 (((p[3] >> bit) & 1) << 3);
            out[x] = ((e >> 11) & 1) * 16 + idx;
        }
    }

    // Sprites: CRAM 16..31, colour 0 transparent, 8x8 or 8x16, from reg6's base.
    const uint32_t sat = (v.reg[5] & 0x7e) << 7;
    const uint32_t sprBase = (v.reg[6] & 4) << 11;
    const bool tall = v.reg[1] & 2;
    const uint32_t h = tall ? 16 : 8;
    const bool shift = v.reg[0] & 8;  // sprites shifted left eight pixels
    for (uint32_t i = 0; i < 64; i++) {
        uint32_t sy = vram[sat + i];
        if (sy == 0xd0) break;
        sy = (sy + 1) & 0xff;
        int32_t sx = vram[sat + 128 + i * 2];
        uint32_t tile = vram[sat + 128 + i * 2 + 1];
        if (shift) sx -= 8;
        if (tall) tile &= 0xfe;
        for (uint32_t r = 0; r < h; r++) {
            const int32_t py = (int32_t)sy + (int32_t)r;
            if (py < 0 || py >= 192) continue;
            const uint8_t* p = vram + tile * 32 + r * 4;
            uint8_t* out = s_screen[py];
            for (uint32_t c = 0; c < 8; c++) {
                const int32_t px = sx + (int32_t)c;
                if (px < 0 || px >= 256) continue;
                const uint32_t bit = 7 - c;
                const uint32_t idx = ((p[0] >> bit) & 1) | (((p[1] >> bit) & 1) << 1) | (((p[2] >> bit) & 1) << 2) |
                                     (((p[3] >> bit) & 1) << 3);
                if (idx) out[px] = 16 + idx;
            }
        }
    }

    for (uint32_t y = 0; y < 192; y++) {
        const uint8_t* in = s_screen[y];
        uint16_t* w = s_tex[y];
        for (uint32_t x = 0; x < 256; x += 2) w[x >> 1] = in[x] | (in[x + 1] << 8);
    }
}

class SMSApp final : public psyqo::Application {
    void prepare() override;
    void createScene() override;
};

class SMSScene final : public psyqo::Scene {
    void start(StartReason) override;
    void frame() override;
};

SMSApp g_app;
SMSScene g_scene;
psyqo::AdvancedPad g_pad;

void SMSApp::prepare() {
    psyqo::GPU::Configuration config;
    config.set(psyqo::GPU::Resolution::W256)
        .set(psyqo::GPU::VideoMode::NTSC)
        .set(psyqo::GPU::ColorMode::C15BITS)
        .set(psyqo::GPU::Interlace::PROGRESSIVE);
    gpu().initialize(config);
    g_pad.initialize();
}

void SMSApp::createScene() { pushScene(&g_scene); }

struct Node {
    uintptr_t head;
    uint32_t words[12];
    uint32_t count;
    size_t getActualFragmentSize() const { return count; }
};
static Node s_draw;

void SMSScene::start(StartReason) {
    z80::initTables();
    sms::init(&s_cpu, z80jit::run, c_rom, c_rom_len);
    z80jit::init(s_cpu);
    ramsyscall_printf("SMS: loaded %u-byte rom, pc=%04x\n", c_rom_len, s_cpu.pc);
}

void SMSScene::frame() {
    using B = psyqo::AdvancedPad::Button;
    const auto p = psyqo::AdvancedPad::Pad::Pad1a;
    auto down = [&](B b) { return g_pad.isButtonPressed(p, b); };
    // SMS port, active low: bit0 up,1 down,2 left,3 right,4 TL(button1),5 TR(button2).
    uint8_t j = 0xff;
    auto clr = [&](uint32_t bit, bool on) { if (on) j &= ~(1 << bit); };
    clr(0, down(B::Up));
    clr(1, down(B::Down));
    clr(2, down(B::Left));
    clr(3, down(B::Right));
    clr(4, down(B::Cross) || down(B::Circle));
    clr(5, down(B::Square) || down(B::Triangle) || down(B::Start));
    sms::g_port1 = j;

    sms::runFrame();
    composite();

    psyqo::Rect texRect;
    texRect.pos = {{.x = (int16_t)c_texX, .y = 0}};
    texRect.size = {{.w = 128, .h = 192}};
    gpu().uploadToVRAM(&s_tex[0][0], texRect);

    static uint16_t clut[256];
    for (uint32_t i = 0; i < 32; i++) clut[i] = bgr15(sms::g_vdp.cram[i]);
    psyqo::Rect clutRect;
    clutRect.pos = {{.x = (int16_t)c_clutX, .y = (int16_t)c_clutY}};
    clutRect.size = {{.w = 256, .h = 1}};
    gpu().uploadToVRAM(clut, clutRect);

    // One 8bpp textured rectangle for the whole screen.
    s_draw.count = 0;
    uint32_t* w = s_draw.words;
    *w++ = 0x01000000;    // flush texture cache
    *w++ = c_tpage;
    *w++ = 0x65808080;    // textured rect, raw
    *w++ = (c_originY << 16) | c_originX;
    *w++ = (((c_clutY << 6) | (c_clutX >> 4)) << 16) | (0 << 8) | 0;
    *w++ = (192 << 16) | 256;
    s_draw.count = 6;
    gpu().chain(s_draw);

    static uint32_t s_dbg;
    if ((s_dbg++ % 120) == 0) {
        const sms::VDP& v = sms::g_vdp;
        ramsyscall_printf("SMS f=%u pc=%04x reg1=%02x nt=%02x cram0=%03x cram1=%03x cram17=%03x\n", sms::g_frame,
                          s_cpu.pc, v.reg[1], v.reg[2], v.cram[0], v.cram[1], v.cram[17]);
    }
}

}  // namespace

int main() { return g_app.run(); }
