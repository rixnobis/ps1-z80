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

// VRAM: the 4bpp screen texture, 256 texels in 64 VRAM columns, and a column of
// 256 CLUTs.
constexpr uint32_t c_texX = 576;
constexpr uint32_t c_clutX = 512;
constexpr uint32_t c_clutY = 256;

constexpr uint32_t c_tpage = 0xe1000000 | (c_texX / 64) | (1 << 10);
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

// The texture goes to VRAM at the head of the chain, four lines to a node. The
// chain still being drawn has the GPU DMA to itself, so there is no uploading
// from frame() directly.
struct UploadNode {
    uintptr_t head;
    uint32_t words[3 + 128];
    size_t getActualFragmentSize() const { return 3 + 128; }
};
static UploadNode s_uploads[2][48];
static uint32_t s_expand[256];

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

// The bitmap as it is in VRAM. Four lines go up again when any of them changed.
static uint32_t s_shown[48][32];
static bool s_changed[48];

static void buildTexture() {
    static bool s_all = true;
    for (uint32_t n = 0; n < 48; n++) {
        // Four lines 256 bytes apart.
        const uint32_t* in = reinterpret_cast<const uint32_t*>(zx::g_mem + zx::pixelAddress(n * 4));
        uint32_t* shown = s_shown[n];
        uint32_t diff = s_all;
        for (uint32_t i = 0; i < 8; i++, in++, shown += 4) {
            const uint32_t a = in[0], b = in[64], c = in[128], d = in[192];
            diff |= (a ^ shown[0]) | (b ^ shown[1]) | (c ^ shown[2]) | (d ^ shown[3]);
            shown[0] = a, shown[1] = b, shown[2] = c, shown[3] = d;
        }
        s_changed[n] = diff != 0;
        if (!diff) continue;
        uint32_t* out = s_uploads[s_parity][n].words;
        *out++ = 0xa0000000;
        *out++ = ((n * 4) << 16) | c_texX;
        *out++ = (4 << 16) | 64;
        for (uint32_t y = n * 4; y < n * 4 + 4; y++) {
            const uint32_t* line = reinterpret_cast<const uint32_t*>(zx::g_mem + zx::pixelAddress(y));
            for (uint32_t i = 0; i < 8; i++, out += 4) {
                const uint32_t v = *line++;
                out[0] = s_expand[v & 0xff];
                out[1] = s_expand[(v >> 8) & 0xff];
                out[2] = s_expand[(v >> 16) & 0xff];
                out[3] = s_expand[v >> 24];
            }
        }
    }
    s_all = false;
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
    for (uint32_t b = 0; b < 256; b++) {
        uint32_t w = 0;
        for (uint32_t k = 0; k < 8; k++) {
            if (b & (0x80 >> k)) w |= 1u << (k * 4);
        }
        s_expand[b] = w;
    }
    // 256 CLUTs: 0..127 are (ink, paper, bright) with entry 0 = paper, entry
    // 1 = ink; 128..255 the same with ink and paper swapped, for flash.
    alignas(4) static uint16_t cluts[256 * 16];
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
#ifdef ZX_INTERP
    zx::init(&s_cpu, zx::interpCore);
#else
    zx::init(&s_cpu, z80jit::run);
    z80jit::init(s_cpu);
    // Stores to the ROM do nothing.
    for (uint32_t page = 0; page < 0x40; page++) z80jit::setSlowPage(s_cpu, page, true);
#endif
    zx::loadTap(c_tap, c_tap_len);
    zxsound::start();

    s_lastHblank = COUNTERS[1].value;
    s_accum = 0;
    s_guestTarget = 0;
    ramsyscall_printf("Spectrum: loaded %u-byte tap, pc=%04x\n", c_tap_len, s_cpu.pc);
}

#ifdef ZX_STATS
static struct {
    uint32_t time, cpu, worst, sound, draw, guest, shown, lost;
} s_stats;
#endif

void SpectrumScene::frame() {
    // Pace the guest to 50 Hz off the hblank counter (15734 Hz): one Spectrum
    // frame is 314.68 hblanks. Run however many frames are due, at most two, so
    // a hitch never spirals.
    // One Spectrum frame is 15734 / 50 hblanks. Accumulate hblanks x 50 and take
    // one guest frame per 15734, which is exact 50 Hz with no 64-bit divide.
    const uint32_t now = COUNTERS[1].value;
#ifdef ZX_STATS
    s_stats.time += (uint16_t)(now - s_lastHblank);
#endif
    s_accum += (uint32_t)(uint16_t)(now - s_lastHblank) * 50;
    s_lastHblank = now;
    while (s_accum >= 15734) {
        s_accum -= 15734;
        s_guestTarget++;
    }
    if (s_guestTarget > zx::g_frame + 2) {
#ifdef ZX_STATS
        s_stats.lost += s_guestTarget - zx::g_frame - 2;
#endif
        s_guestTarget = zx::g_frame + 2;
    }

    // Pad: Kempston (right, left, down, up, fire) plus keys for the menu.
    using B = psyqo::AdvancedPad::Button;
    const auto p = psyqo::AdvancedPad::Pad::Pad1a;
    auto down = [&](B b) { return g_pad.isButtonPressed(p, b); };
    for (uint32_t r = 0; r < 8; r++) zx::g_keys[r] = 0x1f;
    zx::g_joystick = (down(B::Right) ? 1 : 0) | (down(B::Left) ? 2 : 0) | (down(B::Down) ? 4 : 0) |
                     (down(B::Up) ? 8 : 0) | (down(B::Cross) ? 16 : 0);
    // For Black Star, Start is 2: any key leaves the title, and 2 in the menu picks
    // the Kempston joystick and starts the game. Select is CAPS SHIFT and 0, which
    // ends a game. Row 3 is 1 to 5, row 4 is 0 to 6, row 0 bit 0 is CAPS SHIFT.
    if (down(B::Start)) zx::g_keys[3] &= ~0x02;
    if (down(B::Select)) zx::g_keys[0] &= ~0x01, zx::g_keys[4] &= ~0x01;

    uint32_t ran = 0;
    while (s_guestTarget > zx::g_frame && ran < 2) {
        // New code is interpreted until its turn to be translated comes.
        z80jit::allowTranslations(2);
#ifdef ZX_STATS
        const uint16_t t0 = COUNTERS[1].value;
        zx::runFrame();
        const uint16_t t1 = COUNTERS[1].value;
        zxsound::frame();
        const uint32_t cpu = (uint16_t)(t1 - t0);
        s_stats.cpu += cpu;
        if (cpu > s_stats.worst) s_stats.worst = cpu;
        s_stats.sound += (uint16_t)(COUNTERS[1].value - t1);
#else
        zx::runFrame();
        zxsound::frame();
#endif
        ran++;
    }

#ifdef ZX_STATS
    const uint16_t drawStart = COUNTERS[1].value;
#endif
    // Draw the frame just emulated.
    s_parity ^= 1;
    s_nodes = s_buf[s_parity];
    s_count = 0;

    buildTexture();
    buildBorder();
    drawBorder();
    command(0x01000000);  // flush the texture cache after the upload
    command(c_tpage);
    drawScreen((zx::g_frame & 16) != 0);

    for (uint32_t n = 0; n < 48; n++) {
        if (s_changed[n]) gpu().chain(s_uploads[s_parity][n]);
    }
    for (uint32_t i = 0; i < s_count; i++) gpu().chain(s_nodes[i]);

#ifdef ZX_STATS
    // In hblanks. Every five seconds or so.
    s_stats.draw += (uint16_t)(COUNTERS[1].value - drawStart);
    s_stats.guest += ran;
    s_stats.shown++;
    if (s_stats.time >= 5 * 15734) {
        const auto& j = z80jit::stats();
        ramsyscall_printf(
            "ZX frame %u: %u guest and %u shown frames in %u ms, lost %u; us per guest frame: cpu %u (worst %u), "
            "sound %u; us per picture %u; nodes %u dropped %u underruns %u; jit compiled %u flushes %u interp cycles %u, compiling %u ms, %u invalidations in %u ms\n",
            zx::g_frame, s_stats.guest, s_stats.shown, s_stats.time * 1000 / 15734, s_stats.lost,
            s_stats.cpu * 636 / 10 / s_stats.guest, s_stats.worst * 636 / 10, s_stats.sound * 636 / 10 / s_stats.guest,
            s_stats.draw * 636 / 10 / s_stats.shown, s_count, s_dropped, zxsound::g_underruns, j.compiled, j.flushes,
            j.interpCycles, j.compileTicks * 10 / 157, j.invalidations, j.killTicks * 10 / 157);
        s_stats = {};
    }
#endif
}

}  // namespace

int main() { return g_app.run(); }
