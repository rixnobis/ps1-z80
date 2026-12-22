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

// A Sega Master System on the PlayStation, one frame of it per 60 Hz frame. The
// VDP's 512 patterns are kept as a 4bpp texture, in up to four copies for the two
// flips, and the picture is drawn from them with rectangles: the background, the
// sprites, then the background tiles that go in front of the sprites. A register
// written in the middle of the picture splits it there.

#include <stdint.h>

#include "common/hardware/counters.h"
#include "common/syscalls/syscalls.h"
#include "game.h"
#include "psg.hh"
#include "psyqo/advancedpad.hh"
#include "psyqo/application.hh"
#include "psyqo/gpu.hh"
#include "psyqo/scene.hh"
#include "sms.hh"
#include "z80jit.hh"

namespace {

#define s_cpu (*(z80::State*)0x1f800000)

// Translating takes a few milliseconds a block. New code is interpreted until
// its turn comes, which keeps the frames even.
#ifndef SMS_TRANSLATIONS
#define SMS_TRANSLATIONS 2
#endif
constexpr uint32_t c_translations = SMS_TRANSLATIONS;

constexpr uint32_t c_top = 24;  // the 192 lines in the middle of 240

// VRAM: 32 patterns a row, 16 rows, one copy per texture page. Four CLUTs below:
// the two palettes as the background uses them, and again with colour 0 clear.
constexpr uint32_t c_texX = 512;
constexpr uint32_t c_clutX = 512;
constexpr uint32_t c_clutY = 256;
constexpr uint32_t c_clear = 2;

template <uint32_t N>
struct Node {
    uintptr_t head;
    uint32_t words[N];
    uint32_t count;
    size_t getActualFragmentSize() const { return count; }
};
// Rectangles, linked so that the whole list goes to the GPU's chain at once.
template <uint32_t N>
struct List {
    Node<12> nodes[N];
    uint32_t count;
};
constexpr uint32_t c_maxUploads = 512;
// What one frame sends is drawn while the next one is made. The background is
// kept for as long as it stays the same.
struct Chain {
    Node<35> cluts;
    Node<11> uploads[c_maxUploads];
    Node<1> flush;
    List<700> back;
    List<700> front;
    List<140> sprites;
    List<140> border;
    uint32_t version;
};
Chain s_chains[2];
Chain* s_chain;
uint32_t s_uploadCount, s_dropped;

// The list being made.
Node<12>* s_nodes;
uint32_t s_count, s_max;
uint32_t s_page;  // the texture page it has selected, or 4

template <uint32_t N>
void open(List<N>& l) {
    s_nodes = l.nodes;
    s_count = 0;
    s_max = N;
    s_page = 4;
}

template <uint32_t N>
void close(List<N>& l) {
    l.count = s_count;
    for (uint32_t i = 0; i + 1 < s_count; i++) {
        l.nodes[i].head = (l.nodes[i].count << 24) | (reinterpret_cast<uintptr_t>(&l.nodes[i + 1].head) & 0xffffff);
    }
}

template <uint32_t N>
void chain(psyqo::GPU& gpu, List<N>& l) {
    if (l.count) gpu.chain(&l.nodes[0], &l.nodes[l.count - 1]);
}

uint32_t* reserve(uint32_t words) {
    if (s_count == 0 || s_nodes[s_count - 1].count + words > 12) {
        if (s_count == s_max) {
            s_dropped++;
            return nullptr;
        }
        s_nodes[s_count++].count = 0;
    }
    auto& n = s_nodes[s_count - 1];
    uint32_t* const p = n.words + n.count;
    n.count += words;
    return p;
}

uint32_t bgr24(uint32_t cram) {
    return ((cram & 3) * 0x55) | (((cram >> 2) & 3) * 0x5500) | (((cram >> 4) & 3) * 0x550000);
}

void rectangle(int32_t x, int32_t y, uint32_t w, uint32_t h, uint32_t cram) {
    uint32_t* const p = reserve(3);
    if (!p) return;
    p[0] = 0x60000000 | bgr24(cram);
    p[1] = ((c_top + y) << 16) | (x & 0xffff);
    p[2] = (h << 16) | w;
}

// Which copies of a pattern are up to date, a bit each.
uint8_t s_have[512];
uint32_t s_spread[256], s_spreadFlipped[256];

// Sends a pattern to VRAM. The copies are x flip + 2 * y flip.
void upload(uint32_t pattern, uint32_t copy) {
    uint32_t* w = s_chain->uploads[s_uploadCount++].words;
    w[0] = 0xa0000000;
    w[1] = ((pattern >> 5) << 19) | (c_texX + copy * 64 + (pattern & 31) * 2);
    w[2] = (8 << 16) | 2;
    w += 3;
    const uint32_t* const t = (copy & 1) ? s_spreadFlipped : s_spread;
    const uint8_t* p = sms::g_vdp.vram + pattern * 32;
    int32_t step = 4;
    if (copy & 2) p += 28, step = -4;
    for (uint32_t i = 0; i < 8; i++, p += step) {
        *w++ = t[p[0]] | (t[p[1]] << 1) | (t[p[2]] << 2) | (t[p[3]] << 3);
    }
}

bool s_incomplete;  // there was no room for an upload
bool need(uint32_t pattern, uint32_t copy) {
    if ((s_have[pattern] >> copy) & 1) return true;
    if (s_uploadCount == c_maxUploads) {
        s_incomplete = true;
        return false;
    }
    s_have[pattern] |= 1 << copy;
    upload(pattern, copy);
    return true;
}

// Lines [v, v + h) of a pattern.
void tile(int32_t x, int32_t y, uint32_t pattern, uint32_t copy, uint32_t clut, uint32_t v, uint32_t h) {
    if (!need(pattern, copy)) return;
    if (s_page != copy) {
        uint32_t* const p = reserve(1);
        if (!p) return;
        *p = 0xe1000400 | (c_texX / 64 + copy);
        s_page = copy;
    }
    uint32_t* const p = reserve(4);
    if (!p) return;
    p[0] = 0x65808080;
    p[1] = ((c_top + y) << 16) | (x & 0xffff);
    p[2] = (((c_clutY + clut) << 6 | (c_clutX >> 4)) << 16) | (((pattern >> 5) * 8 + v) << 8) | ((pattern & 31) * 8);
    p[3] = (h << 16) | 8;
}

// Lines [from, to) of the background, or only of the tiles in front of the
// sprites. Those were seen the first time.
bool s_front;
void background(const sms::Span& s, uint32_t from, uint32_t to, bool front) {
    const sms::VDP& v = sms::g_vdp;
    const uint16_t* const names = reinterpret_cast<const uint16_t*>(v.vram + ((s.names & 0x0e) << 10));
    for (uint32_t y = from; y < to;) {
        // The two top rows can be kept from scrolling sideways, and the eight
        // columns on the right from scrolling up.
        const uint32_t scrollX = (s.mode & 0x40) && y < 16 ? 0 : s.scrollX;
        uint32_t sy = y + v.scrollY;
        while (sy >= 224) sy -= 224;
        uint32_t h = 8 - (sy & 7);
        if (h > to - y) h = to - y;
        if (y < 16 && h > 16 - y) h = 16 - y;
        const uint32_t columns = (s.mode & 0x80) ? 24 : 32;
        const uint32_t first = (32 - (scrollX >> 3)) & 31, fine = scrollX & 7;
        auto cell = [&](uint32_t e, int32_t x, uint32_t line, uint32_t ty, uint32_t height) {
            if (e & 0x1000) s_front = true;
            if (front && !(e & 0x1000)) return;
            tile(x, line, e & 0x1ff, (e >> 9) & 3, ((e >> 11) & 1) + (front ? c_clear : 0), ty, height);
        };
        const uint16_t* row = names + (sy >> 3) * 32;
        // The column that comes in on the left when scrolled by part of a tile.
        if (fine) cell(row[(first - 1) & 31], (int32_t)fine - 8, y, sy & 7, h);
        for (uint32_t c = 0; c < columns; c++) {
            cell(row[(first + c) & 31], c * 8 + fine, y, sy & 7, h);
        }
        for (uint32_t c = columns; c < 32; c++) {
            for (uint32_t ly = y; ly < y + h;) {
                uint32_t lh = 8 - (ly & 7);
                if (lh > y + h - ly) lh = y + h - ly;
                cell(names[(ly >> 3) * 32 + ((first + c) & 31)], c * 8 + fine, ly, ly & 7, lh);
                ly += lh;
            }
        }
        y += h;
    }
}

void sprites() {
    const sms::VDP& v = sms::g_vdp;
    const uint8_t* const table = v.vram + ((v.reg[5] & 0x7e) << 7);
    const uint32_t bank = (v.reg[6] & 4) << 6;
    const bool tall = v.reg[1] & 2;
    const uint32_t height = tall ? 16 : 8;
    const int32_t left = (v.reg[0] & 8) ? -8 : 0;
    // Eight to a line, the first ones in the table, and those go on top.
    uint8_t onLine[192] = {};
    struct Piece {
        int16_t x, y;
        uint16_t pattern;
        uint8_t v, h;
    };
    static Piece s_pieces[256];
    uint32_t n = 0;
    for (uint32_t i = 0; i < 64; i++) {
        if (table[i] == 0xd0) break;
        int32_t y = table[i] + 1;
        if (y > 0xf0) y -= 256;
        const int32_t x = table[128 + i * 2] + left;
        uint32_t pattern = table[129 + i * 2] | bank;
        if (tall) pattern &= ~1;
        int32_t from = -1;
        for (int32_t l = 0; l <= (int32_t)height; l++) {
            const int32_t line = y + l;
            const bool shown = l < (int32_t)height && line >= 0 && line < 192 && onLine[line]++ < 8;
            // A piece ends with its pattern too.
            if (from >= 0 && (!shown || l == 8)) {
                if (n < 256) {
                    s_pieces[n++] = {(int16_t)x, (int16_t)(y + from), (uint16_t)(pattern + (from >> 3)),
                                     (uint8_t)(from & 7), (uint8_t)(l - from)};
                }
                from = -1;
            }
            if (shown && from < 0) from = l;
        }
    }
    while (n--) {
        const Piece& p = s_pieces[n];
        tile(p.x, p.y, p.pattern, 0, 1 + c_clear, p.v, p.h);
    }
}

// Whether the background is still the one in the lists.
bool sameBackground(bool namesChanged) {
    static sms::Span s_last[sms::c_maxSpans];
    static uint32_t s_lastCount;
    static uint8_t s_lastScroll;
    bool same = !namesChanged && !s_incomplete && s_lastCount == sms::g_spanCount && s_lastScroll == sms::g_vdp.scrollY;
    for (uint32_t i = 0; i < sms::g_spanCount; i++) {
        const sms::Span &a = s_last[i], &b = sms::g_spans[i];
        same = same && a.line == b.line && a.mode == b.mode && a.control == b.control && a.names == b.names &&
               a.scrollX == b.scrollX;
        s_last[i] = b;
    }
    s_lastCount = sms::g_spanCount;
    s_lastScroll = sms::g_vdp.scrollY;
    s_incomplete = false;
    return same;
}

void draw() {
    sms::VDP& v = sms::g_vdp;
    static uint32_t s_version = 0;
    s_uploadCount = 0;
    bool namesChanged = false;
    for (uint32_t i = 0; i < 512; i += 4) {
        uint32_t& four = *reinterpret_cast<uint32_t*>(v.patternChanged + i);
        if (!four) continue;
        for (uint32_t k = i; k < i + 4; k++) {
            if (!v.patternChanged[k]) continue;
            for (uint32_t n = 0; n < sms::g_spanCount; n++) {
                const uint32_t base = (sms::g_spans[n].names & 0x0e) << 5;
                namesChanged = namesChanged || (k >= base && k < base + 56);
            }
            // The copies the lists may refer to are kept up to date.
            const uint32_t have = s_have[k];
            for (uint32_t c = 0; c < 4; c++) {
                if (!((have >> c) & 1)) continue;
                if (s_uploadCount < c_maxUploads) {
                    upload(k, c);
                } else {
                    s_have[k] &= ~(1 << c);
                    s_incomplete = true;
                }
            }
        }
        four = 0;
    }
    auto spans = [&](auto&& f) {
        for (uint32_t i = 0; i < sms::g_spanCount; i++) {
            f(sms::g_spans[i], sms::g_spans[i].line, i + 1 < sms::g_spanCount ? sms::g_spans[i + 1].line : 192);
        }
    };
    if (!sameBackground(namesChanged)) s_version++;
    if (s_chain->version != s_version) {
        s_chain->version = s_version;
        s_front = false;
        open(s_chain->back);
        spans([&](const sms::Span& s, uint32_t from, uint32_t to) {
            if (s.control & 0x40) background(s, from, to, false);
        });
        close(s_chain->back);
        open(s_chain->front);
        if (s_front) {
            spans([&](const sms::Span& s, uint32_t from, uint32_t to) {
                if (s.control & 0x40) background(s, from, to, true);
            });
        }
        close(s_chain->front);
    }
    open(s_chain->sprites);
    sprites();
    close(s_chain->sprites);
    // The border, over anything that stuck out, and what is blanked.
    open(s_chain->border);
    spans([&](const sms::Span& s, uint32_t from, uint32_t to) {
        const uint32_t backdrop = v.cram[16 + (s.backdrop & 15)];
        if (!(s.control & 0x40)) {
            rectangle(0, from, 256, to - from, backdrop);
        } else if (s.mode & 0x20) {
            rectangle(0, from, 8, to - from, backdrop);
        }
    });
    const uint32_t backdrop = v.cram[16 + (v.reg[7] & 15)];
    rectangle(0, -(int32_t)c_top, 256, c_top, backdrop);
    rectangle(0, 192, 256, 240 - 192 - c_top, backdrop);
    close(s_chain->border);
}

void send(psyqo::GPU& gpu) {
    sms::VDP& v = sms::g_vdp;
    if (v.cramChanged) {
        v.cramChanged = false;
        uint32_t* const w = s_chain->cluts.words;
        w[0] = 0xa0000000;
        w[1] = (c_clutY << 16) | c_clutX;
        w[2] = (4 << 16) | 16;
        uint16_t* p = reinterpret_cast<uint16_t*>(w + 3);
        for (uint32_t i = 0; i < 64; i++) {
            const uint32_t c = bgr24(v.cram[i & 31]);
            p[i] = 0x8000 | ((c >> 3) & 0x1f) | ((c >> 6) & 0x3e0) | ((c >> 9) & 0x7c00);
        }
        p[32] = p[48] = 0;
        gpu.chain(s_chain->cluts);
    }
    for (uint32_t i = 0; i < s_uploadCount; i++) gpu.chain(s_chain->uploads[i]);
    gpu.chain(s_chain->flush);
    chain(gpu, s_chain->back);
    chain(gpu, s_chain->sprites);
    chain(gpu, s_chain->front);
    chain(gpu, s_chain->border);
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

void SMSScene::start(StartReason) {
    for (uint32_t b = 0; b < 256; b++) {
        for (uint32_t k = 0; k < 8; k++) {
            if (!(b & (0x80 >> k))) continue;
            s_spread[b] |= 1u << (k * 4);
            s_spreadFlipped[b] |= 1u << (28 - k * 4);
        }
    }
    for (Chain& c : s_chains) {
        c.cluts.count = 35;
        for (auto& u : c.uploads) u.count = 11;
        c.flush.count = 1;
        c.flush.words[0] = 0x01000000;
    }
    z80::initTables();
    sms::init(&s_cpu, z80jit::run, c_rom, c_rom_len);
    z80jit::init(s_cpu);
    for (uint32_t page = 0; page < 256; page++) {
        if (page < 0xc0 || page >= 0xe0) z80jit::setSlowPage(s_cpu, page, true);
    }
    psg::start();
}

#ifdef SMS_STATS
struct {
    uint32_t cpu, worst, draw, time, frames, uploads, guest;
} s_stats;
#endif

void SMSScene::frame() {
    using B = psyqo::AdvancedPad::Button;
    auto down = [](B b) { return g_pad.isButtonPressed(psyqo::AdvancedPad::Pad::Pad1a, b); };
    uint32_t port = 0;
    if (down(B::Up)) port |= 1;
    if (down(B::Down)) port |= 2;
    if (down(B::Left)) port |= 4;
    if (down(B::Right)) port |= 8;
    if (down(B::Cross)) port |= 16;
    if (down(B::Circle)) port |= 32;
    sms::g_port1 = ~port;
    static bool s_start;
    if (down(B::Start) && !s_start) sms::pause();
    s_start = down(B::Start);

    // One frame of the guest per vertical blank. When a picture came late the next
    // one covers two, so the game itself does not slow down.
    static uint32_t s_vblanks = gpu().getFrameCount() - 1, s_due = 0;
    const uint32_t vblanks = gpu().getFrameCount();
    s_due += vblanks - s_vblanks;
    s_vblanks = vblanks;
    if (s_due > 4) s_due = 4;
    auto run = [&]() {
        uint32_t n = 0;
        for (; s_due && n < 2; n++, s_due--) {
            z80jit::allowTranslations(c_translations);
            sms::runFrame();
            psg::frame();
        }
        return n;
    };

    static uint32_t s_parity;
    s_chain = &s_chains[s_parity ^= 1];
#ifdef SMS_STATS
    const uint16_t t0 = COUNTERS[1].value;
    s_stats.guest += run();
    const uint16_t t1 = COUNTERS[1].value;
    draw();
    send(gpu());
    const uint16_t t2 = COUNTERS[1].value;
    static uint16_t s_last;
    const uint32_t cpu = (uint16_t)(t1 - t0);
    s_stats.cpu += cpu;
    if (cpu > s_stats.worst) s_stats.worst = cpu;
    s_stats.draw += (uint16_t)(t2 - t1);
    s_stats.time += (uint16_t)(t0 - s_last);
    s_last = t0;
    s_stats.uploads += s_uploadCount;
    if (++s_stats.frames == 300) {
        const auto& j = z80jit::stats();
        ramsyscall_printf(
            "SMS frame %u: 300 pictures and %u frames in %u ms; us per picture: cpu %u (worst %u), drawing %u; uploads %u, draws %u "
            "dropped %u spans %u; jit compiled %u flushes %u interp cycles %u, compiling %u ms, %u slow exits, %u "
            "invalidations in %u ms\n",
            sms::g_frame, s_stats.guest, s_stats.time * 100 / 1573, s_stats.cpu * 636 / 3000, s_stats.worst * 636 / 10,
            s_stats.draw * 636 / 3000, s_stats.uploads, s_chain->back.count, s_dropped, sms::g_spanCount, j.compiled, j.flushes,
            j.interpCycles, j.compileTicks * 10 / 157, j.exitsSlow, j.invalidations, j.killTicks * 10 / 157);
        s_stats = {};
    }
#else
    run();
    draw();
    send(gpu());
#endif
}

}  // namespace

int main() { return g_app.run(); }
