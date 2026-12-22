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

// A plain switch-dispatch Z80 interpreter with exact T-state totals. Undocumented
// opcodes and the undocumented flag bits 3 and 5 are implemented, except for the
// parts that depend on the internal WZ register (bits 3 and 5 after BIT n,(HL))
// and on which instruction last wrote F (bits 3 and 5 after SCF and CCF).

namespace z80 {

enum Flag : uint32_t { CF = 0x01, NF = 0x02, PF = 0x04, XF = 0x08, HF = 0x10, YF = 0x20, ZF = 0x40, SF = 0x80 };

// The recompiler addresses this struct from a single base register, and expects
// it at the start of the scratchpad on the PlayStation. The two page maps say
// which 256-byte pages need more than a plain store: map8 for a byte store to
// that page, map16 for a word store starting in it (so it also covers the next
// page).
enum PageBits : uint8_t { PAGE_CODE = 1, PAGE_SLOW = 2 };

struct State {
    uint32_t cycles;
    uint8_t* mem;
    uint16_t af, bc, de, hl, ix, iy, sp, pc;
    uint16_t af2, bc2, de2, hl2;
    uint8_t i, r, iff1, iff2, im, halted, eiShadow;
    uint8_t usesR;  // R has been used, so the recompiler has to count it
    // Recompiler interface.
    int32_t budget;
    uint32_t reason;
    uint32_t dirty;  // address + 1 of a store that hit translated code
    uint32_t dirtyLen;
    uint32_t saved[12];
    uint32_t limit;  // cycles at which the budget is over
    uint32_t savedIo[13];
    uint8_t map8[256];
    uint8_t map16[256];
    uint8_t szp[256];
};

// Halt means the CPU is stopped until an interrupt. The clock is left at the end
// of the HALT; skipHalt() advances it.
enum class Stop { Budget, Smc, Request, Halt };

extern uint8_t g_sz[256];    // S, Z and bits 3 and 5 of a result
extern uint8_t g_szp[256];   // the same plus even parity
extern uint8_t g_inc[256];   // flags of INC, by result, without C
extern uint8_t g_dec[256];   // flags of DEC, by result, without C
extern uint8_t g_codeBits[8192];  // one bit per guest byte covered by translated code
void initTables();

// The bus. read() is only used for data; opcode and operand fetches go straight
// to mem. write() and out() return true to end the run after the instruction. The
// cycles they get count the whole instruction, except for what repeating it adds.
// The registers in the state may be out of date, and are not theirs to change.
struct FlatBus {
    static inline uint32_t read(const uint8_t* mem, uint32_t a) { return mem[a]; }
    static inline bool write(uint8_t* mem, uint32_t a, uint32_t v) {
        mem[a] = v;
        return false;
    }
    static inline uint32_t in(State&, uint32_t, uint32_t) { return 0xff; }
    static inline bool out(State&, uint32_t, uint32_t, uint32_t) { return false; }
};

// Lets a halted CPU idle for at least the given number of T-states.
inline void skipHalt(State& st, uint32_t cycles) {
    const uint32_t n = (cycles + 3) >> 2;
    st.cycles += n << 2;
    st.r = (st.r & 0x80) | ((st.r + n) & 0x7f);
}

// Accepts a maskable interrupt if the CPU would. The data bus reads as 0xff.
inline bool interrupt(State& st) {
    if (!st.iff1 || st.eiShadow) return false;
    st.iff1 = st.iff2 = 0;
    st.halted = 0;
    st.sp -= 2;
    st.mem[st.sp] = st.pc & 0xff;
    st.mem[(st.sp + 1) & 0xffff] = st.pc >> 8;
    st.r = (st.r & 0x80) | ((st.r + 1) & 0x7f);
    if (st.im == 2) {
        const uint32_t v = (st.i << 8) | 0xff;
        st.pc = st.mem[v] | (st.mem[(v + 1) & 0xffff] << 8);
        st.cycles += 19;
    } else {
        st.pc = 0x38;
        st.cycles += 13;
    }
    return true;
}

// The non-maskable interrupt, which always gets through.
inline void nmi(State& st) {
    st.iff1 = 0;
    st.halted = 0;
    st.sp -= 2;
    st.mem[st.sp] = st.pc & 0xff;
    st.mem[(st.sp + 1) & 0xffff] = st.pc >> 8;
    st.r = (st.r & 0x80) | ((st.r + 1) & 0x7f);
    st.pc = 0x66;
    st.cycles += 11;
}

// BlockMode stops after a control transfer. Smc makes a store to translated code
// stop the run after the instruction, with dirty and dirtyLen set.
template <bool BlockMode, bool Smc, typename Bus>
__attribute__((noinline)) Stop run(State& st, uint32_t budget) {
    uint8_t* const mem = st.mem;
    uint32_t cyc = st.cycles;
    uint32_t limit = cyc + budget;
    uint32_t pc = st.pc, sp = st.sp;
    uint32_t a = st.af >> 8, f = st.af & 0xff;
    uint32_t bc = st.bc, de = st.de, hl = st.hl;
    uint32_t m1 = 0;
    uint32_t ea, v, t, op;
    bool smcHit = false, request = false;

    if (st.halted) return Stop::Halt;
    st.eiShadow = 0;

#define T(n) cyc += (n)
#define FETCH() ({ uint32_t v_ = mem[pc]; pc = (pc + 1) & 0xffff; v_; })
#define FETCH16() ({ uint32_t l_ = FETCH(); l_ | (FETCH() << 8); })
#define RD(addr) Bus::read(mem, (addr))
#define SMCCHK(addr)                                                    \
    if (Smc) {                                                          \
        if ((g_codeBits[(addr) >> 3] >> ((addr) & 7)) & 1) {            \
            if (!smcHit) { st.dirty = (addr) + 1; st.dirtyLen = 1; }    \
            else st.dirtyLen = 2;                                       \
            smcHit = true;                                              \
        }                                                               \
    }
#define WR(addr, val)                                                   \
    do {                                                                \
        const uint32_t wa_ = (addr);                                    \
        if (Bus::write(mem, wa_, (val))) request = true;                \
        SMCCHK(wa_);                                                    \
    } while (0)
// The low byte goes last so that a two-byte hit has dirty at its low address.
#define WR16(addr, val)                                                 \
    do {                                                                \
        const uint32_t w1_ = (addr), wv_ = (val);                       \
        WR(w1_, wv_ & 0xff);                                            \
        WR((w1_ + 1) & 0xffff, wv_ >> 8);                               \
    } while (0)
#define RD16(addr) ({ uint32_t r_ = (addr); RD(r_) | (RD((r_ + 1) & 0xffff) << 8); })
#define PUSH(val) do { uint32_t pv_ = (val); sp = (sp - 2) & 0xffff; WR16(sp, pv_); } while (0)
#define POP() ({ uint32_t r_ = RD16(sp); sp = (sp + 2) & 0xffff; r_; })
#define gB (bc >> 8)
#define gC (bc & 0xff)
#define gD (de >> 8)
#define gE (de & 0xff)
#define gH (hl >> 8)
#define gL (hl & 0xff)
#define sB(x) bc = (bc & 0xff) | ((x) << 8)
#define sC(x) bc = (bc & 0xff00) | (x)
#define sD(x) de = (de & 0xff) | ((x) << 8)
#define sE(x) de = (de & 0xff00) | (x)
#define sH(x) hl = (hl & 0xff) | ((x) << 8)
#define sL(x) hl = (hl & 0xff00) | (x)
#define sA(x) a = (x)
#define gA a

#define ADD_(x) { uint32_t y_ = (x), r_ = a + y_; f = g_sz[r_ & 0xff] | (r_ >> 8) | ((a ^ y_ ^ r_) & HF) | ((((a ^ r_) & (y_ ^ r_)) >> 5) & PF); a = r_ & 0xff; }
#define ADC_(x) { uint32_t y_ = (x), r_ = a + y_ + (f & 1); f = g_sz[r_ & 0xff] | (r_ >> 8) | ((a ^ y_ ^ r_) & HF) | ((((a ^ r_) & (y_ ^ r_)) >> 5) & PF); a = r_ & 0xff; }
#define SUB_(x) { uint32_t y_ = (x), r_ = a - y_; f = g_sz[r_ & 0xff] | ((r_ >> 8) & 1) | NF | ((a ^ y_ ^ r_) & HF) | ((((a ^ r_) & (a ^ y_)) >> 5) & PF); a = r_ & 0xff; }
#define SBC_(x) { uint32_t y_ = (x), r_ = a - y_ - (f & 1); f = g_sz[r_ & 0xff] | ((r_ >> 8) & 1) | NF | ((a ^ y_ ^ r_) & HF) | ((((a ^ r_) & (a ^ y_)) >> 5) & PF); a = r_ & 0xff; }
#define CP_(x) { uint32_t y_ = (x), r_ = a - y_; f = (g_sz[r_ & 0xff] & (SF | ZF)) | (y_ & (XF | YF)) | ((r_ >> 8) & 1) | NF | ((a ^ y_ ^ r_) & HF) | ((((a ^ r_) & (a ^ y_)) >> 5) & PF); }
#define AND_(x) { a &= (x); f = g_szp[a] | HF; }
#define XOR_(x) { a ^= (x); f = g_szp[a]; }
#define OR_(x) { a |= (x); f = g_szp[a]; }
#define INC_(x) ({ uint32_t r_ = ((x) + 1) & 0xff; f = (f & CF) | g_inc[r_]; r_; })
#define DEC_(x) ({ uint32_t r_ = ((x) - 1) & 0xff; f = (f & CF) | g_dec[r_]; r_; })
#define ADD16(d, s) { uint32_t s_ = (s), r_ = (d) + s_; f = (f & (SF | ZF | PF)) | ((((d) ^ s_ ^ r_) >> 8) & HF) | (r_ >> 16) | ((r_ >> 8) & (XF | YF)); (d) = r_ & 0xffff; }
#define ADC16(s) { uint32_t s_ = (s), r_ = hl + s_ + (f & 1); f = ((r_ >> 8) & (SF | XF | YF)) | ((r_ & 0xffff) ? 0 : ZF) | (((hl ^ s_ ^ r_) >> 8) & HF) | ((((hl ^ r_) & (s_ ^ r_)) >> 13) & PF) | (r_ >> 16); hl = r_ & 0xffff; }
#define SBC16(s) { uint32_t s_ = (s), r_ = hl - s_ - (f & 1); f = NF | ((r_ >> 8) & (SF | XF | YF)) | ((r_ & 0xffff) ? 0 : ZF) | (((hl ^ s_ ^ r_) >> 8) & HF) | ((((hl ^ r_) & (hl ^ s_)) >> 13) & PF) | ((r_ >> 16) & 1); hl = r_ & 0xffff; }
// Ends a block after a transfer of control.
#define XFER() if (BlockMode) goto done; else break
#define GETR(n) ({ uint32_t g_; switch (n) { case 0: g_ = gB; break; case 1: g_ = gC; break; case 2: g_ = gD; break; case 3: g_ = gE; break; case 4: g_ = gH; break; case 5: g_ = gL; break; default: g_ = a; break; } g_; })
#define SETR(n, x) { uint32_t s_ = (x); switch (n) { case 0: sB(s_); break; case 1: sC(s_); break; case 2: sD(s_); break; case 3: sE(s_); break; case 4: sH(s_); break; case 5: sL(s_); break; default: a = s_; break; } }

    while ((int32_t)(limit - cyc) > 0) {
        op = FETCH();
        m1++;
    again:
        switch (op) {
            case 0x00: T(4); break;
            case 0x01: bc = FETCH16(); T(10); break;
            case 0x11: de = FETCH16(); T(10); break;
            case 0x21: hl = FETCH16(); T(10); break;
            case 0x31: sp = FETCH16(); T(10); break;
            case 0x02: WR(bc, a); T(7); break;
            case 0x12: WR(de, a); T(7); break;
            case 0x0a: a = RD(bc); T(7); break;
            case 0x1a: a = RD(de); T(7); break;
            case 0x22: ea = FETCH16(); WR16(ea, hl); T(16); break;
            case 0x2a: ea = FETCH16(); hl = RD16(ea); T(16); break;
            case 0x32: ea = FETCH16(); WR(ea, a); T(13); break;
            case 0x3a: ea = FETCH16(); a = RD(ea); T(13); break;
            case 0x03: bc = (bc + 1) & 0xffff; T(6); break;
            case 0x13: de = (de + 1) & 0xffff; T(6); break;
            case 0x23: hl = (hl + 1) & 0xffff; T(6); break;
            case 0x33: sp = (sp + 1) & 0xffff; T(6); break;
            case 0x0b: bc = (bc - 1) & 0xffff; T(6); break;
            case 0x1b: de = (de - 1) & 0xffff; T(6); break;
            case 0x2b: hl = (hl - 1) & 0xffff; T(6); break;
            case 0x3b: sp = (sp - 1) & 0xffff; T(6); break;
#define INCDEC(base, R)                                             \
            case base: { uint32_t x_ = INC_(g##R); s##R(x_); } T(4); break;     \
            case base + 1: { uint32_t x_ = DEC_(g##R); s##R(x_); } T(4); break; \
            case base + 2: { uint32_t x_ = FETCH(); s##R(x_); } T(7); break;
            INCDEC(0x04, B) INCDEC(0x0c, C) INCDEC(0x14, D) INCDEC(0x1c, E)
            INCDEC(0x24, H) INCDEC(0x2c, L) INCDEC(0x3c, A)
            case 0x34: v = RD(hl); v = INC_(v); WR(hl, v); T(11); break;
            case 0x35: v = RD(hl); v = DEC_(v); WR(hl, v); T(11); break;
            case 0x36: v = FETCH(); WR(hl, v); T(10); break;
            case 0x07: a = ((a << 1) | (a >> 7)) & 0xff; f = (f & (SF | ZF | PF)) | (a & (XF | YF | CF)); T(4); break;
            case 0x0f: f = (f & (SF | ZF | PF)) | (a & CF); a = ((a >> 1) | (a << 7)) & 0xff; f |= a & (XF | YF); T(4); break;
            case 0x17: t = a >> 7; a = ((a << 1) | (f & 1)) & 0xff; f = (f & (SF | ZF | PF)) | (a & (XF | YF)) | t; T(4); break;
            case 0x1f: t = a & 1; a = (a >> 1) | ((f & 1) << 7); f = (f & (SF | ZF | PF)) | (a & (XF | YF)) | t; T(4); break;
            case 0x08: t = st.af2; st.af2 = (a << 8) | f; a = t >> 8; f = t & 0xff; T(4); break;
            case 0x09: ADD16(hl, bc); T(11); break;
            case 0x19: ADD16(hl, de); T(11); break;
            case 0x29: { uint32_t h_ = hl; ADD16(hl, h_); } T(11); break;
            case 0x39: ADD16(hl, sp); T(11); break;
            case 0x10: v = FETCH(); t = (gB - 1) & 0xff; sB(t); if (t) { pc = (pc + (int8_t)v) & 0xffff; T(13); } else { T(8); } XFER();
            case 0x18: v = FETCH(); pc = (pc + (int8_t)v) & 0xffff; T(12); XFER();
#define JR_(c) v = FETCH(); if (c) { pc = (pc + (int8_t)v) & 0xffff; T(12); } else { T(7); }
            case 0x20: JR_(!(f & ZF)) XFER();
            case 0x28: JR_(f & ZF) XFER();
            case 0x30: JR_(!(f & CF)) XFER();
            case 0x38: JR_(f & CF) XFER();
            case 0x27: {
                uint32_t corr = 0, c_ = f & CF, r_;
                if ((f & HF) || (a & 0xf) > 9) corr = 6;
                if (c_ || a > 0x99) { corr |= 0x60; c_ = CF; }
                r_ = ((f & NF) ? a - corr : a + corr) & 0xff;
                f = g_szp[r_] | c_ | (f & NF) | ((a ^ r_) & HF);
                a = r_;
                T(4);
                break;
            }
            case 0x2f: a ^= 0xff; f = (f & (SF | ZF | PF | CF)) | HF | NF | (a & (XF | YF)); T(4); break;
            case 0x37: f = (f & (SF | ZF | PF)) | CF | (a & (XF | YF)); T(4); break;
            case 0x3f: f = (f & (SF | ZF | PF)) | ((f & CF) ? HF : CF) | (a & (XF | YF)); T(4); break;
#define LDR(base, R)                                        \
            case base: s##R(gB); T(4); break;               \
            case base + 1: s##R(gC); T(4); break;           \
            case base + 2: s##R(gD); T(4); break;           \
            case base + 3: s##R(gE); T(4); break;           \
            case base + 4: s##R(gH); T(4); break;           \
            case base + 5: s##R(gL); T(4); break;           \
            case base + 6: v = RD(hl); s##R(v); T(7); break; \
            case base + 7: s##R(a); T(4); break;
            LDR(0x40, B) LDR(0x48, C) LDR(0x50, D) LDR(0x58, E) LDR(0x60, H) LDR(0x68, L) LDR(0x78, A)
            case 0x70: WR(hl, gB); T(7); break;
            case 0x71: WR(hl, gC); T(7); break;
            case 0x72: WR(hl, gD); T(7); break;
            case 0x73: WR(hl, gE); T(7); break;
            case 0x74: WR(hl, gH); T(7); break;
            case 0x75: WR(hl, gL); T(7); break;
            case 0x77: WR(hl, a); T(7); break;
            case 0x76:
                T(4);
                st.halted = 1;
                goto done;
#define ALU(base, OP)                               \
            case base: OP(gB); T(4); break;         \
            case base + 1: OP(gC); T(4); break;     \
            case base + 2: OP(gD); T(4); break;     \
            case base + 3: OP(gE); T(4); break;     \
            case base + 4: OP(gH); T(4); break;     \
            case base + 5: OP(gL); T(4); break;     \
            case base + 6: OP(RD(hl)); T(7); break; \
            case base + 7: OP(a); T(4); break;      \
            case base + 0x46: OP(FETCH()); T(7); break;
            ALU(0x80, ADD_) ALU(0x88, ADC_) ALU(0x90, SUB_) ALU(0x98, SBC_)
            ALU(0xa0, AND_) ALU(0xa8, XOR_) ALU(0xb0, OR_) ALU(0xb8, CP_)
#define CC(base, cond)                                                                          \
            case base: if (cond) { pc = POP(); T(11); } else { T(5); } XFER();                  \
            case base + 2: ea = FETCH16(); if (cond) pc = ea; T(10); XFER();                    \
            case base + 4: ea = FETCH16(); if (cond) { PUSH(pc); pc = ea; T(17); } else { T(10); } XFER();
            CC(0xc0, !(f & ZF)) CC(0xc8, f & ZF) CC(0xd0, !(f & CF)) CC(0xd8, f & CF)
            CC(0xe0, !(f & PF)) CC(0xe8, f & PF) CC(0xf0, !(f & SF)) CC(0xf8, f & SF)
            case 0xc9: pc = POP(); T(10); XFER();
            case 0xc3: pc = FETCH16(); T(10); XFER();
            case 0xcd: ea = FETCH16(); PUSH(pc); pc = ea; T(17); XFER();
            case 0xc7: case 0xcf: case 0xd7: case 0xdf: case 0xe7: case 0xef: case 0xf7: case 0xff:
                PUSH(pc); pc = op & 0x38; T(11); XFER();
            case 0xc1: bc = POP(); T(10); break;
            case 0xd1: de = POP(); T(10); break;
            case 0xe1: hl = POP(); T(10); break;
            case 0xf1: t = POP(); a = t >> 8; f = t & 0xff; T(10); break;
            case 0xc5: PUSH(bc); T(11); break;
            case 0xd5: PUSH(de); T(11); break;
            case 0xe5: PUSH(hl); T(11); break;
            case 0xf5: PUSH((a << 8) | f); T(11); break;
            case 0xd3: v = FETCH(); T(11); if (Bus::out(st, (a << 8) | v, a, cyc)) request = true; break;
            case 0xdb: v = FETCH(); T(11); a = Bus::in(st, (a << 8) | v, cyc); break;
            case 0xd9: t = st.bc2; st.bc2 = bc; bc = t; t = st.de2; st.de2 = de; de = t; t = st.hl2; st.hl2 = hl; hl = t; T(4); break;
            case 0xeb: t = de; de = hl; hl = t; T(4); break;
            case 0xe3: t = RD16(sp); WR16(sp, hl); hl = t; T(19); break;
            case 0xe9: pc = hl; T(4); XFER();
            case 0xf9: sp = hl; T(6); break;
            case 0xf3: st.iff1 = st.iff2 = 0; T(4); break;
            case 0xfb:
                st.iff1 = st.iff2 = 1;
                T(4);
                // One more instruction runs before an interrupt is accepted. If
                // the budget ends here, eiShadow tells interrupt() so.
                if ((int32_t)(limit - cyc) <= 0) st.eiShadow = 1;
                break;

            case 0xcb: {
                op = FETCH();
                m1++;
                const uint32_t n = op & 7;
                if (n == 6) {
                    v = RD(hl);
                    if ((op & 0xc0) == 0x40) T(12); else T(15);
                } else {
                    v = GETR(n);
                    T(8);
                }
                switch (op >> 6) {
                    case 0:
#define SHIFTS(v)                                                                   \
                        switch ((op >> 3) & 7) {                                    \
                            case 0: t = v >> 7; v = ((v << 1) | t) & 0xff; break;   \
                            case 1: t = v & 1; v = (v >> 1) | (t << 7); break;      \
                            case 2: t = v >> 7; v = ((v << 1) | (f & 1)) & 0xff; break; \
                            case 3: t = v & 1; v = (v >> 1) | ((f & 1) << 7); break; \
                            case 4: t = v >> 7; v = (v << 1) & 0xff; break;         \
                            case 5: t = v & 1; v = (v >> 1) | (v & 0x80); break;    \
                            case 6: t = v >> 7; v = ((v << 1) | 1) & 0xff; break;   \
                            default: t = v & 1; v = v >> 1; break;                  \
                        }                                                           \
                        f = g_szp[v] | t;
                        SHIFTS(v)
                        break;
                    case 1:
                        t = v & (1u << ((op >> 3) & 7));
                        f = (f & CF) | HF | (v & (XF | YF)) | (t ? (t & SF) : (ZF | PF));
                        goto noWriteBack;
                    case 2: v &= ~(1u << ((op >> 3) & 7)); break;
                    default: v |= 1u << ((op >> 3) & 7); break;
                }
                if (n == 6) {
                    WR(hl, v);
                } else {
                    SETR(n, v);
                }
            noWriteBack:
                break;
            }

            case 0xed: {
                op = FETCH();
                m1++;
                switch (op) {
                    case 0x40: case 0x48: case 0x50: case 0x58: case 0x60: case 0x68: case 0x70: case 0x78:
                        T(12);
                        v = Bus::in(st, bc, cyc);
                        f = (f & CF) | g_szp[v];
                        if (op != 0x70) SETR((op >> 3) & 7, v);
                        break;
                    case 0x41: case 0x49: case 0x51: case 0x59: case 0x61: case 0x69: case 0x71: case 0x79:
                        T(12);
                        v = op == 0x71 ? 0 : GETR((op >> 3) & 7);
                        if (Bus::out(st, bc, v, cyc)) request = true;
                        break;
                    case 0x42: SBC16(bc); T(15); break;
                    case 0x52: SBC16(de); T(15); break;
                    case 0x62: SBC16(hl); T(15); break;
                    case 0x72: SBC16(sp); T(15); break;
                    case 0x4a: ADC16(bc); T(15); break;
                    case 0x5a: ADC16(de); T(15); break;
                    case 0x6a: ADC16(hl); T(15); break;
                    case 0x7a: ADC16(sp); T(15); break;
                    case 0x43: ea = FETCH16(); WR16(ea, bc); T(20); break;
                    case 0x53: ea = FETCH16(); WR16(ea, de); T(20); break;
                    case 0x63: ea = FETCH16(); WR16(ea, hl); T(20); break;
                    case 0x73: ea = FETCH16(); WR16(ea, sp); T(20); break;
                    case 0x4b: ea = FETCH16(); bc = RD16(ea); T(20); break;
                    case 0x5b: ea = FETCH16(); de = RD16(ea); T(20); break;
                    case 0x6b: ea = FETCH16(); hl = RD16(ea); T(20); break;
                    case 0x7b: ea = FETCH16(); sp = RD16(ea); T(20); break;
                    case 0x44: case 0x4c: case 0x54: case 0x5c: case 0x64: case 0x6c: case 0x74: case 0x7c:
                        v = a; a = 0; SUB_(v); T(8); break;
                    case 0x45: case 0x4d: case 0x55: case 0x5d: case 0x65: case 0x6d: case 0x75: case 0x7d:
                        pc = POP(); st.iff1 = st.iff2; T(14);
                        // An interrupt may be waiting for this.
                        request = true;
                        XFER();
                    case 0x46: case 0x4e: case 0x66: case 0x6e: st.im = 0; T(8); break;
                    case 0x56: case 0x76: st.im = 1; T(8); break;
                    case 0x5e: case 0x7e: st.im = 2; T(8); break;
                    case 0x47: st.i = a; T(9); break;
                    case 0x4f: st.r = a; m1 = 0; st.usesR = 1; T(9); break;
                    case 0x57: a = st.i; f = (f & CF) | g_sz[a] | (st.iff2 ? PF : 0); T(9); break;
                    case 0x5f: a = (st.r & 0x80) | ((st.r + m1) & 0x7f); st.usesR = 1; f = (f & CF) | g_sz[a] | (st.iff2 ? PF : 0); T(9); break;
                    case 0x67:
                        v = RD(hl);
                        WR(hl, ((a << 4) | (v >> 4)) & 0xff);
                        a = (a & 0xf0) | (v & 0xf);
                        f = (f & CF) | g_szp[a];
                        T(18);
                        break;
                    case 0x6f:
                        v = RD(hl);
                        WR(hl, ((v << 4) | (a & 0xf)) & 0xff);
                        a = (a & 0xf0) | (v >> 4);
                        f = (f & CF) | g_szp[a];
                        T(18);
                        break;
                    case 0xa0: case 0xa8: case 0xb0: case 0xb8:
                        v = RD(hl);
                        WR(de, v);
                        t = (op & 8) ? 0xffff : 1;
                        hl = (hl + t) & 0xffff;
                        de = (de + t) & 0xffff;
                        bc = (bc - 1) & 0xffff;
                        v += a;
                        f = (f & (SF | ZF | CF)) | (v & XF) | ((v << 4) & YF) | (bc ? PF : 0);
                        T(16);
                        if ((op & 0x10) && bc) { pc = (pc - 2) & 0xffff; T(5); XFER(); }
                        break;
                    case 0xa1: case 0xa9: case 0xb1: case 0xb9: {
                        v = RD(hl);
                        const uint32_t r_ = (a - v) & 0xff;
                        t = (op & 8) ? 0xffff : 1;
                        hl = (hl + t) & 0xffff;
                        bc = (bc - 1) & 0xffff;
                        const uint32_t h_ = (a ^ v ^ r_) & HF;
                        const uint32_t n_ = r_ - (h_ >> 4);
                        f = (f & CF) | NF | (g_sz[r_] & (SF | ZF)) | h_ | (n_ & XF) | ((n_ << 4) & YF) | (bc ? PF : 0);
                        T(16);
                        if ((op & 0x10) && bc && r_) { pc = (pc - 2) & 0xffff; T(5); XFER(); }
                        break;
                    }
                    case 0xa2: case 0xaa: case 0xb2: case 0xba:
                    case 0xa3: case 0xab: case 0xb3: case 0xbb: {
                        uint32_t k;
                        const uint32_t b_ = (gB - 1) & 0xff;
                        T(16);
                        t = (op & 8) ? 0xffff : 1;
                        if (op & 1) {
                            sB(b_);
                            v = RD(hl);
                            if (Bus::out(st, bc, v, cyc)) request = true;
                            hl = (hl + t) & 0xffff;
                            k = v + gL;
                        } else {
                            v = Bus::in(st, bc, cyc);
                            sB(b_);
                            WR(hl, v);
                            hl = (hl + t) & 0xffff;
                            k = v + ((gC + t) & 0xff);
                        }
                        f = g_sz[b_] | ((v >> 6) & NF) | (k > 0xff ? (HF | CF) : 0) | (g_szp[(k & 7) ^ b_] & PF);
                        if ((op & 0x10) && b_) { pc = (pc - 2) & 0xffff; T(5); XFER(); }
                        break;
                    }
                    default: T(8); break;
                }
                break;
            }

            case 0xdd:
            case 0xfd: {
                uint16_t* const xp = op == 0xdd ? &st.ix : &st.iy;
                uint32_t x = *xp;
                op = FETCH();
                m1++;
                switch (op) {
#define DISP() ((x + (int8_t)FETCH()) & 0xffff)
                    case 0x21: *xp = FETCH16(); T(14); break;
                    case 0x22: ea = FETCH16(); WR16(ea, x); T(20); break;
                    case 0x2a: ea = FETCH16(); *xp = RD16(ea); T(20); break;
                    case 0x23: *xp = x + 1; T(10); break;
                    case 0x2b: *xp = x - 1; T(10); break;
                    case 0x24: v = INC_(x >> 8); *xp = (x & 0xff) | (v << 8); T(8); break;
                    case 0x25: v = DEC_(x >> 8); *xp = (x & 0xff) | (v << 8); T(8); break;
                    case 0x26: v = FETCH(); *xp = (x & 0xff) | (v << 8); T(11); break;
                    case 0x2c: v = INC_(x & 0xff); *xp = (x & 0xff00) | v; T(8); break;
                    case 0x2d: v = DEC_(x & 0xff); *xp = (x & 0xff00) | v; T(8); break;
                    case 0x2e: v = FETCH(); *xp = (x & 0xff00) | v; T(11); break;
                    case 0x09: ADD16(x, bc); *xp = x; T(15); break;
                    case 0x19: ADD16(x, de); *xp = x; T(15); break;
                    case 0x29: { uint32_t h_ = x; ADD16(x, h_); } *xp = x; T(15); break;
                    case 0x39: ADD16(x, sp); *xp = x; T(15); break;
                    case 0x34: ea = DISP(); v = RD(ea); v = INC_(v); WR(ea, v); T(23); break;
                    case 0x35: ea = DISP(); v = RD(ea); v = DEC_(v); WR(ea, v); T(23); break;
                    case 0x36: ea = DISP(); v = FETCH(); WR(ea, v); T(19); break;
                    case 0x46: case 0x4e: case 0x56: case 0x5e: case 0x66: case 0x6e: case 0x7e:
                        ea = DISP(); v = RD(ea); SETR((op >> 3) & 7, v); T(19); break;
                    case 0x70: case 0x71: case 0x72: case 0x73: case 0x74: case 0x75: case 0x77:
                        ea = DISP(); v = GETR(op & 7); WR(ea, v); T(19); break;
#define XR(n) ((n) == 4 ? x >> 8 : (n) == 5 ? x & 0xff : GETR(n))
                    case 0x44: case 0x45: case 0x4c: case 0x4d: case 0x54: case 0x55: case 0x5c: case 0x5d:
                    case 0x7c: case 0x7d:
                        v = (op & 1) ? x & 0xff : x >> 8; SETR((op >> 3) & 7, v); T(8); break;
                    case 0x60: case 0x61: case 0x62: case 0x63: case 0x64: case 0x65: case 0x67:
                        v = XR(op & 7); *xp = (x & 0xff) | (v << 8); T(8); break;
                    case 0x68: case 0x69: case 0x6a: case 0x6b: case 0x6c: case 0x6d: case 0x6f:
                        v = XR(op & 7); *xp = (x & 0xff00) | v; T(8); break;
                    case 0x84: case 0x85: case 0x8c: case 0x8d: case 0x94: case 0x95: case 0x9c: case 0x9d:
                    case 0xa4: case 0xa5: case 0xac: case 0xad: case 0xb4: case 0xb5: case 0xbc: case 0xbd:
                        v = (op & 1) ? x & 0xff : x >> 8;
                        T(8);
                        goto alu;
                    case 0x86: case 0x8e: case 0x96: case 0x9e: case 0xa6: case 0xae: case 0xb6: case 0xbe:
                        ea = DISP();
                        v = RD(ea);
                        T(19);
                    alu:
                        switch ((op >> 3) & 7) {
                            case 0: ADD_(v); break;
                            case 1: ADC_(v); break;
                            case 2: SUB_(v); break;
                            case 3: SBC_(v); break;
                            case 4: AND_(v); break;
                            case 5: XOR_(v); break;
                            case 6: OR_(v); break;
                            default: CP_(v); break;
                        }
                        break;
                    case 0xe1: *xp = POP(); T(14); break;
                    case 0xe5: PUSH(x); T(15); break;
                    case 0xe3: t = RD16(sp); WR16(sp, x); *xp = t; T(23); break;
                    case 0xe9: pc = x; T(8); XFER();
                    case 0xf9: sp = x; T(10); break;
                    case 0xcb: {
                        ea = DISP();
                        op = FETCH();
                        v = RD(ea);
                        T(23);
                        switch (op >> 6) {
                            case 0: SHIFTS(v) break;
                            case 1:
                                t = v & (1u << ((op >> 3) & 7));
                                f = (f & CF) | HF | ((ea >> 8) & (XF | YF)) | (t ? (t & SF) : (ZF | PF));
                                T(-3);
                                goto noWriteBackX;
                            case 2: v &= ~(1u << ((op >> 3) & 7)); break;
                            default: v |= 1u << ((op >> 3) & 7); break;
                        }
                        WR(ea, v);
                        if ((op & 7) != 6) SETR(op & 7, v);
                    noWriteBackX:
                        break;
                    }
                    default:
                        // The prefix has no effect on the rest: 4 T-states.
                        T(4);
                        goto again;
                }
                break;
            }
        }
        if (Smc && smcHit) break;
        if (request) break;
    }
done:
    st.cycles = cyc;
    st.pc = pc;
    st.sp = sp;
    st.af = (a << 8) | f;
    st.bc = bc;
    st.de = de;
    st.hl = hl;
    st.r = (st.r & 0x80) | ((st.r + m1) & 0x7f);
    if (Smc && smcHit) return Stop::Smc;
    if (st.halted) return Stop::Halt;
    return request ? Stop::Request : Stop::Budget;
}

#undef T
#undef FETCH
#undef FETCH16
#undef RD
#undef SMCCHK
#undef WR
#undef WR16
#undef RD16
#undef PUSH
#undef POP
#undef XFER

}  // namespace z80
