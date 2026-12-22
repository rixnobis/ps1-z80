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

#include "z80jit.hh"

#ifdef Z80JIT_DUMP
#include <stdio.h>
#endif
#include <stddef.h>
#include <stdint.h>

#include "common/util/encoder.hh"

// A machine that wraps this file defines Z80JIT_BUS_HEADER and Z80JIT_BUS first.
#ifdef Z80JIT_BUS_HEADER
#include Z80JIT_BUS_HEADER
typedef Z80JIT_BUS JBus;
#else
typedef z80::FlatBus JBus;
#endif

#ifndef Z80JIT_ARENA_WORDS
#define Z80JIT_ARENA_WORDS (128 * 1024)
#endif

#ifdef Z80JIT_HOST
// Tests run the generated code in a small MIPS interpreter.
extern "C" void flushCache();
void hostEnter(uint32_t entry, uint32_t a0, uint32_t a1);
#else
extern "C" void flushCache();
#endif

#ifdef Z80JIT_HOST
bool z80jit::g_noChain;
uint32_t z80jit::g_busCall[2];
#endif

using namespace z80;

namespace {

enum HostReg {
    ZERO = 0, AT = 1, V0 = 2, V1 = 3, A0 = 4, A1 = 5, A2 = 6, A3 = 7,
    T0 = 8, T1 = 9, T2 = 10, T3 = 11, T4 = 12, T5 = 13, T6 = 14, T7 = 15,
    S0 = 16, S1 = 17, S2 = 18, S3 = 19, S4 = 20, S5 = 21, S6 = 22, S7 = 23,
    T8 = 24, T9 = 25, SP = 29, FP = 30, RA = 31,
};
// AT, V0, T0, T1 and T2 are scratch.
constexpr int rCYC = V1;  // T-states left in the budget
constexpr int rST = A1;   // State*
constexpr int rMEM = A2;  // guest memory + 0x8000, so any constant address is an offset
constexpr int rX = A3;    // copy of IX or IY, see Translator::xCache
constexpr int rCY = A0;   // C as 0 or 1, when carry is C_REG
constexpr int rF = T3;    // F
constexpr int rRES = T4;  // unmasked result of the last 8-bit add or subtract
constexpr int rFX = T5;   // a ^ operand of it
constexpr int rFY = T6;   // the operand
constexpr int rNR = T7;   // last logic result, when no guest register holds it
constexpr int rA = S0;
constexpr int rSP = FP;
constexpr int rR = RA;    // R, only counted once the guest uses it

enum ExitReason : uint32_t { EXIT_CHAIN, EXIT_BUDGET, EXIT_SLOW, EXIT_REPEAT, EXIT_REQUEST };

constexpr uint32_t c_threshold = 2;
constexpr uint32_t c_thresholdCovered = 16;
constexpr uint8_t c_noTranslate = 0xff;
#ifdef Z80JIT_MAXINSNS
constexpr int c_maxInsns = Z80JIT_MAXINSNS;
#else
constexpr int c_maxInsns = 48;
#endif
constexpr uint32_t c_maxCycles = 400;
constexpr uint32_t c_maxBlocks = 4096;
constexpr uint32_t c_maxRanges = 12288;
constexpr uint32_t c_maxLinks = 16384;

uint32_t s_arena[Z80JIT_ARENA_WORDS] __attribute__((aligned(16)));
uint32_t s_arenaBase, s_arenaUsed;
uint32_t* s_table[65536];
uint8_t s_hot[65536];
uint32_t s_allowed = 0xffffffff;
uint8_t s_written[8192];   // translated bytes written once
uint8_t s_poisoned[8192];  // and more than once
bool s_countR;

uint32_t s_enter;
uint32_t* s_exitCommon;
uint32_t* s_chain;      // V0 = guest pc: through the table
uint32_t* s_miss;       // what empty table entries point to
uint32_t* s_in;         // T0 = port, T2 = budget left. Returns V0
uint32_t* s_out;        // and T1 = value
bool s_request;         // from repeat()

struct Block {
    uint16_t start;
    bool dead;
    uint32_t* code;
};
Block s_blocks[c_maxBlocks];
uint32_t s_numBlocks;

// Guest bytes a block depends on: what it translates, and what it looked at to
// find which flags its exits need.
struct Range {
    uint16_t lo;
    uint16_t len;
    uint16_t block;
};
Range s_ranges[c_maxRanges];
uint32_t s_numRanges;

// Jumps in translated code to a guest pc, by hash of the pc.
struct Link {
    uint16_t target;
    uint16_t next;  // index + 1
    uint32_t* site;
};
Link s_links[c_maxLinks];
uint32_t s_numLinks;
uint16_t s_linkHash[1024];

uint16_t s_daa[2048];  // by A, C, N and H

z80jit::Stats s_stats;

inline bool testBit(const uint8_t* bits, uint32_t a) { return (bits[a >> 3] >> (a & 7)) & 1; }
inline void setBit(uint8_t* bits, uint32_t a) { bits[a >> 3] |= 1u << (a & 7); }

// --------------------------------------------------------------------------
// Decoding.

// clang-format off
const uint8_t c_t[256] = {
    4,10,7,6,4,4,7,4, 4,11,7,6,4,4,7,4,       8,10,7,6,4,4,7,4, 12,11,7,6,4,4,7,4,
    7,10,16,6,4,4,7,4, 7,11,16,6,4,4,7,4,     7,10,13,6,11,11,10,4, 7,11,13,6,4,4,7,4,
    4,4,4,4,4,4,7,4, 4,4,4,4,4,4,7,4,         4,4,4,4,4,4,7,4, 4,4,4,4,4,4,7,4,
    4,4,4,4,4,4,7,4, 4,4,4,4,4,4,7,4,         7,7,7,7,7,7,4,7, 4,4,4,4,4,4,7,4,
    4,4,4,4,4,4,7,4, 4,4,4,4,4,4,7,4,         4,4,4,4,4,4,7,4, 4,4,4,4,4,4,7,4,
    4,4,4,4,4,4,7,4, 4,4,4,4,4,4,7,4,         4,4,4,4,4,4,7,4, 4,4,4,4,4,4,7,4,
    5,10,10,10,10,11,7,11, 5,10,10,0,10,17,7,11,  5,10,10,11,10,11,7,11, 5,4,10,11,10,0,7,11,
    5,10,10,19,10,11,7,11, 5,4,10,4,10,0,7,11,    5,10,10,4,10,11,7,11, 5,6,10,4,10,0,7,11,
};
// clang-format on

enum Kind : uint8_t {
    K_NONE,  // the interpreter has to run it
    K_NOP,
    K_LD8,      // a = dst, b = src operand codes
    K_LD16I,    // pair a = imm
    K_LDMI,     // ld (pair a),a
    K_LDIM,     // ld a,(pair a)
    K_LD16M,    // pair a = (imm)
    K_ST16M,    // (imm) = pair a
    K_LDAM,     // ld a,(imm)
    K_STAM,     // ld (imm),a
    K_INC16, K_DEC16, K_ADD16,
    K_ADC16, K_SBC16,
    K_INC8, K_DEC8,
    K_ROTA,     // a = 0..3
    K_DAA, K_CPL, K_SCF, K_CCF, K_NEG,
    K_EXAF, K_EXX, K_EXDEHL, K_EXSP,
    K_ALU,      // a = operation, b = src
    K_PUSH, K_POP,
    K_LDSP,     // ld sp,hl
    K_DI,
    K_ROT, K_BIT, K_RES, K_SET,  // a = operation or bit, b = operand
    K_LDI, K_LDD,
    K_IN, K_OUT,  // a = operand, 6 for none, b = 1 for port BC
    K_REPEAT,   // LDIR and the like, done in one go by the dispatcher
    K_JP, K_JPCC, K_JR, K_JRCC, K_DJNZ, K_CALL, K_CALLCC, K_RET, K_RETCC, K_RST, K_JPHL,
};

// Operand codes: 0-5 and 7 are B C D E H L A, 6 is memory at (HL) or (IX+d), 8
// is the immediate, 9 and 10 the halves of IX or IY.
enum { O_H = 4, O_L = 5, O_M = 6, O_A = 7, O_IMM = 8, O_XH = 9, O_XL = 10 };
// Pair codes.
enum { P_BC, P_DE, P_HL, P_SP, P_AF, P_X };

struct Insn {
    uint16_t pc, imm, next;
    uint8_t len;
    Kind kind;
    uint8_t a, b;
    uint8_t x;     // 0, or 1 for IX and 2 for IY
    uint8_t t;     // T-states, not taken
    uint8_t m1;
    uint8_t immLen;
    bool dyn;      // the immediate has to be read at run time
    int8_t d;
};

// Returns the instruction at pc. Bytes the guest keeps rewriting make it K_NONE,
// unless they are an immediate that can be read at run time.
Insn decode(const uint8_t* mem, uint32_t pc) {
    Insn in = {};
    in.pc = pc;
    uint32_t p = pc;
    auto byte = [&]() -> uint32_t {
        const uint32_t v = mem[p & 0xffff];
        p++;
        return v;
    };
    uint32_t op = byte();
    in.t = c_t[op];
    in.m1 = 1;
    if (op == 0xdd || op == 0xfd) {
        in.x = op == 0xdd ? 1 : 2;
        op = byte();
        in.t = c_t[op] + 4;
        in.m1 = 2;
    }
    const uint32_t y = (op >> 3) & 7, z = op & 7, q = (op >> 4) & 3;
    auto reg = [&](uint32_t r) -> uint8_t { return in.x && (r == O_H || r == O_L) ? r + 5 : r; };
    const uint8_t hlx = in.x ? P_X : P_HL;
    bool usesX = false;  // the prefix means something
    auto disp = [&]() {
        if (in.x) {
            in.d = (int8_t)byte();
            usesX = true;
        }
    };
    auto imm8 = [&]() {
        in.imm = byte();
        in.immLen = 1;
    };
    auto imm16 = [&]() {
        in.imm = byte();
        in.imm |= byte() << 8;
        in.immLen = 2;
    };
    switch (op >> 6) {
        case 0:
            switch (z) {
                case 0:
                    if (y == 0) in.kind = K_NOP;
                    else if (y == 1) in.kind = K_EXAF;
                    else {
                        in.kind = y == 2 ? K_DJNZ : y == 3 ? K_JR : K_JRCC;
                        in.a = y & 3;
                        const int8_t e = (int8_t)byte();
                        in.imm = p + e;
                    }
                    break;
                case 1:
                    in.a = q == 2 ? hlx : q;
                    if (op & 8) {
                        in.kind = K_ADD16;
                        usesX = true;
                    } else {
                        in.kind = K_LD16I;
                        usesX = q == 2;
                        imm16();
                    }
                    break;
                case 2:
                    in.a = q;
                    if (q < 2) in.kind = (op & 8) ? K_LDIM : K_LDMI;
                    else if (q == 2) {
                        in.kind = (op & 8) ? K_LD16M : K_ST16M;
                        in.a = hlx;
                        usesX = true;
                        imm16();
                    } else {
                        in.kind = (op & 8) ? K_LDAM : K_STAM;
                        imm16();
                    }
                    break;
                case 3:
                    in.kind = (op & 8) ? K_DEC16 : K_INC16;
                    in.a = q == 2 ? hlx : q;
                    usesX = q == 2;
                    break;
                case 4:
                case 5:
                    in.kind = z == 4 ? K_INC8 : K_DEC8;
                    in.a = reg(y);
                    usesX = in.a > O_IMM;
                    if (y == O_M && in.x) {
                        disp();
                        in.t += 8;
                    }
                    break;
                case 6:
                    in.kind = K_LD8;
                    in.a = reg(y);
                    in.b = O_IMM;
                    usesX = in.a > O_IMM;
                    if (y == O_M && in.x) {
                        disp();
                        in.t += 5;
                    }
                    imm8();
                    break;
                case 7: {
                    static const Kind k[8] = {K_ROTA, K_ROTA, K_ROTA, K_ROTA, K_DAA, K_CPL, K_SCF, K_CCF};
                    in.kind = k[y];
                    in.a = y;
                    break;
                }
            }
            break;
        case 1:
            if (op == 0x76) break;
            in.kind = K_LD8;
            if (y == O_M || z == O_M) {
                in.a = y;
                in.b = z;
                if (in.x) {
                    disp();
                    in.t += 8;
                }
            } else {
                in.a = reg(y);
                in.b = reg(z);
                usesX = in.a > O_IMM || in.b > O_IMM;
            }
            break;
        case 2:
            in.kind = K_ALU;
            in.a = y;
            in.b = reg(z);
            usesX = in.b > O_IMM;
            if (z == O_M && in.x) {
                disp();
                in.t += 8;
            }
            break;
        case 3:
            switch (z) {
                case 0:
                    in.kind = K_RETCC;
                    in.a = y;
                    break;
                case 1:
                    if (op == 0xc9) in.kind = K_RET;
                    else if (op == 0xd9) in.kind = K_EXX;
                    else if (op == 0xe9) {
                        in.kind = K_JPHL;
                        in.a = hlx;
                        usesX = true;
                    } else if (op == 0xf9) {
                        in.kind = K_LDSP;
                        in.a = hlx;
                        usesX = true;
                    } else {
                        in.kind = K_POP;
                        in.a = q == 3 ? P_AF : q == 2 ? hlx : q;
                        usesX = q == 2;
                    }
                    break;
                case 2:
                    in.kind = K_JPCC;
                    in.a = y;
                    imm16();
                    break;
                case 3:
                    if (op == 0xc3) {
                        in.kind = K_JP;
                        imm16();
                    } else if (op == 0xe3) {
                        in.kind = K_EXSP;
                        in.a = hlx;
                        usesX = true;
                    } else if (op == 0xd3 || op == 0xdb) {
                        in.kind = op == 0xd3 ? K_OUT : K_IN;
                        in.a = O_A;
                        imm8();
                    } else if (op == 0xeb) {
                        in.kind = K_EXDEHL;
                    } else if (op == 0xf3) {
                        in.kind = K_DI;
                    } else if (op == 0xcb) {
                        if (in.x) {
                            disp();
                            op = byte();
                            in.t = (op >> 6) == 1 ? 20 : 23;
                            // The undocumented forms also copy to a register.
                            if ((op & 7) != 6 && (op >> 6) != 1) return in;
                            in.b = O_M;
                        } else {
                            op = byte();
                            in.b = op & 7;
                            in.t = in.b == O_M ? ((op >> 6) == 1 ? 12 : 15) : 8;
                            in.m1 = 2;
                        }
                        in.kind = (op >> 6) == 0 ? K_ROT : (op >> 6) == 1 ? K_BIT : (op >> 6) == 2 ? K_RES : K_SET;
                        in.a = (op >> 3) & 7;
                    }
                    break;
                case 4:
                    in.kind = K_CALLCC;
                    in.a = y;
                    imm16();
                    break;
                case 5:
                    if (op == 0xcd) {
                        in.kind = K_CALL;
                        imm16();
                    } else if (op == 0xed) {
                        if (in.x) return in;
                        op = byte();
                        in.m1 = 2;
                        in.t = 8;
                        const uint32_t q2 = (op >> 4) & 3;
                        if ((op & 0xc7) == 0x42) {
                            in.kind = (op & 8) ? K_ADC16 : K_SBC16;
                            in.a = q2;
                            in.t = 15;
                        } else if ((op & 0xc7) == 0x43) {
                            in.kind = (op & 8) ? K_LD16M : K_ST16M;
                            in.a = q2;
                            in.t = 20;
                            imm16();
                        } else if ((op & 0xc7) == 0x44) {
                            in.kind = K_NEG;
                        } else if (op == 0xa0 || op == 0xa8) {
                            in.kind = op == 0xa0 ? K_LDI : K_LDD;
                            in.t = 16;
                        } else if ((op & 0xc6) == 0x40) {
                            in.kind = (op & 1) ? K_OUT : K_IN;
                            in.a = (op >> 3) & 7;
                            in.b = 1;
                            in.t = 12;
                        } else if (op == 0xb0 || op == 0xb8 || op == 0xb1 || op == 0xb9 || op == 0xb3 || op == 0xbb) {
                            in.kind = K_REPEAT;
                        }
                    } else if (!(op & 8)) {
                        in.kind = K_PUSH;
                        in.a = q == 3 ? P_AF : q == 2 ? hlx : q;
                        usesX = q == 2;
                    }
                    break;
                case 6:
                    in.kind = K_ALU;
                    in.a = y;
                    in.b = O_IMM;
                    imm8();
                    break;
                case 7:
                    in.kind = K_RST;
                    in.imm = op & 0x38;
                    break;
            }
            break;
    }
    if (in.x && !usesX) in.kind = K_NONE;
    in.len = p - pc;
    in.next = p;
    const uint32_t fixed = in.len - in.immLen;
    for (uint32_t i = 0; i < fixed; i++) {
        if (testBit(s_poisoned, (pc + i) & 0xffff)) in.kind = K_NONE;
    }
    for (uint32_t i = fixed; i < in.len; i++) {
        if (testBit(s_poisoned, (pc + i) & 0xffff)) in.dyn = true;
    }
    if (in.dyn) {
        switch (in.kind) {
            case K_LD8: case K_LD16I: case K_LD16M: case K_ST16M: case K_LDAM: case K_STAM: case K_ALU: case K_JP:
                break;
            default:
                in.kind = K_NONE;
        }
    }
    return in;
}

constexpr uint8_t c_szp = SF | ZF | PF;
constexpr uint8_t c_hnxy = HF | NF | XF | YF;

// Flags read by a condition code.
uint8_t ccFlag(uint32_t cc) {
    static const uint8_t f[4] = {ZF, CF, PF, SF};
    return f[cc >> 1];
}

void flagsOf(const Insn& in, uint8_t& reads, uint8_t& writes) {
    reads = writes = 0;
    switch (in.kind) {
        case K_NONE:
        case K_REPEAT:
            reads = 0xff;
            break;
        case K_IN:
            if (in.b) writes = 0xff & ~CF;
            break;
        case K_ADD16:
            writes = c_hnxy | CF;
            break;
        case K_ADC16:
        case K_SBC16:
            reads = CF;
            writes = 0xff;
            break;
        case K_INC8:
        case K_DEC8:
            writes = 0xff & ~CF;
            break;
        case K_ROTA:
            reads = in.a >= 2 ? CF : 0;
            writes = c_hnxy | CF;
            break;
        case K_DAA:
            reads = CF | NF | HF;
            writes = 0xff;
            break;
        case K_CPL:
            writes = c_hnxy;
            break;
        case K_SCF:
            writes = c_hnxy | CF;
            break;
        case K_CCF:
            reads = CF;
            writes = c_hnxy | CF;
            break;
        case K_NEG:
            writes = 0xff;
            break;
        case K_EXAF:
            reads = writes = 0xff;
            break;
        case K_ALU:
            reads = in.a == 1 || in.a == 3 ? CF : 0;
            writes = 0xff;
            break;
        case K_PUSH:
            reads = in.a == P_AF ? 0xff : 0;
            break;
        case K_POP:
            writes = in.a == P_AF ? 0xff : 0;
            break;
        case K_ROT:
            reads = in.a == 2 || in.a == 3 ? CF : 0;
            writes = 0xff;
            break;
        case K_BIT:
            writes = 0xff & ~CF;
            break;
        case K_LDI:
        case K_LDD:
            writes = c_hnxy | PF;
            break;
        case K_JPCC:
        case K_CALLCC:
        case K_RETCC:
            reads = ccFlag(in.a);
            break;
        case K_JRCC:
            reads = ccFlag(in.a);
            break;
        default:
            break;
    }
}

// --------------------------------------------------------------------------
// Emitter. Instruction words come from nugget's Mips::Encoder. This layer puts a
// nop between a load and an instruction that reads the loaded register, and moves
// the instruction before a branch into its delay slot when that is safe.

namespace Enc = Mips::Encoder;

struct Emitter {
    uint32_t* code;
    uint32_t pos = 0;
    int lastLoad = 0;      // register loaded by the previous instruction
    int prevLoad = 0;      // and by the one before it, if nothing is between
    int lastDst = 0;
    bool movable = false;

    static uint32_t m(int r) { return r ? (1u << r) : 0; }
    static Mips::Reg g(int r) { return Mips::Reg(r); }
    void emit(uint32_t w, uint32_t reads, int dst = 0, bool load = false) {
        if (lastLoad && (reads & (1u << lastLoad))) {
            code[pos++] = Enc::nop();
            lastLoad = 0;
        }
        code[pos++] = w;
        prevLoad = lastLoad;
        lastLoad = load ? dst : 0;
        lastDst = dst;
        movable = !load;
    }
    void nop() {
        code[pos++] = Enc::nop();
        lastLoad = prevLoad = 0;
        movable = false;
    }
    // A place that is jumped to.
    uint32_t here() {
        if (lastLoad) nop();
        movable = false;
        prevLoad = 0;
        return pos;
    }

    void addu(int d, int s, int t) { emit(Enc::addu(g(d), g(s), g(t)), m(s) | m(t), d); }
    void subu(int d, int s, int t) { emit(Enc::subu(g(d), g(s), g(t)), m(s) | m(t), d); }
    void and_(int d, int s, int t) { emit(Enc::andd(g(d), g(s), g(t)), m(s) | m(t), d); }
    void or_(int d, int s, int t) { emit(Enc::orr(g(d), g(s), g(t)), m(s) | m(t), d); }
    void xor_(int d, int s, int t) { emit(Enc::xorr(g(d), g(s), g(t)), m(s) | m(t), d); }
    void sll(int d, int t, int sa) { emit(Enc::sll(g(d), g(t), sa), m(t), d); }
    void srl(int d, int t, int sa) { emit(Enc::srl(g(d), g(t), sa), m(t), d); }
    void srlv(int d, int t, int s) { emit(Enc::srlv(g(d), g(t), g(s)), m(s) | m(t), d); }
    void move(int d, int s) {
        if (d != s) addu(d, s, ZERO);
    }
    void addiu(int t, int s, int32_t imm) { emit(Enc::addiu(g(t), g(s), imm), m(s), t); }
    void sltiu(int t, int s, int32_t imm) { emit(Enc::sltiu(g(t), g(s), imm), m(s), t); }
    void andi(int t, int s, uint32_t imm) { emit(Enc::andi(g(t), g(s), imm), m(s), t); }
    void ori(int t, int s, uint32_t imm) { emit(Enc::ori(g(t), g(s), imm), m(s), t); }
    void xori(int t, int s, uint32_t imm) { emit(Enc::xori(g(t), g(s), imm), m(s), t); }
    void lui(int t, uint32_t imm) { emit(Enc::lui(g(t), imm), 0, t); }
    void li(int t, uint32_t v) { ori(t, ZERO, v); }
    void lbu(int t, int32_t off, int base) { emit(Enc::lbu(g(t), off, g(base)), m(base), t, true); }
    void lhu(int t, int32_t off, int base) { emit(Enc::lhu(g(t), off, g(base)), m(base), t, true); }
    void lw(int t, int32_t off, int base) { emit(Enc::lw(g(t), off, g(base)), m(base), t, true); }
    void sb(int t, int32_t off, int base) { emit(Enc::sb(g(t), off, g(base)), m(base) | m(t)); }
    void sh(int t, int32_t off, int base) { emit(Enc::sh(g(t), off, g(base)), m(base) | m(t)); }
    void sw(int t, int32_t off, int base) { emit(Enc::sw(g(t), off, g(base)), m(base) | m(t)); }

    // Emits a branch or jump and its delay slot. Returns its index for patch().
    uint32_t branch(uint32_t w, uint32_t reads) {
        if (movable && !(reads & m(lastDst)) && !(prevLoad && (reads & (1u << prevLoad)))) {
            code[pos] = code[pos - 1];
            code[pos - 1] = w;
            pos++;
            lastLoad = prevLoad = 0;
            movable = false;
            return pos - 2;
        }
        emit(w, reads);
        nop();
        return pos - 2;
    }
    uint32_t beq(int s, int t) { return branch(Enc::beq(g(s), g(t), 0), m(s) | m(t)); }
    uint32_t bne(int s, int t) { return branch(Enc::bne(g(s), g(t), 0), m(s) | m(t)); }
    uint32_t bltz(int s) { return branch(Enc::bltz(g(s), 0), m(s)); }
    uint32_t bgez(int s) { return branch(Enc::bgez(g(s), 0), m(s)); }
    void patch(uint32_t at, uint32_t target) {
        const int32_t off = (int32_t)target - (int32_t)(at + 1);
        code[at] = (code[at] & 0xffff0000) | (off & 0xffff);
    }
    void j(const uint32_t* addr) { branch(Enc::j((uint32_t)addr), 0); }
    void jr(int s) { branch(Enc::jr(g(s)), m(s)); }
};

constexpr int32_t memOff(uint32_t ea) { return (int32_t)ea - 0x8000; }

#define ST(field) ((int32_t)offsetof(State, field))

// --------------------------------------------------------------------------
// Which flags can matter from pc on, by reading a little ahead. The bytes read
// are recorded, so that the block goes away if they change.

struct Scan {
    uint16_t lo[32], len[32];
    int n;
};
Scan s_scan;

uint8_t scanLive(const uint8_t* mem, uint32_t pc, int depth, int steps = 8, bool record = true) {
    uint8_t undecided = 0xff, live = 0;
    for (int i = 0; i < steps && undecided; i++) {
        const Insn in = decode(mem, pc);
        if (in.kind == K_NONE && in.pc == pc) {
            // Only what is known to leave flags alone.
            const uint8_t op = mem[pc];
            if (testBit(s_poisoned, pc) || !(op == 0xd3 || op == 0xdb || op == 0xfb)) break;
        }
        if (record && s_scan.n >= 32) break;
        uint8_t r, w;
        flagsOf(in, r, w);
        uint32_t len = in.len, next = in.next;
        if (in.kind == K_NONE) {
            r = w = 0;
            len = mem[pc] == 0xfb ? 1 : 2;
            next = (pc + len) & 0xffff;
        } else if (in.kind == K_REPEAT) {
            r = 0;
            w = (mem[(pc + 1) & 0xffff] & 1) ? 0 : (HF | NF | PF);
        }
        if (pc + len > 0x10000) break;
        if (record) {
            s_scan.lo[s_scan.n] = pc;
            s_scan.len[s_scan.n++] = len - (in.dyn ? in.immLen : 0);
        }
        live |= r & undecided;
        undecided &= ~(r | w);
        if (in.dyn && in.kind == K_JP) break;
        switch (in.kind) {
            case K_JP:
            case K_JR:
            case K_CALL:
            case K_RST:
                next = in.imm;
                break;
            case K_JPCC:
            case K_JRCC:
            case K_DJNZ:
            case K_CALLCC:
                if (depth == 0) return live | undecided;
                live |= scanLive(mem, in.imm, depth - 1, steps, record) & undecided;
                break;
            case K_RET:
            case K_RETCC:
            case K_JPHL:
                return live | undecided;
            default:
                break;
        }
        pc = next;
    }
    return live | undecided;
}

uint8_t exitLive(const uint8_t* mem, uint32_t pc) {
#ifdef Z80JIT_ALL_FLAGS
    return 0xff;
#else
    return scanLive(mem, pc, 1);
#endif
}

// --------------------------------------------------------------------------
// Translation.

// Where flags other than C are.
enum NcKind : uint8_t { N_F, N_LOGIC, N_AND, N_INC, N_DEC, N_ADD, N_SUB, N_CP };
// Where C is. C_RESADD and C_RESSUB are in the unmasked result.
enum CKind : uint8_t { C_F, C_RESADD, C_RESSUB, C_ZERO, C_ONE, C_REG };

struct Flags {
    NcKind nc;
    CKind c;
    int8_t res;  // register with the result, for N_LOGIC to N_DEC
    bool inA;    // rA still holds the result of N_ADD or N_SUB
    bool exactZ;  // Z is rRES == 0 without masking
};

// Each guest pair has a register for the whole and one for each half. Either the
// whole is valid, or both halves are.
struct Pair {
    uint8_t reg;  // index into c_pairRegs
    bool p, h, l;
};
struct PairRegs {
    uint8_t p, h, l;
};
constexpr PairRegs c_pairRegs[3] = {{S1, S2, S3}, {S4, S5, S6}, {S7, T8, T9}};

struct Regs {
    Pair pair[3];
    Flags f;
};

enum StubKind : uint8_t { X_SIDE, X_DYNAMIC, X_RETCC, X_STORE8, X_STORE16, X_STORE8C, X_STORE16C, X_SLOW, X_REQUEST };

struct Stub {
    uint32_t branchAt;
    uint32_t resume;
    Regs regs;
    uint16_t pc;
    uint16_t ea;
    int16_t cyc;  // T-states to give back
    int8_t r;     // and R
    StubKind kind;
    uint8_t live;
    uint8_t eaReg;
};

struct Translator {
    Emitter e;
    const uint8_t* mem;
    State* st;
    Insn ins[c_maxInsns];
    uint8_t liveBefore[c_maxInsns], liveAfter[c_maxInsns], liveExit[c_maxInsns];
    int16_t cycAfter[c_maxInsns];
    int16_t rAfter[c_maxInsns];
    uint16_t retTo[c_maxInsns];
    bool inlineRet[c_maxInsns];
    int n;
    int cur;
    Stub stubs[c_maxInsns * 2 + 4];
    int numStubs;
    Regs r;
    uint8_t xCache;     // which index register rX holds, or 0
    int pushesChecked;

    // ---- Register state.

    uint8_t live() const { return liveAfter[cur]; }

    // Before anything overwrites a register that may hold a lazy flag result.
    void clobber(int reg) {
        if (reg == rA) r.f.inA = false;
        if (r.f.nc >= N_LOGIC && r.f.nc <= N_DEC && r.f.res == reg) {
            if ((liveBefore[cur] | liveAfter[cur]) & ~CF) {
                e.move(rNR, reg);
                r.f.res = rNR;
            } else {
                r.f.nc = N_F;
            }
        }
    }
    const PairRegs& regsOf(int i) const { return c_pairRegs[r.pair[i].reg]; }
    int getP(int i) {
        Pair& s = r.pair[i];
        const PairRegs& g = regsOf(i);
        if (!s.p) {
            e.sll(g.p, g.h, 8);
            e.or_(g.p, g.p, g.l);
            s.p = true;
        }
        return g.p;
    }
    int getH(int i) {
        Pair& s = r.pair[i];
        const PairRegs& g = regsOf(i);
        if (!s.h) {
            clobber(g.h);
            e.srl(g.h, g.p, 8);
            s.h = true;
        }
        return g.h;
    }
    int getL(int i) {
        Pair& s = r.pair[i];
        const PairRegs& g = regsOf(i);
        if (!s.l) {
            clobber(g.l);
            e.andi(g.l, g.p, 0xff);
            s.l = true;
        }
        return g.l;
    }
    // Any register whose low byte is L, for a store.
    int anyL(int i) { return r.pair[i].l ? regsOf(i).l : getP(i); }
    int get8(int o) {
        if (o == O_A) return rA;
        return (o & 1) ? getL(o >> 1) : getH(o >> 1);
    }
    int get8Store(int o) {
        if (o == O_A) return rA;
        return (o & 1) ? anyL(o >> 1) : getH(o >> 1);
    }
    // The register to compute a new value of a half into. Sources come first.
    int set8(int o) {
        if (o == O_A) {
            clobber(rA);
            return rA;
        }
        const int i = o >> 1;
        const PairRegs& g = regsOf(i);
        if (o & 1) {
            getH(i);
            clobber(g.l);
            r.pair[i].l = true;
            r.pair[i].p = false;
            return g.l;
        }
        getL(i);
        clobber(g.h);
        r.pair[i].h = true;
        r.pair[i].p = false;
        return g.h;
    }
    // The register to compute a new value of a whole pair into.
    int setP(int i) {
        Pair& s = r.pair[i];
        s.p = true;
        s.h = s.l = false;
        return regsOf(i).p;
    }
    // Both halves are about to be written.
    PairRegs setHL(int i) {
        Pair& s = r.pair[i];
        const PairRegs& g = regsOf(i);
        clobber(g.h);
        clobber(g.l);
        s.p = false;
        s.h = s.l = true;
        return g;
    }
    int getX(int x) {
        if (xCache != x) {
            e.lhu(rX, x == 1 ? ST(ix) : ST(iy), rST);
            xCache = x;
        }
        return rX;
    }
    void putX(int x) {
        e.sh(rX, x == 1 ? ST(ix) : ST(iy), rST);
        xCache = x;
    }
    int get16(int p) {
        if (p == P_SP) return rSP;
        if (p == P_X) return getX(ins[cur].x);
        return getP(p);
    }

    // ---- Flags.

    // C as 0 or 1 in dst.
    void getCarry(int dst, const Flags& f) {
        switch (f.c) {
            case C_F: e.andi(dst, rF, 1); break;
            case C_RESADD: e.srl(dst, rRES, 8); break;
            case C_RESSUB: e.srl(dst, rRES, 31); break;
            case C_ZERO: e.move(dst, ZERO); break;
            case C_ONE: e.li(dst, 1); break;
            case C_REG: e.move(dst, rCY); break;
        }
    }
    // PF into the bit it has in F, for the add and subtract kinds. Uses AT.
    void overflow(int dst, const Flags& f) {
        // V = (a ^ res) & (operand ^ res) for an add, & (a ^ operand) otherwise.
        e.xor_(AT, rFY, rRES);
        if (f.nc == N_ADD) {
            e.xor_(dst, AT, rFX);
            e.and_(dst, dst, AT);
        } else {
            e.xor_(dst, AT, rFX);
            e.and_(dst, dst, rFX);
        }
        e.srl(dst, dst, 5);
        e.andi(dst, dst, PF);
    }
    // Makes the given bits of rF right. Uses AT, T0, T1.
    void buildF(uint8_t mask, const Flags& f) {
        const uint8_t ncMask = mask & ~CF;
        const bool needC = mask & CF;
        if (f.nc == N_F) {
            if (!needC || f.c == C_F) return;
            if (f.c == C_ONE) {
                e.ori(rF, rF, CF);
                return;
            }
            if (f.c != C_ZERO) getCarry(T1, f);
            if (!ncMask) {
                e.move(rF, f.c == C_ZERO ? ZERO : T1);
                return;
            }
            e.andi(rF, rF, 0xfe);
            if (f.c != C_ZERO) e.or_(rF, rF, T1);
            return;
        }
        const bool orC = needC && f.c != C_ZERO;
        if (orC) getCarry(T1, f);
        if (!ncMask) {
            if (needC) e.move(rF, orC ? T1 : ZERO);
            return;
        }
        int res = f.res;
        if (f.nc >= N_ADD) {
            res = AT;
            if (f.nc != N_CP && f.inA) {
                res = rA;
            } else {
                e.andi(AT, rRES, 0xff);
            }
        }
        if (mask & (SF | ZF | XF | YF | (f.nc <= N_AND ? PF : 0))) {
            e.addu(AT, res, rST);
            e.lbu(rF, ST(szp), AT);
        } else {
            e.move(rF, ZERO);
        }
        switch (f.nc) {
            case N_AND:
                if (mask & HF) e.ori(rF, rF, HF);
                break;
            case N_INC:
            case N_DEC:
                if (mask & PF) {
                    e.andi(rF, rF, 0xff & ~PF);
                    e.xori(AT, f.res, f.nc == N_INC ? 0x80 : 0x7f);
                    e.sltiu(AT, AT, 1);
                    e.sll(AT, AT, 2);
                    e.or_(rF, rF, AT);
                }
                if (mask & HF) {
                    e.andi(AT, f.res, 0xf);
                    if (f.nc == N_DEC) e.xori(AT, AT, 0xf);
                    e.sltiu(AT, AT, 1);
                    e.sll(AT, AT, 4);
                    e.or_(rF, rF, AT);
                }
                if (f.nc == N_DEC && (mask & NF)) e.ori(rF, rF, NF);
                break;
            case N_ADD:
            case N_SUB:
            case N_CP:
                if (mask & PF) {
                    e.andi(rF, rF, 0xff & ~PF);
                    overflow(T0, f);
                    e.or_(rF, rF, T0);
                }
                if (mask & HF) {
                    e.xor_(AT, rFX, rRES);
                    e.andi(AT, AT, HF);
                    e.or_(rF, rF, AT);
                }
                if (f.nc != N_ADD && (mask & NF)) e.ori(rF, rF, NF);
                if (f.nc == N_CP && (mask & (XF | YF))) {
                    e.andi(rF, rF, 0xff & ~(XF | YF));
                    e.andi(AT, rFY, XF | YF);
                    e.or_(rF, rF, AT);
                }
                break;
            default:
                break;
        }
        if (orC) e.or_(rF, rF, T1);
    }
    // Moves flags into rF, for instructions that change some of them. C goes to
    // rF as well if asked for, and otherwise stays where it is.
    void syncF(uint8_t mask) {
        if (mask & CF) {
            buildF(mask, r.f);
            r.f.c = C_F;
            r.f.nc = N_F;
            return;
        }
        if (r.f.nc == N_F) return;
        // rF is overwritten, so a C in there has to move out.
        if (r.f.c == C_F) {
            e.andi(rCY, rF, 1);
            r.f.c = C_REG;
        }
        if (mask) buildF(mask, r.f);
        r.f.nc = N_F;
    }
    void setLogic(int res, NcKind k) {
        r.f.nc = k;
        r.f.res = res;
    }

    // Emits a branch taken when the condition holds. Uses T0, T1, AT.
    uint32_t branchIf(uint32_t cc) {
        const bool want = cc & 1;
        const Flags& f = r.f;
        switch (cc >> 1) {
            case 0: {  // Z
                int res = T0;
                if (f.nc == N_F) {
                    e.andi(T0, rF, ZF);
                    return want ? e.bne(T0, ZERO) : e.beq(T0, ZERO);
                }
                if (f.nc < N_ADD) res = f.res;
                else if (f.inA) res = rA;
                else if (f.exactZ) res = rRES;
                else e.andi(T0, rRES, 0xff);
                return want ? e.beq(res, ZERO) : e.bne(res, ZERO);
            }
            case 1:  // C
                switch (f.c) {
                    case C_RESSUB:
                        return want ? e.bltz(rRES) : e.bgez(rRES);
                    case C_ZERO:
                        return want ? e.bne(ZERO, ZERO) : e.beq(ZERO, ZERO);
                    case C_ONE:
                        return want ? e.beq(ZERO, ZERO) : e.bne(ZERO, ZERO);
                    case C_REG:
                        return want ? e.bne(rCY, ZERO) : e.beq(rCY, ZERO);
                    case C_F:
                        e.andi(T0, rF, CF);
                        break;
                    case C_RESADD:
                        e.andi(T0, rRES, 0x100);
                        break;
                }
                return want ? e.bne(T0, ZERO) : e.beq(T0, ZERO);
            case 2:  // P
                if (f.nc == N_F) {
                    e.andi(T0, rF, PF);
                } else if (f.nc <= N_AND) {
                    e.addu(T0, f.res, rST);
                    e.lbu(T0, ST(szp), T0);
                    e.andi(T0, T0, PF);
                } else if (f.nc <= N_DEC) {
                    e.xori(T0, f.res, f.nc == N_INC ? 0x80 : 0x7f);
                    return want ? e.beq(T0, ZERO) : e.bne(T0, ZERO);
                } else {
                    overflow(T0, f);
                }
                return want ? e.bne(T0, ZERO) : e.beq(T0, ZERO);
            default:  // S
                e.andi(T0, f.nc == N_F ? rF : f.nc < N_ADD ? f.res : rRES, 0x80);
                return want ? e.bne(T0, ZERO) : e.beq(T0, ZERO);
        }
    }

    // ---- Leaving.

    // Puts everything where other blocks and the dispatcher expect it.
    void canonical(const Regs& s, uint8_t mask) {
        buildF(mask, s.f);
        for (int i = 0; i < 3; i++) {
            const PairRegs& g = c_pairRegs[s.pair[i].reg];
            if (!s.pair[i].p) {
                e.sll(g.p, g.h, 8);
                e.or_(g.p, g.p, g.l);
            }
        }
        if (s.pair[P_DE].reg != P_DE) {
            e.move(AT, c_pairRegs[P_DE].p);
            e.move(c_pairRegs[P_DE].p, c_pairRegs[P_HL].p);
            e.move(c_pairRegs[P_HL].p, AT);
        }
    }
    void jumpTo(uint32_t pc) {
        uint32_t* const code = s_table[pc];
        e.li(V0, pc);
        bool known = code != s_miss;
#ifdef Z80JIT_HOST
        known = known && !z80jit::g_noChain;
#endif
        const uint32_t at = e.branch(Enc::j((uint32_t)(known ? code : s_chain)), 0);
#ifdef Z80JIT_HOST
        if (z80jit::g_noChain) return;
#endif
        if (s_numLinks < c_maxLinks) {
            Link& l = s_links[s_numLinks++];
            const uint32_t h = pc & 1023;
            l.target = pc;
            l.site = &e.code[at];
            l.next = s_linkHash[h];
            s_linkHash[h] = s_numLinks;
        }
    }
    void leave(uint32_t pc, uint32_t reason) {
        e.li(V0, pc);
        e.li(T0, reason);
        e.j(s_exitCommon);
    }
    void refund(int32_t cyc, int32_t rr) {
        if (cyc) e.addiu(rCYC, rCYC, cyc);
        if (s_countR && rr) e.addiu(rR, rR, -rr);
    }

    Stub& addStub(uint32_t at, StubKind kind) {
        Stub& s = stubs[numStubs++];
        s.branchAt = at;
        s.kind = kind;
        s.regs = r;
        s.pc = ins[cur].pc;
        s.cyc = cycAfter[cur] + ins[cur].t;
        s.r = rAfter[cur] + ins[cur].m1;
        s.live = liveBefore[cur];
        return s;
    }

    // The whole-pair or T2 register eaReg is about to be stored to. Leaves the
    // host address in T0. Nothing of the instruction may have happened yet.
    void checkStore(int eaReg, bool wide) {
        e.srl(T1, eaReg, 8);
        e.addu(T1, T1, rST);
        e.lbu(T1, wide ? ST(map16) : ST(map8), T1);
        e.addu(T0, eaReg, rMEM);
        Stub& s = addStub(e.bne(T1, ZERO), wide ? X_STORE16 : X_STORE8);
        s.eaReg = eaReg;
        s.resume = e.here();
    }
    void checkStoreConst(uint32_t ea, bool wide) {
        e.lbu(T1, (wide ? ST(map16) : ST(map8)) + (ea >> 8), rST);
        Stub& s = addStub(e.bne(T1, ZERO), wide ? X_STORE16C : X_STORE8C);
        s.ea = ea;
        s.resume = e.here();
    }

    void emitBitTest(int dst, int eaReg) {
        e.srl(T1, eaReg, 3);
        const uint32_t bits = (uint32_t)g_codeBits;
        e.lui(AT, (bits + 0x8000) >> 16);
        e.addu(AT, AT, T1);
        e.lbu(AT, (int16_t)(bits & 0xffff), AT);
        e.andi(T1, eaReg, 7);
        e.srlv(AT, AT, T1);
        e.andi(dst, AT, 1);
    }

    void emitStubs() {
        for (int i = 0; i < numStubs; i++) {
            const Stub& s = stubs[i];
            e.patch(s.branchAt, e.here());
            switch (s.kind) {
                case X_SIDE:
                    canonical(s.regs, s.live);
                    refund(s.cyc, s.r);
                    jumpTo(s.pc);
                    break;
                case X_RETCC:
                    canonical(s.regs, 0xff);
                    refund(s.cyc, s.r);
                    emitPopPc();
                    chainDynamic();
                    break;
                case X_DYNAMIC:
                    // V0 has the guest pc.
                    e.move(T2, V0);
                    canonical(s.regs, 0xff);
                    refund(s.cyc, s.r);
                    e.move(V0, T2);
                    chainDynamic();
                    break;
                case X_STORE8:
                case X_STORE16:
                case X_STORE8C:
                case X_STORE16C: {
                    // The page has translated code or needs the bus. Go back if
                    // it is the former and these bytes are not translated.
                    e.andi(AT, T1, PAGE_SLOW);
                    const uint32_t b1 = e.bne(AT, ZERO);
                    uint32_t b2 = 0;
                    const bool wide = s.kind == X_STORE16 || s.kind == X_STORE16C;
                    int ea = s.eaReg;
                    if (s.kind == X_STORE8C || s.kind == X_STORE16C) {
                        e.li(V0, s.ea);
                        ea = V0;
                    }
                    if (wide) {
                        emitBitTest(AT, ea);
                        b2 = e.bne(AT, ZERO);
                        e.addiu(V0, ea, 1);
                        ea = V0;
                    }
                    emitBitTest(AT, ea);
                    const uint32_t back = e.beq(AT, ZERO);
                    e.patch(back, s.resume);
                    e.patch(b1, e.here());
                    if (wide) e.patch(b2, e.here());
                }
                    [[fallthrough]];
                case X_SLOW:
                    canonical(s.regs, s.live);
                    refund(s.cyc, s.r);
                    leave(s.pc, EXIT_SLOW);
                    break;
                case X_REQUEST:
                    canonical(s.regs, s.live);
                    refund(s.cyc, s.r);
                    leave(s.pc, EXIT_REQUEST);
                    break;
            }
        }
    }
    // Pops the guest pc into V0.
    void emitPopPc() {
        e.addu(T0, rSP, rMEM);
        e.lbu(V0, memOff(0), T0);
        e.lbu(T1, memOff(1), T0);
        e.addiu(rSP, rSP, 2);
        e.sll(T1, T1, 8);
        e.or_(V0, V0, T1);
        e.andi(rSP, rSP, 0xffff);
    }
    void chainDynamic() {
#ifdef Z80JIT_HOST
        if (z80jit::g_noChain) {
            e.j(s_miss);
            return;
        }
#endif
        const uint32_t table = (uint32_t)s_table;
        e.lui(AT, (table + 0x8000) >> 16);
        e.sll(T0, V0, 2);
        e.addu(AT, AT, T0);
        e.lw(T0, (int16_t)(table & 0xffff), AT);
        e.jr(T0);
    }

    // ---- Memory operands.

    // The address of (HL) or (IX+d), in a register that stays valid for the
    // instruction.
    int eaOf(const Insn& in) {
        if (!in.x) return getP(P_HL);
        const int x = getX(in.x);
        if (in.d == 0) return x;
        e.addiu(T2, x, in.d);
        e.andi(T2, T2, 0xffff);
        return T2;
    }
    void load8(int dst, int ea) {
        e.addu(T0, ea, rMEM);
        e.lbu(dst, memOff(0), T0);
    }
    // The immediate of the current instruction, when it has to be read.
    void loadImm8(int dst) { e.lbu(dst, memOff((ins[cur].next - 1) & 0xffff), rMEM); }
    void loadImm16(int dst) {
        const uint32_t a = (ins[cur].next - 2) & 0xffff;
        e.lbu(dst, memOff(a), rMEM);
        e.lbu(T1, memOff((a + 1) & 0xffff), rMEM);
        e.sll(T1, T1, 8);
        e.or_(dst, dst, T1);
    }

    // ---- Instructions.

    // y is a register, or -1 for the constant imm.
    void alu(int op, int y, uint32_t imm) {
        const uint8_t l = live();
        if (op >= 4 && op <= 6) {
            const NcKind k = op == 4 ? N_AND : N_LOGIC;
            if (y == rA) {
                if (op == 5) {
                    clobber(rA);
                    e.move(rA, ZERO);
                }
            } else {
                clobber(rA);
                if (y < 0) {
                    if (op == 4) e.andi(rA, rA, imm);
                    if (op == 5) e.xori(rA, rA, imm);
                    if (op == 6) e.ori(rA, rA, imm);
                } else {
                    if (op == 4) e.and_(rA, rA, y);
                    if (op == 5) e.xor_(rA, rA, y);
                    if (op == 6) e.or_(rA, rA, y);
                }
            }
            setLogic(rA, k);
            r.f.c = C_ZERO;
            return;
        }
        const bool add = op <= 1, carry = op == 1 || op == 3, cp = op == 7;
        const bool needXY = l & (HF | PF);
        if (carry) getCarry(T1, r.f);
        if (y < 0 && (needXY || (cp && (l & (XF | YF))))) {
            e.li(V0, imm);
            y = V0;
        }
        if (y < 0) {
            e.addiu(rRES, rA, add ? imm : -(int32_t)imm);
        } else if (add) {
            e.addu(rRES, rA, y);
        } else {
            e.subu(rRES, rA, y);
        }
        if (carry) {
            if (add) e.addu(rRES, rRES, T1);
            else e.subu(rRES, rRES, T1);
        }
        if (needXY) e.xor_(rFX, rA, y);
        if ((l & PF) || (cp && (l & (XF | YF)))) e.move(rFY, y);
        r.f.nc = cp ? N_CP : add ? N_ADD : N_SUB;
        r.f.c = add ? C_RESADD : C_RESSUB;
        r.f.exactZ = !add && !carry;
        if (!cp) {
            e.andi(rA, rRES, 0xff);
            r.f.inA = true;
        } else {
            r.f.inA = false;
        }
    }

    // Shift or rotate src into dst, with the new carry in rCY if live. src and
    // dst may be the same.
    void rotate(int op, int dst, int src) {
        const bool needC = live() & CF;
        switch (op) {
            case 0:  // RLC
                e.srl(T1, src, 7);
                e.sll(dst, src, 1);
                e.or_(dst, dst, T1);
                e.andi(dst, dst, 0xff);
                if (needC) e.move(rCY, T1);
                break;
            case 1:  // RRC
                e.sll(T1, src, 7);
                if (needC) e.andi(rCY, src, 1);
                e.srl(dst, src, 1);
                e.or_(dst, dst, T1);
                e.andi(dst, dst, 0xff);
                break;
            case 2:  // RL
                getCarry(T1, r.f);
                if (needC) e.srl(rCY, src, 7);
                e.sll(dst, src, 1);
                e.or_(dst, dst, T1);
                e.andi(dst, dst, 0xff);
                break;
            case 3:  // RR
                getCarry(T1, r.f);
                if (needC) e.andi(rCY, src, 1);
                e.sll(T1, T1, 7);
                e.srl(dst, src, 1);
                e.or_(dst, dst, T1);
                break;
            case 4:  // SLA
            case 6:  // SLL
                if (needC) e.srl(rCY, src, 7);
                e.sll(dst, src, 1);
                if (op == 6) e.ori(dst, dst, 1);
                e.andi(dst, dst, 0xff);
                break;
            case 5:  // SRA
                if (needC) e.andi(rCY, src, 1);
                e.andi(T1, src, 0x80);
                e.srl(dst, src, 1);
                e.or_(dst, dst, T1);
                break;
            default:  // SRL
                if (needC) e.andi(rCY, src, 1);
                e.srl(dst, src, 1);
                break;
        }
        r.f.c = C_REG;
    }

    // Stores a pair at the host address in T0, which has the memory bias.
    void storePair(int p) {
        if (p == P_X || p == P_SP) {
            const int v = get16(p);
            e.srl(T1, v, 8);
            e.sb(v, memOff(0), T0);
            e.sb(T1, memOff(1), T0);
        } else if (p == P_AF) {
            e.sb(rF, memOff(0), T0);
            e.sb(rA, memOff(1), T0);
        } else {
            const int h = getH(p);
            const int l = anyL(p);
            e.sb(l, memOff(0), T0);
            e.sb(h, memOff(1), T0);
        }
    }
    // Loads a pair from the host address in base + off.
    void loadPair(int p, int base, int32_t off) {
        if (p == P_AF) {
            clobber(rA);
            e.lbu(rF, off, base);
            e.lbu(rA, off + 1, base);
            r.f.nc = N_F;
            r.f.c = C_F;
        } else if (p < P_SP) {
            const PairRegs g = setHL(p);
            e.lbu(g.l, off, base);
            e.lbu(g.h, off + 1, base);
        } else {
            const int d = p == P_SP ? rSP : rX;
            e.lbu(T1, off + 1, base);
            e.lbu(d, off, base);
            e.sll(T1, T1, 8);
            e.or_(d, d, T1);
            if (p == P_X) putX(ins[cur].x);
        }
    }

    // How many PUSHes starting here can share one check of the pages below SP.
    int pushRun() const {
        int k = 0;
        for (int i = cur; i < n; i++) {
            const Insn& in = ins[i];
            if (in.kind == K_PUSH) k++;
            else if (in.kind == K_LD8 && in.a != O_M) continue;
            else if (in.kind == K_LD16I && in.a != P_SP) continue;
            else if (in.kind == K_NOP || in.kind == K_EXX || in.kind == K_EXDEHL) continue;
            else break;
            if (k == 64) break;
        }
        return k;
    }

    // Lowers SP by two and checks the pushed-to bytes. T0 is their host address.
    void pushSpace() {
        if (pushesChecked > 0) {
            pushesChecked--;
            e.addiu(rSP, rSP, -2);
            e.andi(rSP, rSP, 0xffff);
            e.addu(T0, rSP, rMEM);
            return;
        }
        int k = ins[cur].kind == K_PUSH ? pushRun() : 1;
        // A stack next to code would fail the shared check every time.
        const uint32_t page = ((st->sp - 128) & 0xffff) >> 8;
        if (st->map16[page] || st->map16[(page + 1) & 0xff]) k = 1;
        e.addiu(T2, rSP, -2 * k);
        e.andi(T2, T2, 0xffff);
        if (k == 1) {
            checkStore(T2, true);
            e.move(rSP, T2);
            return;
        }
        e.srl(T1, T2, 8);
        e.addu(T1, T1, rST);
        e.lbu(T1, ST(map16), T1);
        addStub(e.bne(T1, ZERO), X_SLOW);
        e.addiu(rSP, rSP, -2);
        e.andi(rSP, rSP, 0xffff);
        e.addu(T0, rSP, rMEM);
        pushesChecked = k - 1;
    }

    void sideExit(uint32_t at, uint32_t pc, int extra, int extraR = 0) {
        Stub& s = addStub(at, X_SIDE);
        s.pc = pc;
        s.cyc = cycAfter[cur] - extra;
        s.r = rAfter[cur] - extraR;
        s.live = liveExit[cur];
    }

    // Returns false when the block is over.
    bool insn() {
        const Insn& in = ins[cur];
        const uint8_t l = live();
        switch (in.kind) {
            case K_NONE:
                return false;
            case K_NOP:
                break;
            case K_LD8: {
                if (in.a == O_M) {
                    const int ea = eaOf(in);
                    if (in.b == O_IMM) {
                        checkStore(ea, false);
                        if (in.dyn) loadImm8(V0);
                        else if (in.imm) e.li(V0, in.imm);
                        e.sb(in.dyn || in.imm ? V0 : ZERO, memOff(0), T0);
                    } else {
                        const int v = get8Store(in.b);
                        checkStore(ea, false);
                        e.sb(v, memOff(0), T0);
                    }
                    break;
                }
                if (in.b == O_M) {
                    const int ea = eaOf(in);
                    e.addu(T0, ea, rMEM);
                    const int d = set8(in.a);
                    e.lbu(d, memOff(0), T0);
                    break;
                }
                if (in.a >= O_XH) {
                    int v = V0;
                    if (in.b == O_IMM) {
                        if (in.dyn) loadImm8(V0);
                        else e.li(V0, in.imm);
                    } else {
                        v = readHalf(in, in.b, V0);
                    }
                    writeXHalf(in, in.a, v);
                    break;
                }
                if (in.b == O_IMM) {
                    const int d = set8(in.a);
                    if (in.dyn) loadImm8(d);
                    else if (in.imm) e.li(d, in.imm);
                    else e.move(d, ZERO);
                    break;
                }
                if (in.a == in.b) break;
                const int v = readHalf(in, in.b, V0);
                const int d = set8(in.a);
                e.move(d, v);
                break;
            }
            case K_LD16I:
                if (in.dyn) {
                    loadPair(in.a, rMEM, memOff((in.next - 2) & 0xffff));
                } else if (in.a == P_SP) {
                    e.li(rSP, in.imm);
                } else if (in.a == P_X) {
                    e.li(rX, in.imm);
                    putX(in.x);
                } else {
                    e.li(setP(in.a), in.imm);
                }
                break;
            case K_LDMI: {
                const int ea = getP(in.a);
                checkStore(ea, false);
                e.sb(rA, memOff(0), T0);
                break;
            }
            case K_LDIM: {
                const int ea = getP(in.a);
                clobber(rA);
                load8(rA, ea);
                break;
            }
            case K_LDAM:
                if (in.dyn) {
                    loadImm16(T2);
                    clobber(rA);
                    load8(rA, T2);
                } else {
                    clobber(rA);
                    e.lbu(rA, memOff(in.imm), rMEM);
                }
                break;
            case K_STAM:
                if (in.dyn) {
                    loadImm16(T2);
                    checkStore(T2, false);
                    e.sb(rA, memOff(0), T0);
                } else {
                    checkStoreConst(in.imm, false);
                    e.sb(rA, memOff(in.imm), rMEM);
                }
                break;
            case K_LD16M:
                if (in.dyn) {
                    loadImm16(T2);
                    e.addu(T0, T2, rMEM);
                    loadPair(in.a, T0, memOff(0));
                } else if (!(in.imm & 1)) {
                    const int d = in.a == P_SP ? rSP : in.a == P_X ? rX : setP(in.a);
                    e.lhu(d, memOff(in.imm), rMEM);
                    if (in.a == P_X) putX(in.x);
                } else if (in.imm == 0xffff) {
                    e.li(T0, 0xffff);
                    e.addu(T0, T0, rMEM);
                    loadPair(in.a, T0, memOff(0));
                } else {
                    loadPair(in.a, rMEM, memOff(in.imm));
                }
                break;
            case K_ST16M:
                if (in.dyn || (in.imm & 1)) {
                    if (in.dyn) loadImm16(T2);
                    else e.li(T2, in.imm);
                    checkStore(T2, true);
                    storePair(in.a);
                } else {
                    const int v = get16(in.a);
                    checkStoreConst(in.imm, true);
                    e.sh(v, memOff(in.imm), rMEM);
                }
                break;
            case K_INC16:
            case K_DEC16: {
                const int s = get16(in.a);
                const int d = in.a < P_SP ? setP(in.a) : s;
                e.addiu(d, s, in.kind == K_INC16 ? 1 : -1);
                e.andi(d, d, 0xffff);
                if (in.a == P_X) putX(in.x);
                break;
            }
            case K_ADD16: {
                const int dp = in.x ? P_X : P_HL;
                const int s = in.a == dp ? get16(dp) : get16(in.a);
                const int d0 = get16(dp);
                e.addu(V0, d0, s);
                if (l & c_hnxy) {
                    syncF(l & c_szp);
                    if (l & HF) {
                        e.xor_(T1, d0, s);
                        e.xor_(T1, T1, V0);
                        e.srl(T1, T1, 8);
                        e.andi(T1, T1, HF);
                    }
                    e.andi(rF, rF, c_szp);
                    if (l & HF) e.or_(rF, rF, T1);
                    if (l & (XF | YF)) {
                        e.srl(T1, V0, 8);
                        e.andi(T1, T1, XF | YF);
                        e.or_(rF, rF, T1);
                    }
                }
                if (l & CF) e.srl(rCY, V0, 16);
                r.f.c = C_REG;
                const int d = in.x ? rX : setP(P_HL);
                e.andi(d, V0, 0xffff);
                if (in.x) putX(in.x);
                break;
            }
            case K_ADC16:
            case K_SBC16: {
                const bool add = in.kind == K_ADC16;
                const int s = get16(in.a);
                const int h = getP(P_HL);
                getCarry(T1, r.f);
                if (add) {
                    e.addu(V0, h, s);
                    e.addu(V0, V0, T1);
                } else {
                    e.subu(V0, h, s);
                    e.subu(V0, V0, T1);
                }
                if (l & ~CF) {
                    if (l & (HF | PF)) e.xor_(T2, h, s);
                    if (l & (SF | XF | YF)) {
                        e.srl(rF, V0, 8);
                        e.andi(rF, rF, SF | XF | YF);
                    } else {
                        e.move(rF, ZERO);
                    }
                    if (l & HF) {
                        e.xor_(T1, T2, V0);
                        e.srl(T1, T1, 8);
                        e.andi(T1, T1, HF);
                        e.or_(rF, rF, T1);
                    }
                    if (l & PF) {
                        // As overflow(), sixteen bits wide.
                        e.xor_(T1, s, V0);
                        e.xor_(T0, T1, T2);
                        e.and_(T1, T0, add ? T1 : T2);
                        e.srl(T1, T1, 13);
                        e.andi(T1, T1, PF);
                        e.or_(rF, rF, T1);
                    }
                    if (l & ZF) {
                        e.andi(T1, V0, 0xffff);
                        e.sltiu(T1, T1, 1);
                        e.sll(T1, T1, 6);
                        e.or_(rF, rF, T1);
                    }
                    if (!add && (l & NF)) e.ori(rF, rF, NF);
                }
                r.f.nc = N_F;
                if (l & CF) e.srl(rCY, V0, add ? 16 : 31);
                r.f.c = C_REG;
                e.andi(setP(P_HL), V0, 0xffff);
                break;
            }
            case K_INC8:
            case K_DEC8: {
                const bool inc = in.kind == K_INC8;
                int res;
                if (in.a == O_M) {
                    const int ea = eaOf(in);
                    checkStore(ea, false);
                    e.lbu(V0, memOff(0), T0);
                    e.addiu(rNR, V0, inc ? 1 : -1);
                    e.andi(rNR, rNR, 0xff);
                    e.sb(rNR, memOff(0), T0);
                    res = rNR;
                } else if (in.a >= O_XH) {
                    const int v = readHalf(in, in.a, V0);
                    e.addiu(rNR, v, inc ? 1 : -1);
                    e.andi(rNR, rNR, 0xff);
                    writeXHalf(in, in.a, rNR);
                    res = rNR;
                } else if (in.a != O_A && !(in.a & 1) && r.pair[in.a >> 1].p) {
                    // A high half: change the whole pair and take the half again.
                    const int i = in.a >> 1;
                    const PairRegs& g = regsOf(i);
                    if (r.f.nc != N_F && r.f.res == g.h) r.f.nc = N_F;
                    e.addiu(g.p, g.p, inc ? 0x100 : -0x100);
                    e.andi(g.p, g.p, 0xffff);
                    if (l & ~CF) {
                        e.srl(g.h, g.p, 8);
                        r.pair[i].h = true;
                    } else {
                        r.pair[i].h = false;
                    }
                    res = g.h;
                } else {
                    r.f.nc = N_F;
                    const int v = get8(in.a);
                    const int d = set8(in.a);
                    e.addiu(d, v, inc ? 1 : -1);
                    e.andi(d, d, 0xff);
                    res = d;
                }
                if (l & ~CF) setLogic(res, inc ? N_INC : N_DEC);
                else r.f.nc = N_F;
                break;
            }
            case K_ROTA: {
                if (l & c_hnxy) syncF(l & c_szp);
                clobber(rA);
                rotate(in.a, rA, rA);
                if (l & c_hnxy) {
                    e.andi(rF, rF, c_szp);
                    if (l & (XF | YF)) {
                        e.andi(T1, rA, XF | YF);
                        e.or_(rF, rF, T1);
                    }
                }
                break;
            }
            case K_DAA: {
                syncF(CF | NF | HF);
                e.andi(T0, rF, CF | NF);
                e.andi(T1, rF, HF);
                e.sll(T0, T0, 8);
                e.sll(T1, T1, 6);
                e.or_(T0, T0, T1);
                e.or_(T0, T0, rA);
                e.sll(T0, T0, 1);
                const uint32_t table = (uint32_t)s_daa;
                e.lui(AT, (table + 0x8000) >> 16);
                e.addu(AT, AT, T0);
                e.lhu(rF, (int16_t)(table & 0xffff), AT);
                e.srl(rA, rF, 8);
                e.andi(rF, rF, 0xff);
                break;
            }
            case K_CPL:
                if (l & c_hnxy) syncF(l & c_szp);
                clobber(rA);
                e.xori(rA, rA, 0xff);
                if (l & c_hnxy) {
                    const bool keepC = r.f.c == C_F;
                    e.andi(rF, rF, c_szp | (keepC ? CF : 0));
                    e.ori(rF, rF, HF | NF);
                    if (l & (XF | YF)) {
                        e.andi(T1, rA, XF | YF);
                        e.or_(rF, rF, T1);
                    }
                }
                break;
            case K_SCF:
            case K_CCF: {
                const bool scf = in.kind == K_SCF;
                const bool partial = l & c_hnxy;
                if (partial) syncF(l & c_szp);
                if (!scf && (l & (CF | HF))) {
                    getCarry(rCY, r.f);
                    e.xori(rCY, rCY, 1);
                }
                r.f.c = scf ? C_ONE : C_REG;
                if (partial) {
                    e.andi(rF, rF, c_szp);
                    if (l & (XF | YF)) {
                        e.andi(T1, rA, XF | YF);
                        e.or_(rF, rF, T1);
                    }
                    if (!scf && (l & HF)) {
                        e.xori(T1, rCY, 1);
                        e.sll(T1, T1, 4);
                        e.or_(rF, rF, T1);
                    }
                }
                break;
            }
            case K_NEG:
                e.subu(rRES, ZERO, rA);
                if (l & (HF | PF)) e.move(rFX, rA);
                if (l & PF) e.move(rFY, rA);
                r.f.nc = N_SUB;
                r.f.c = C_RESSUB;
                r.f.exactZ = true;
                e.andi(rA, rRES, 0xff);
                r.f.inA = true;
                break;
            case K_EXAF:
                buildF(liveBefore[cur], r.f);
                e.lhu(T0, ST(af2), rST);
                e.sll(T1, rA, 8);
                e.or_(T1, T1, rF);
                e.sh(T1, ST(af2), rST);
                e.srl(rA, T0, 8);
                e.andi(rF, T0, 0xff);
                r.f.nc = N_F;
                r.f.c = C_F;
                r.f.inA = false;
                break;
            case K_EXX: {
                static const int off[3] = {ST(bc2), ST(de2), ST(hl2)};
                for (int i = 0; i < 3; i++) {
                    clobber(regsOf(i).h);
                    clobber(regsOf(i).l);
                    const int p = getP(i);
                    e.lhu(T0, off[i], rST);
                    e.sh(p, off[i], rST);
                    e.move(setP(i), T0);
                }
                break;
            }
            case K_EXDEHL: {
                const Pair t = r.pair[P_DE];
                r.pair[P_DE] = r.pair[P_HL];
                r.pair[P_HL] = t;
                break;
            }
            case K_EXSP: {
                checkStore(rSP, true);
                e.lbu(V0, memOff(0), T0);
                e.lbu(T2, memOff(1), T0);
                storePair(in.a);
                if (in.x) {
                    e.sll(T2, T2, 8);
                    e.or_(rX, V0, T2);
                    putX(in.x);
                } else {
                    const PairRegs g = setHL(P_HL);
                    e.move(g.l, V0);
                    e.move(g.h, T2);
                }
                break;
            }
            case K_ALU:
                if (in.b == O_M) {
                    const int ea = eaOf(in);
                    load8(V0, ea);
                    alu(in.a, V0, 0);
                } else if (in.b == O_IMM && !in.dyn) {
                    alu(in.a, -1, in.imm);
                } else if (in.b == O_IMM) {
                    loadImm8(V0);
                    alu(in.a, V0, 0);
                } else {
                    alu(in.a, readHalf(in, in.b, V0), 0);
                }
                break;
            case K_PUSH:
                if (in.a == P_AF) {
                    // Building F twice is harmless, so the stub sees it done.
                    buildF(0xff, r.f);
                    r.f.nc = N_F;
                    r.f.c = C_F;
                } else if (in.a == P_X) {
                    getX(in.x);
                } else {
                    getH(in.a);
                }
                pushSpace();
                storePair(in.a);
                break;
            case K_POP:
                e.addu(T0, rSP, rMEM);
                loadPair(in.a, T0, memOff(0));
                e.addiu(rSP, rSP, 2);
                e.andi(rSP, rSP, 0xffff);
                break;
            case K_LDSP:
                e.move(rSP, get16(in.a));
                break;
            case K_IN:
            case K_OUT: {
                const bool out = in.kind == K_OUT;
                const int v = !out || in.a == O_M ? ZERO : get8(in.a);
                const int bc = in.b ? getP(P_BC) : 0;
                e.sw(rR, ST(savedIo) + 48, rST);
                if (in.b) {
                    e.move(T0, bc);
                } else {
                    e.sll(T0, rA, 8);
                    e.ori(T0, T0, in.imm);
                }
                if (out) e.move(T1, v);
                e.addiu(T2, rCYC, cycAfter[cur]);
                e.branch(Enc::jal((uint32_t)(out ? s_out : s_in)), 0);
                e.here();
                e.lw(rR, ST(savedIo) + 48, rST);
                if (out) {
                    Stub& s = addStub(e.bne(V0, ZERO), X_REQUEST);
                    s.pc = in.next;
                    s.cyc = cycAfter[cur];
                    s.r = rAfter[cur];
                    s.live = l;
                    break;
                }
                int d = rNR;
                if (in.a != O_M) d = set8(in.a);
                else clobber(rNR);
                e.move(d, V0);
                if (in.b) setLogic(d, N_LOGIC);
                break;
            }
            case K_DI:
                e.sb(ZERO, ST(iff1), rST);
                e.sb(ZERO, ST(iff2), rST);
                break;
            case K_ROT:
                if (in.b == O_M) {
                    const int ea = eaOf(in);
                    checkStore(ea, false);
                    e.lbu(V0, memOff(0), T0);
                    rotate(in.a, rNR, V0);
                    e.sb(rNR, memOff(0), T0);
                    setLogic(rNR, N_LOGIC);
                } else {
                    const int s = get8(in.b);
                    const int d = set8(in.b);
                    rotate(in.a, d, s);
                    setLogic(d, N_LOGIC);
                }
                break;
            case K_BIT: {
                int v;
                if (r.f.c == C_F && (l & CF)) {
                    e.andi(rCY, rF, 1);
                    r.f.c = C_REG;
                }
                if (in.b == O_M) {
                    const int ea = eaOf(in);
                    if (in.x && (l & (XF | YF))) e.move(T2, ea);
                    load8(V0, ea);
                    v = V0;
                } else {
                    v = get8(in.b);
                }
                e.andi(rNR, v, 1u << in.a);
                setLogic(rNR, N_AND);
                if (l & (XF | YF)) {
                    // These two come from the operand or the address.
                    if (in.x) e.srl(V0, T2, 8);
                    e.andi(T2, in.x ? V0 : v, XF | YF);
                    Flags f = r.f;
                    f.c = C_ZERO;
                    buildF(l & ~CF, f);
                    e.andi(rF, rF, 0xff & ~(XF | YF));
                    e.or_(rF, rF, T2);
                    r.f.nc = N_F;
                }
                break;
            }
            case K_RES:
            case K_SET: {
                const uint32_t bit = 1u << in.a;
                const bool set = in.kind == K_SET;
                if (in.b == O_M) {
                    const int ea = eaOf(in);
                    checkStore(ea, false);
                    e.lbu(V0, memOff(0), T0);
                    if (set) e.ori(V0, V0, bit);
                    else e.andi(V0, V0, 0xff & ~bit);
                    e.sb(V0, memOff(0), T0);
                } else {
                    const int s = get8(in.b);
                    const int d = set8(in.b);
                    if (set) e.ori(d, s, bit);
                    else e.andi(d, s, 0xff & ~bit);
                }
                break;
            }
            case K_LDI:
            case K_LDD: {
                const int step = in.kind == K_LDI ? 1 : -1;
                const int hl = getP(P_HL), de = getP(P_DE), bc = getP(P_BC);
                checkStore(de, false);
                e.addu(T1, hl, rMEM);
                e.lbu(V0, memOff(0), T1);
                e.addiu(hl, hl, step);
                e.sb(V0, memOff(0), T0);
                e.andi(hl, hl, 0xffff);
                e.addiu(de, de, step);
                e.andi(de, de, 0xffff);
                e.addiu(bc, bc, -1);
                e.andi(bc, bc, 0xffff);
                if (l & (c_hnxy | PF)) {
                    syncF(l & (SF | ZF));
                    e.andi(rF, rF, SF | ZF | (r.f.c == C_F ? CF : 0));
                    if (l & PF) {
                        e.sltiu(T1, bc, 1);
                        e.xori(T1, T1, 1);
                        e.sll(T1, T1, 2);
                        e.or_(rF, rF, T1);
                    }
                    if (l & (XF | YF)) {
                        e.addu(V0, V0, rA);
                        e.andi(T1, V0, XF);
                        e.or_(rF, rF, T1);
                        e.sll(T1, V0, 4);
                        e.andi(T1, T1, YF);
                        e.or_(rF, rF, T1);
                    }
                }
                setP(P_HL);
                setP(P_DE);
                setP(P_BC);
                break;
            }
            case K_REPEAT:
                canonical(r, 0xff);
                leave(in.pc, EXIT_REPEAT);
                return false;

            case K_JP:
                if (in.dyn) {
                    canonical(r, 0xff);
                    loadImm16(V0);
                    chainDynamic();
                    return false;
                }
                break;
            case K_JR:
                break;
            case K_JPCC:
                sideExit(branchIf(in.a), in.imm, 0);
                break;
            case K_JRCC:
                sideExit(branchIf(in.a), in.imm, 5);
                break;
            case K_DJNZ: {
                const PairRegs& g = regsOf(P_BC);
                clobber(g.h);
                if (r.pair[P_BC].p) {
                    e.addiu(g.p, g.p, -0x100);
                    e.andi(g.p, g.p, 0xffff);
                    e.srl(g.h, g.p, 8);
                    r.pair[P_BC].h = true;
                } else {
                    e.addiu(g.h, g.h, -1);
                    e.andi(g.h, g.h, 0xff);
                }
                sideExit(e.bne(g.h, ZERO), in.imm, 5);
                break;
            }
            case K_CALL:
            case K_RST:
                pushSpace();
                e.li(V0, in.next >> 8);
                e.li(T1, in.next & 0xff);
                e.sb(V0, memOff(1), T0);
                e.sb(T1, memOff(0), T0);
                break;
            case K_CALLCC:
                addStub(branchIf(in.a), X_SLOW);
                break;
            case K_RETCC: {
                Stub& s = addStub(branchIf(in.a), X_RETCC);
                s.cyc = cycAfter[cur] - 6;
                s.r = rAfter[cur];
                break;
            }
            case K_RET: {
                if (!inlineRet[cur]) {
                    canonical(r, 0xff);
                    emitPopPc();
                    chainDynamic();
                    return false;
                }
                emitPopPc();
                e.li(T1, retTo[cur]);
                Stub& s = addStub(e.bne(V0, T1), X_DYNAMIC);
                s.cyc = cycAfter[cur];
                s.r = rAfter[cur];
                break;
            }
            case K_JPHL:
                if (in.x) {
                    e.move(T2, getX(in.x));
                } else {
                    e.move(T2, getP(P_HL));
                }
                canonical(r, 0xff);
                e.move(V0, T2);
                chainDynamic();
                return false;
        }
        return true;
    }

    // An 8-bit operand that is a register or half of an index register.
    int readHalf(const Insn& in, int o, int tmp) {
        if (o < O_XH) return get8(o);
        const int x = getX(in.x);
        if (o == O_XH) e.srl(tmp, x, 8);
        else e.andi(tmp, x, 0xff);
        return tmp;
    }
    void writeXHalf(const Insn& in, int o, int v) {
        const int x = getX(in.x);
        if (o == O_XH) {
            e.sll(T1, v, 8);
            e.andi(x, x, 0xff);
        } else {
            e.move(T1, v);
            e.andi(x, x, 0xff00);
        }
        e.or_(x, x, T1);
        putX(in.x);
    }
};

Translator s_tr;

// --------------------------------------------------------------------------

uint32_t busIn(State* st, uint32_t port, uint32_t cycles) { return JBus::in(*st, port, cycles) & 0xff; }
uint32_t busOut(State* st, uint32_t port, uint32_t value, uint32_t cycles) {
    return JBus::out(*st, port, value, cycles);
}

// What C code may overwrite is saved around the call.
uint32_t* emitBusCall(Emitter& e, bool out) {
    static const uint8_t saved[] = {V1, A0, A2, A3, T3, T4, T5, T6, T7, T8, T9, RA};
    uint32_t* const at = &s_arena[e.here()];
    e.lw(AT, ST(limit), rST);
    for (int i = 0; i < 12; i++) e.sw(saved[i], ST(savedIo) + i * 4, rST);
    e.addiu(SP, SP, -24);
    e.sw(rST, 16, SP);
    e.subu(T2, AT, T2);
    e.move(A0, rST);
    e.move(A1, T0);
    e.move(A2, out ? T1 : T2);
    e.move(A3, T2);
#ifdef Z80JIT_HOST
    z80jit::g_busCall[out] = out ? (uint32_t)busOut : (uint32_t)busIn;
    const uint32_t to = (uint32_t)&z80jit::g_busCall[out];
#else
    const uint32_t to = out ? (uint32_t)busOut : (uint32_t)busIn;
#endif
    e.branch(Enc::jal(to), 0);
    e.here();
    e.lw(rST, 16, SP);
    e.addiu(SP, SP, 24);
    for (int i = 0; i < 12; i++) e.lw(saved[i], ST(savedIo) + i * 4, rST);
    e.jr(RA);
    return at;
}

void emitTrampolines() {
    Emitter e;
    e.code = s_arena;
    static const uint8_t saved[] = {S0, S1, S2, S3, S4, S5, S6, S7, FP, RA};

    // enter(a0 = code, a1 = state)
    s_enter = (uint32_t)&s_arena[e.here()];
    for (int i = 0; i < 10; i++) e.sw(saved[i], ST(saved) + i * 4, A1);
    e.move(T2, A0);
    e.lw(rCYC, ST(budget), rST);
    e.lw(rMEM, ST(mem), rST);
    e.li(T0, 0x8000);
    e.addu(rMEM, rMEM, T0);
    e.lhu(rA, ST(af), rST);
    e.lhu(c_pairRegs[0].p, ST(bc), rST);
    e.andi(rF, rA, 0xff);
    e.srl(rA, rA, 8);
    e.lhu(c_pairRegs[1].p, ST(de), rST);
    e.lhu(c_pairRegs[2].p, ST(hl), rST);
    e.lhu(rSP, ST(sp), rST);
    e.lbu(rR, ST(r), rST);
    e.jr(T2);

    // exitCommon(v0 = guest pc, t0 = reason)
    s_exitCommon = &s_arena[e.here()];
    e.sll(T1, rA, 8);
    e.or_(T1, T1, rF);
    e.sh(T1, ST(af), rST);
    e.sh(c_pairRegs[0].p, ST(bc), rST);
    e.sh(c_pairRegs[1].p, ST(de), rST);
    e.sh(c_pairRegs[2].p, ST(hl), rST);
    e.sh(rSP, ST(sp), rST);
    e.sh(V0, ST(pc), rST);
    e.sw(rCYC, ST(budget), rST);
    e.sw(T0, ST(reason), rST);
    e.lbu(T1, ST(r), rST);
    e.andi(rR, rR, 0x7f);
    e.andi(T1, T1, 0x80);
    e.or_(T1, T1, rR);
    e.sb(T1, ST(r), rST);
    for (int i = 0; i < 10; i++) e.lw(saved[i], ST(saved) + i * 4, A1);
    e.jr(RA);

    s_miss = &s_arena[e.here()];
    e.li(T0, EXIT_CHAIN);
    e.j(s_exitCommon);

    s_in = emitBusCall(e, false);
    s_out = emitBusCall(e, true);

    s_chain = &s_arena[e.here()];
    s_tr.e = e;
    s_tr.chainDynamic();
    s_arenaBase = (s_tr.e.pos + 3) & ~3u;
}

// Time, for the statistics.
inline uint16_t clockTick() {
#ifdef Z80JIT_CLOCK
    return Z80JIT_CLOCK;
#else
    return 0;
#endif
}

void rebuildPages(State& st) {
    const uint8_t* p = g_codeBits;
    for (uint32_t i = 0; i < 256; i++, p += 32) {
        const uint32_t* w = (const uint32_t*)p;
        const uint32_t any = w[0] | w[1] | w[2] | w[3] | w[4] | w[5] | w[6] | w[7];
        st.map8[i] = (st.map8[i] & PAGE_SLOW) | (any ? PAGE_CODE : 0);
    }
    for (uint32_t i = 0; i < 256; i++) st.map16[i] = st.map8[i] | st.map8[(i + 1) & 0xff];
}

void flushAll(State& st) {
    for (uint32_t i = 0; i < 65536; i++) s_table[i] = s_miss;
    for (uint32_t i = 0; i < 65536; i++) s_hot[i] = 0;
    for (uint32_t i = 0; i < 8192; i++) g_codeBits[i] = s_written[i] = s_poisoned[i] = 0;
    for (uint32_t i = 0; i < 1024; i++) s_linkHash[i] = 0;
    s_numBlocks = s_numRanges = s_numLinks = 0;
    s_arenaUsed = s_arenaBase;
    s_stats.flushes++;
    rebuildPages(st);
}

void killRange(State& st, uint32_t lo, uint32_t hi) {
    bool any = false;
    for (uint32_t i = 0; i < s_numRanges; i++) {
        const Range& g = s_ranges[i];
        if (g.lo < hi && (uint32_t)g.lo + g.len > lo && !s_blocks[g.block].dead) {
            Block& b = s_blocks[g.block];
            b.dead = true;
            any = true;
            s_stats.blocksKilled++;
            s_table[b.start] = s_miss;
            s_hot[b.start] = 0;
            // Jumps linked to it go through the table from now on.
            b.code[0] = Enc::j((uint32_t)s_chain);
            b.code[1] = Enc::ori(Mips::Reg(V0), Mips::Reg(ZERO), b.start);
        }
    }
    if (!any) return;
    // The pages those blocks came from are marked again from the live ones.
    uint8_t touched[256] = {};
    uint32_t w = 0;
    for (uint32_t i = 0; i < s_numRanges; i++) {
        const Range g = s_ranges[i];
        if (!s_blocks[g.block].dead) {
            s_ranges[w++] = g;
            continue;
        }
        for (uint32_t p = g.lo >> 8; p <= ((uint32_t)g.lo + g.len - 1) >> 8; p++) {
            if (touched[p]) continue;
            touched[p] = 1;
            for (uint32_t k = 0; k < 32; k++) g_codeBits[p * 32 + k] = 0;
        }
    }
    s_numRanges = w;
    for (uint32_t i = 0; i < w; i++) {
        const Range& g = s_ranges[i];
        const uint32_t e = (uint32_t)g.lo + g.len;
        if (touched[g.lo >> 8] || touched[(e - 1) >> 8]) {
            for (uint32_t a = g.lo; a < e; a++) setBit(g_codeBits, a);
        }
    }
    rebuildPages(st);
    flushCache();
}

// A translated byte is about to change, or just did.
void written(State& st, uint32_t a) {
    if (!testBit(g_codeBits, a)) return;
    s_stats.invalidations++;
    if (testBit(s_written, a)) setBit(s_poisoned, a);
    setBit(s_written, a);
    const uint16_t t0 = clockTick();
    killRange(st, a, a + 1);
    s_stats.killTicks += (uint16_t)(clockTick() - t0);
}

uint32_t* compile(State& st, uint32_t start) {
    const uint16_t t0 = clockTick();
    Translator& t = s_tr;
    if (s_arenaUsed + c_maxInsns * 80 > Z80JIT_ARENA_WORDS || s_numBlocks >= c_maxBlocks ||
        s_numRanges + c_maxInsns + 32 > c_maxRanges || s_numLinks + c_maxInsns + 1 > c_maxLinks) {
        flushAll(st);
    }

    // Collect the trace.
    uint32_t pc = start, cycles = 0;
    uint16_t stack[8];
    int depth = 0;
    t.n = 0;
    while (t.n < c_maxInsns && cycles < c_maxCycles) {
        Insn in = decode(st.mem, pc);
        if (in.kind == K_NONE || pc + in.len > 0x10000) break;
        // A loop closes by jumping to its own block.
        bool seen = false;
        for (int i = 0; i < t.n; i++) seen = seen || t.ins[i].pc == pc;
        if (seen) break;
        const int i = t.n++;
        t.ins[i] = in;
        t.inlineRet[i] = false;
        if (in.kind == K_REPEAT) {
            // Runs in the dispatcher, after the block.
            t.ins[i].t = 0;
            t.ins[i].m1 = 0;
            break;
        }
        cycles += in.t;
        pc = in.next;
        if ((in.kind == K_JP && in.dyn) || in.kind == K_JPHL) break;
        if (in.kind == K_JP || in.kind == K_JR) {
            pc = in.imm;
        } else if (in.kind == K_CALL || in.kind == K_RST) {
            if (depth == 8) {
                for (int k = 1; k < 8; k++) stack[k - 1] = stack[k];
                depth--;
            }
            stack[depth++] = in.next;
            pc = in.imm;
        } else if (in.kind == K_RET) {
            if (depth == 0) break;
            pc = stack[--depth];
            t.inlineRet[i] = true;
            t.retTo[i] = pc;
        }
    }
    if (t.n == 0) {
        s_stats.compileFailed++;
        return nullptr;
    }
    const uint32_t end = pc;
    const int n = t.n;

    // Totals from each instruction to the end, and flags live after each.
    int32_t total = 0, totalR = 0;
    s_scan.n = 0;
    const Insn& last = t.ins[n - 1];
    const bool open = !((last.kind == K_JP && last.dyn) || last.kind == K_JPHL || last.kind == K_REPEAT ||
                        (last.kind == K_RET && !t.inlineRet[n - 1]));
    const uint8_t liveEnd = open ? exitLive(st.mem, end) : 0xff;
    uint8_t live = liveEnd;
    for (int i = n - 1; i >= 0; i--) {
        const Insn& in = t.ins[i];
        t.cycAfter[i] = total;
        t.rAfter[i] = totalR;
        total += in.t;
        totalR += in.m1;
        uint8_t r, w;
        flagsOf(in, r, w);
        t.liveExit[i] = 0;
        if (in.kind == K_JPCC || in.kind == K_JRCC || in.kind == K_DJNZ) {
            t.liveExit[i] = exitLive(st.mem, in.imm);
            live |= t.liveExit[i];
        } else if (in.kind == K_RETCC || in.kind == K_CALLCC || (in.kind == K_RET && t.inlineRet[i])) {
            live = 0xff;
        }
        t.liveAfter[i] = live;
        live = (live & ~w) | r;
#ifdef Z80JIT_ALL_FLAGS
        live = t.liveAfter[i] = 0xff;
#endif
        t.liveBefore[i] = live;
    }

    Emitter& e = t.e;
    e = Emitter();
    e.code = &s_arena[s_arenaUsed];
    t.mem = st.mem;
    t.st = &st;
    t.numStubs = 0;
    t.xCache = 0;
    t.pushesChecked = 0;
    for (int i = 0; i < 3; i++) t.r.pair[i] = {(uint8_t)i, true, false, false};
    t.r.f = {N_F, C_F, 0, false, false};

    e.addiu(rCYC, rCYC, -total);
    const uint32_t budget = e.bltz(rCYC);
    if (s_countR) e.addiu(rR, rR, totalR);
    bool more = true;
    for (int i = 0; i < n && more; i++) {
        t.cur = i;
        more = t.insn();
    }
    if (more) {
        t.canonical(t.r, liveEnd);
        t.jumpTo(end);
    }
    e.patch(budget, e.here());
    e.addiu(rCYC, rCYC, total);
    t.leave(start, EXIT_BUDGET);
    t.emitStubs();
    e.here();

    uint32_t* const code = &s_arena[s_arenaUsed];
    s_arenaUsed += (e.pos + 3) & ~3u;
    s_stats.codeWords += e.pos;
    s_stats.compiled++;

    const uint32_t id = s_numBlocks++;
    s_blocks[id] = {(uint16_t)start, false, code};
    auto cover = [&](uint32_t lo, uint32_t len) {
        if (!len) return;
        if (s_numRanges) {
            Range& p = s_ranges[s_numRanges - 1];
            if (p.block == id && p.lo + p.len == lo) {
                p.len += len;
                goto mark;
            }
        }
        s_ranges[s_numRanges++] = {(uint16_t)lo, (uint16_t)len, (uint16_t)id};
    mark:
        for (uint32_t a = lo; a < lo + len; a++) setBit(g_codeBits, a);
        for (uint32_t p = lo >> 8; p <= (lo + len - 1) >> 8; p++) {
            st.map8[p] |= PAGE_CODE;
            st.map16[p] |= PAGE_CODE;
            st.map16[(p - 1) & 0xff] |= PAGE_CODE;
        }
    };
    for (int i = 0; i < n; i++) cover(t.ins[i].pc, t.ins[i].len - (t.ins[i].dyn ? t.ins[i].immLen : 0));
    for (int i = 0; i < s_scan.n; i++) cover(s_scan.lo[i], s_scan.len[i]);

#ifdef Z80JIT_DUMP
    if (start == Z80JIT_DUMP) {
        for (uint32_t i = 0; i < e.pos; i++) printf("W %08x\n", code[i]);
        printf("END n=%d words=%u\n", n, e.pos);
    }
#endif
    s_table[start] = code;
    for (uint32_t i = s_linkHash[start & 1023]; i; i = s_links[i - 1].next) {
        const Link& l = s_links[i - 1];
        if (l.target == start) *l.site = Enc::j((uint32_t)code);
    }
    flushCache();
    s_stats.compileTicks += (uint16_t)(clockTick() - t0);
    return code;
}

// LDIR, LDDR, CPIR and CPDR at st.pc, for as many rounds as the budget allows.
// Stops before a store that needs the interpreter.
bool repeat(State& st, uint32_t limit) {
    uint8_t* const mem = st.mem;
    const uint32_t op = mem[(st.pc + 1) & 0xffff];
    const uint32_t step = (op & 8) ? 0xffff : 1;
    uint32_t hl = st.hl, de = st.de, bc = st.bc, cyc = st.cycles, rounds = 0;
    const uint32_t a = st.af >> 8;
    uint32_t f = st.af & 0xff;
    bool slow = false, done = false;
    if (op & 2) {
        // OTIR and OTDR.
        uint32_t v = 0;
        while ((int32_t)(limit - cyc) > 0) {
            bc = (bc & 0xff) | ((bc - 0x100) & 0xff00);
            v = mem[hl];
            s_request = JBus::out(st, bc, v, cyc + 16);
            hl = (hl + step) & 0xffff;
            rounds++;
            cyc += 21;
            if (!(bc >> 8)) {
                cyc -= 5;
                done = true;
            }
            if (done || s_request) break;
        }
        if (rounds) {
            const uint32_t b = bc >> 8, k = v + (hl & 0xff);
            f = g_sz[b] | ((v >> 6) & NF) | (k > 0xff ? (HF | CF) : 0) | (g_szp[(k & 7) ^ b] & PF);
        }
    } else if (!(op & 1)) {
        uint32_t v = 0;
        while ((int32_t)(limit - cyc) > 0) {
            // As many bytes as share a page, a budget and the count.
            if (st.map8[de >> 8]) {
                if ((st.map8[de >> 8] & PAGE_SLOW) || testBit(g_codeBits, de)) {
                    slow = true;
                    break;
                }
                v = mem[hl];
                mem[de] = v;
                hl = (hl + step) & 0xffff;
                de = (de + step) & 0xffff;
                bc = (bc - 1) & 0xffff;
                rounds++;
                cyc += 21;
            } else {
                uint32_t k = (limit - cyc + 20) / 21;
                const uint32_t left = bc ? bc : 0x10000;
                if (k > left) k = left;
                const uint32_t roomD = step == 1 ? 0x100 - (de & 0xff) : (de & 0xff) + 1;
                if (k > roomD) k = roomD;
                const uint32_t roomS = step == 1 ? 0x10000 - hl : hl + 1;
                if (k > roomS) k = roomS;
                rounds += k;
                cyc += k * 21;
                bc = (bc - k) & 0xffff;
                const uint8_t* s = mem + hl;
                uint8_t* d = mem + de;
                if (step == 1) {
                    hl = (hl + k) & 0xffff;
                    de = (de + k) & 0xffff;
                    const uint8_t* const e8 = s + (k & ~7u);
                    while (s != e8) {
                        d[0] = s[0], d[1] = s[1], d[2] = s[2], d[3] = s[3];
                        d[4] = s[4], d[5] = s[5], d[6] = s[6], d[7] = s[7];
                        s += 8, d += 8;
                    }
                    for (k &= 7; k; k--) *d++ = *s++;
                    v = d[-1];
                } else {
                    hl = (hl - k) & 0xffff;
                    de = (de - k) & 0xffff;
                    for (; k; k--) *d-- = *s--;
                    v = d[1];
                }
            }
            if (!bc) {
                cyc -= 5;
                done = true;
                break;
            }
        }
        if (rounds) {
            v += a;
            f = (f & (SF | ZF | CF)) | (v & XF) | ((v << 4) & YF) | (bc ? PF : 0);
        }
        st.de = de;
    } else {
        while ((int32_t)(limit - cyc) > 0) {
            const uint32_t v = mem[hl];
            const uint32_t res = (a - v) & 0xff;
            hl = (hl + step) & 0xffff;
            bc = (bc - 1) & 0xffff;
            rounds++;
            cyc += 21;
            const uint32_t h = (a ^ v ^ res) & HF;
            const uint32_t n = res - (h >> 4);
            f = (f & CF) | NF | (g_sz[res] & (SF | ZF)) | h | (n & XF) | ((n << 4) & YF) | (bc ? PF : 0);
            if (!bc || !res) {
                cyc -= 5;
                done = true;
                break;
            }
        }
    }
    st.hl = hl;
    st.bc = bc;
    st.af = (a << 8) | f;
    st.cycles = cyc;
    st.r = (st.r & 0x80) | ((st.r + rounds * 2) & 0x7f);
    if (done) st.pc += 2;
    return !slow;
}

template <bool BlockMode>
Stop interpret(State& st, uint32_t budget) {
    const Stop w = z80::run<BlockMode, true, JBus>(st, budget);
    if (w == Stop::Smc) {
        const uint32_t a = st.dirty - 1, n = st.dirtyLen;
        written(st, a);
        if (n == 2) written(st, (a + 1) & 0xffff);
        return Stop::Budget;
    }
    if (st.usesR && !s_countR) {
        s_countR = true;
        flushAll(st);
    }
    return w;
}

}  // namespace

void z80jit::init(State& st) {
    for (uint32_t i = 0; i < 2048; i++) {
        const uint32_t a = i & 0xff, f = ((i >> 8) & (CF | NF)) | ((i & 0x400) ? HF : 0);
        uint32_t corr = 0, c = f & CF;
        if ((f & HF) || (a & 0xf) > 9) corr = 6;
        if (c || a > 0x99) {
            corr |= 0x60;
            c = CF;
        }
        const uint32_t v = ((f & NF) ? a - corr : a + corr) & 0xff;
        s_daa[i] = (v << 8) | g_szp[v] | c | (f & NF) | ((a ^ v) & HF);
    }
    for (uint32_t i = 0; i < 256; i++) {
        st.szp[i] = g_szp[i];
        st.map8[i] = st.map16[i] = 0;
    }
    s_countR = st.usesR;
    emitTrampolines();
    flushAll(st);
    s_stats = {};
    flushCache();
}

#ifdef Z80JIT_HOST
uint8_t z80jit::liveFlags(const State& st) { return scanLive(st.mem, st.pc, 6, 100, false); }
#endif

const z80jit::Stats& z80jit::stats() { return s_stats; }

void z80jit::setSlowPage(State& st, uint32_t page, bool slow) {
    st.map8[page] = (st.map8[page] & ~PAGE_SLOW) | (slow ? PAGE_SLOW : 0);
    st.map16[page] = st.map8[page] | st.map8[(page + 1) & 0xff];
    st.map16[(page - 1) & 0xff] = st.map8[(page - 1) & 0xff] | st.map8[page];
}

void z80jit::invalidateRange(State& st, uint32_t lo, uint32_t hi) {
    killRange(st, lo, hi);
    for (uint32_t a = lo; a < hi; a++) s_hot[a] = 0;
}

void z80jit::allowTranslations(uint32_t blocks) { s_allowed = blocks; }

Stop z80jit::run(State& st, uint32_t budget) {
    const uint32_t limit = st.cycles + budget;
    if (st.halted) return Stop::Halt;
    while ((int32_t)(limit - st.cycles) > 0) {
        const uint32_t pc = st.pc;
        uint32_t* b = s_table[pc];
        if (b == s_miss) {
            uint32_t h = s_hot[pc];
            if (h != c_noTranslate) {
                // A start inside translated code is where an interrupt or a
                // slow exit resumed, and mostly not worth a block of its own.
                const bool covered = testBit(g_codeBits, pc);
                if (h < c_thresholdCovered) s_hot[pc] = ++h;
                if (h >= (covered ? c_thresholdCovered : c_threshold) && s_allowed) {
                    s_allowed--;
                    s_hot[pc] = 0;
                    b = compile(st, pc);
                    if (!b) s_hot[pc] = h = c_noTranslate;
                }
            }
            if (!b || b == s_miss) {
                Stop w;
                if (h == c_noTranslate) {
                    s_stats.singleSteps++;
                    w = interpret<false>(st, 1);
                } else {
                    s_stats.interpBlocks++;
                    const uint32_t c0 = st.cycles;
                    w = interpret<true>(st, limit - st.cycles);
                    s_stats.interpCycles += st.cycles - c0;
                }
                if (w != Stop::Budget) return w;
                continue;
            }
        }
        st.eiShadow = 0;
        st.budget = (int32_t)(limit - st.cycles);
        st.limit = limit;
#ifdef Z80JIT_HOST
        hostEnter(s_enter, (uint32_t)b, (uint32_t)&st);
#else
        ((void (*)(uint32_t*, State*))s_enter)(b, &st);
#endif
        st.cycles = limit - (uint32_t)st.budget;
        switch (st.reason) {
            case EXIT_CHAIN:
                s_stats.exitsChain++;
                break;
            case EXIT_REQUEST:
                return Stop::Request;
            case EXIT_BUDGET: {
                // The rest of the budget is shorter than the block.
                s_stats.exitsBudget++;
                const uint32_t c0 = st.cycles;
                const Stop w = interpret<false>(st, limit - st.cycles);
                s_stats.interpCycles += st.cycles - c0;
                if (w != Stop::Budget) return w;
                break;
            }
            case EXIT_REPEAT:
                s_stats.exitsRepeat++;
                if (repeat(st, limit)) {
                    if (!s_request) break;
                    s_request = false;
                    return Stop::Request;
                }
                [[fallthrough]];
            case EXIT_SLOW: {
                s_stats.exitsSlow++;
                const Stop w = interpret<false>(st, 1);
                if (w != Stop::Budget) return w;
                break;
            }
        }
    }
    return Stop::Budget;
}
