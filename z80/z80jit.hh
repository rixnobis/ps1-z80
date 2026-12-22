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

#include "z80.hh"

// A Z80 to MIPS I translator. Code is interpreted until an entry point has been
// reached twice, then translated.
//
// Blocks are traces: a conditional transfer is a side exit and the other path
// continues inline, a JP, JR or CALL to a constant address is followed, and a RET
// that matches a CALL in the same trace continues inline after a check. Each
// block checks its T-states against the budget on entry, and a side exit refunds
// what it skips, so totals are exactly the interpreter's.
//
// Flags are kept as the operands of the instruction that set them, and are only
// turned into F where something reads them. What is live at an exit is found by
// looking at the code it leads to.
//
// A store first looks up its page. Pages without translated code cost nothing
// more. In the others, a store to a translated byte leaves before the instruction,
// for the interpreter to run it and the dispatcher to drop the blocks. An
// immediate operand that keeps being written is read at run time instead, so the
// common kind of self-modifying code stays translated.
//
// One known inexactness: a block that rewrites its own following code can leave
// flags wrong which the old code did not read and the new code does.

namespace z80jit {

struct Stats {
    uint32_t compiled;
    uint32_t compileFailed;
    uint32_t codeWords;
    uint32_t flushes;
    uint32_t invalidations;
    uint32_t blocksKilled;
    uint32_t exitsChain;
    uint32_t exitsBudget;
    uint32_t exitsSlow;
    uint32_t exitsRepeat;
    uint32_t interpBlocks;
    uint32_t interpCycles;
    uint32_t singleSteps;
    // In whatever Z80JIT_CLOCK counts, an expression of 16 bits.
    uint32_t compileTicks;
    uint32_t killTicks;
};

void init(z80::State& st);
z80::Stop run(z80::State& st, uint32_t budget);
const Stats& stats();
// How many blocks may be translated until the next call. Without one, any number.
void allowTranslations(uint32_t blocks);
#ifdef Z80JIT_HOST
// The bits of F that the code at st.pc can still read. The others may differ from
// the interpreter's.
uint8_t liveFlags(const z80::State& st);
// Makes every block return to the dispatcher.
extern bool g_noChain;
// Jumping to one of these stands for calling the function it points to: the bus's
// in(state, port, cycles) and out(state, port, value, cycles).
extern uint32_t g_busCall[2];
#endif
// Marks a 256-byte page as one whose stores must go through the bus.
void setSlowPage(z80::State& st, uint32_t page, bool slow);
// Drops translations of [lo, hi), for memory changed behind the CPU's back.
void invalidateRange(z80::State& st, uint32_t lo, uint32_t hi);

}  // namespace z80jit
