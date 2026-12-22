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
#include <stdio.h>
#include <stdlib.h>

// Runs generated MIPS I code on the host (built with -m32, so addresses are
// host addresses). It stops on what an R3000 would get wrong: reading a register
// in the delay slot of its load, a branch in a delay slot, an unaligned access.

struct Mips {
    uint32_t r[32] = {};
    uint64_t count = 0;
    uint64_t loads = 0, stores = 0;
    // Addresses that stand for C functions, called with the four argument
    // registers. Whatever a C function may overwrite is then garbage.
    const uint32_t* calls = nullptr;
    int numCalls = 0;

    [[noreturn]] void die(uint32_t pc, const char* why) {
        fprintf(stderr, "MIPS: %s at %08x (%08x)\n", why, pc, *(uint32_t*)pc);
        abort();
    }

    void run(uint32_t entry, uint32_t a0, uint32_t a1) {
        const uint32_t c_return = 0xfffffff0;
        r[4] = a0;
        r[5] = a1;
        r[31] = c_return;
        alignas(8) static uint8_t stack[256];
        const uint32_t sp = r[29] = (uint32_t)(stack + 128);
        uint32_t pc = entry, npc = pc + 4;
        int pending = 0;  // load in flight
        uint32_t pendingValue = 0;
        bool slot = false;
        while (pc != c_return) {
            if (pc >= (uint32_t)calls && pc < (uint32_t)(calls + numCalls)) {
                if (pending) die(r[31] - 8, "load before a call");
                typedef uint32_t (*Function)(uint32_t, uint32_t, uint32_t, uint32_t);
                const uint32_t v = ((Function)*(const uint32_t*)pc)(r[4], r[5], r[6], r[7]);
                for (int i = 1; i < 16; i++) r[i] = 0xdeadbe00 + i;
                r[24] = r[25] = 0xdeadbeef;
                for (uint32_t i = 0; i < 4; i++) ((uint32_t*)r[29])[i] = 0xdeadbeef;
                r[2] = v;
                pc = r[31];
                npc = pc + 4;
                slot = false;
                continue;
            }
            const uint32_t w = *(uint32_t*)pc;
            const uint32_t op = w >> 26, rs = (w >> 21) & 31, rt = (w >> 16) & 31, rd = (w >> 11) & 31;
            const uint32_t sa = (w >> 6) & 31, fn = w & 63;
            const int32_t imm = (int16_t)w;
            uint32_t next = npc + 4;
            int load = 0, dst = 0;
            uint32_t value = 0, loadValue = 0;
            bool isBranch = false;
            const bool readsRt = op == 0 || op == 4 || op == 5 || op >= 40;
            if (pending && (rs == (uint32_t)pending || (readsRt && rt == (uint32_t)pending)) && op != 2 && op != 3 && op != 15 &&
                !(op == 0 && fn < 4 && rt != (uint32_t)pending)) {
                die(pc, "load delay");
            }
            const uint32_t s = r[rs], t = r[rt], ea = s + imm;
            auto branch = [&](bool taken) {
                isBranch = true;
                if (taken) next = pc + 4 + (imm << 2);
            };
            switch (op) {
                case 0:
                    dst = rd;
                    switch (fn) {
                        case 0: value = t << sa; break;
                        case 2: value = t >> sa; break;
                        case 3: value = (int32_t)t >> sa; break;
                        case 6: value = t >> (s & 31); break;
                        case 8: isBranch = true; next = s; dst = 0; break;
                        case 33: value = s + t; break;
                        case 35: value = s - t; break;
                        case 36: value = s & t; break;
                        case 37: value = s | t; break;
                        case 38: value = s ^ t; break;
                        case 39: value = ~(s | t); break;
                        case 43: value = s < t; break;
                        default: die(pc, "unknown function");
                    }
                    break;
                case 1:
                    if (rt == 0) branch((int32_t)s < 0);
                    else if (rt == 1) branch((int32_t)s >= 0);
                    else die(pc, "unknown regimm");
                    break;
                case 2: isBranch = true; next = (pc & 0xf0000000) | ((w & 0x3ffffff) << 2); break;
                case 3:
                    isBranch = true;
                    next = (pc & 0xf0000000) | ((w & 0x3ffffff) << 2);
                    dst = 31;
                    value = pc + 8;
                    break;
                case 4: branch(s == t); break;
                case 5: branch(s != t); break;
                case 9: dst = rt; value = s + imm; break;
                case 11: dst = rt; value = s < (uint32_t)imm; break;
                case 12: dst = rt; value = s & (w & 0xffff); break;
                case 13: dst = rt; value = s | (w & 0xffff); break;
                case 14: dst = rt; value = s ^ (w & 0xffff); break;
                case 15: dst = rt; value = w << 16; break;
                case 35: if (ea & 3) die(pc, "unaligned"); load = rt; loadValue = *(uint32_t*)ea; break;
                case 36: load = rt; loadValue = *(uint8_t*)ea; break;
                case 37: if (ea & 1) die(pc, "unaligned"); load = rt; loadValue = *(uint16_t*)ea; break;
                case 40: *(uint8_t*)ea = t; stores++; break;
                case 41: if (ea & 1) die(pc, "unaligned"); *(uint16_t*)ea = t; stores++; break;
                case 43: if (ea & 3) die(pc, "unaligned"); *(uint32_t*)ea = t; stores++; break;
                default: die(pc, "unknown opcode");
            }
            if (isBranch && slot) die(pc, "branch in delay slot");
            slot = isBranch;
            if (pending) r[pending] = pendingValue;
            if (dst) r[dst] = value;
            pending = load;
            pendingValue = loadValue;
            if (load) loads++;
            pc = npc;
            npc = next;
            count++;
        }
        if (pending) r[pending] = pendingValue;
        if (r[29] != sp) die(entry, "stack pointer");
    }
};
