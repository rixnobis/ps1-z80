# Host-side checks. "make check" runs them all.
OUT = out
CXXFLAGS = -std=c++20 -Wall -O2 -fno-exceptions -fno-rtti -I.. -I../z80 -I../nugget
JITBUS = -DZ80JIT_HOST -DZ80JIT_BUS_HEADER='"bench/testbus.hh"' -DZ80JIT_BUS=TestBus
Z80 = ../z80/z80.hh ../z80/z80.cpp ../bench/testbus.hh
# The recompiler needs 32-bit pointers, and no 32-bit libstdc++.
CC32 = gcc -m32 -no-pie -nostdinc++ -x c++

all: $(OUT)/interp $(OUT)/tstates $(OUT)/jit $(OUT)/zx $(OUT)/sms

$(OUT)/interp: interp.cpp $(Z80)
	@mkdir -p $(OUT)
	$(CXX) $(CXXFLAGS) -o $@ interp.cpp ../z80/z80.cpp
$(OUT)/tstates: tstates.cpp $(Z80)
	@mkdir -p $(OUT)
	$(CXX) $(CXXFLAGS) -o $@ tstates.cpp ../z80/z80.cpp
$(OUT)/jit: jit.cpp mips.hh ../z80/z80jit.cpp ../z80/z80jit.hh $(Z80)
	@mkdir -p $(OUT)
	$(CC32) $(CXXFLAGS) $(JITBUS) -o $@ jit.cpp ../z80/z80jit.cpp ../z80/z80.cpp
$(OUT)/zx: zx.cpp ../spectrum/spectrum.cpp ../spectrum/spectrum.hh $(Z80)
	@mkdir -p $(OUT)
	$(CXX) $(CXXFLAGS) -I../z80 -o $@ zx.cpp ../spectrum/spectrum.cpp ../z80/z80.cpp
$(OUT)/sms: sms.cpp ../sms/sms.cpp ../sms/sms.hh ../sms/psg.hh $(Z80)
	@mkdir -p $(OUT)
	$(CXX) $(CXXFLAGS) -I../z80 -o $@ sms.cpp ../sms/sms.cpp ../z80/z80.cpp

check: all
	$(OUT)/tstates ../tests/tstates.txt
	$(OUT)/interp ../tests/z80doc.bin
	$(OUT)/jit ../tests/z80doc.bin
	$(OUT)/jit game ../game/game.bin
	$(OUT)/jit fuzz 1 20000

.PHONY: all check
