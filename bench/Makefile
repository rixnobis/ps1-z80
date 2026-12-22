TARGET = z80bench
TYPE = ps-exe

SRCS = \
z80bench.cpp \
../z80/z80.cpp \

ifneq ($(NOJIT),1)
SRCS += ../z80/z80jit.cpp
else
CPPFLAGS += -DNOJIT
endif

CPPFLAGS += -I. -I../nugget -I../z80
CXXFLAGS = -std=c++20
CPPFLAGS += -O3 $(EXTRA)
CPPFLAGS += -DZ80JIT_BUS_HEADER='"testbus.hh"' -DZ80JIT_BUS=TestBus

include ../nugget/psyqo/psyqo.mk

gen/images.h: ../tests/z80doc.bin ../tests/z80full.bin ../game/game.bin
	mkdir -p gen
	(for n in $^; do xxd -i -n c_$$(basename $$n .bin) $$n | sed 's/^unsigned char/static const unsigned char/; s/^unsigned int/static const unsigned/'; done) > $@

z80bench.o z80bench.dep: gen/images.h
