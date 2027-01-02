TARGET = spectrum
TYPE = ps-exe

SRCS = \
main.cpp \
spectrum.cpp \
sound.cpp \
zxjit.cpp \
../z80/z80.cpp \

CPPFLAGS += -I. -I.. -I../nugget -I../z80
CXXFLAGS = -std=c++20
CPPFLAGS += -O3 $(EXTRA)

include ../nugget/psyqo/psyqo.mk

# The game is Black Star by Juan J. Martinez (usebox.net), MIT licensed. It is
# fetched at build time, not kept in this tree. It brings its own interrupt
# handler, keyboard scan and font, so it runs with no ZX Spectrum ROM.
BLACKSTAR_URL = https://www.usebox.net/jjm/blackstar/blackstar.zip
BLACKSTAR_TAP_SHA = c6494c5fa5d045ce17866846cdd654bd61a337d8070d84330dcd18d5d060198d

blackstr.tap:
	curl -sSLf -o blackstar.zip $(BLACKSTAR_URL)
	unzip -oj blackstar.zip blackstar/blackstr.tap blackstar/README.txt
	mv blackstr.tap $@.tmp
	echo "$(BLACKSTAR_TAP_SHA)  $@.tmp" | sha256sum -c -
	mv $@.tmp $@

game.h: blackstr.tap
	xxd -i -n c_tap $< | sed 's/^unsigned char/static const unsigned char/; s/^unsigned int/static const unsigned/' > $@

main.o main.dep: game.h
