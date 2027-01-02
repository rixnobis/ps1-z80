TARGET = sms
TYPE = ps-exe

SRCS = \
main.cpp \
sms.cpp \
psg.cpp \
smsjit.cpp \
../z80/z80.cpp \

CPPFLAGS += -I. -I.. -I../nugget -I../z80
CXXFLAGS = -std=c++20
CPPFLAGS += -O3 $(EXTRA)

include ../nugget/psyqo/psyqo.mk

# The game is Scorched by Haroldo de Oliveira Pinheiro (haroldo-ok/scorched-sms),
# MIT, 48K, no mapper, PSG sound. Fetched at build time, not kept in this tree.
SCORCHED_URL = https://github.com/haroldo-ok/scorched-sms/releases/download/v1.1.0/scorched-sms.v1.1.0.sms
SCORCHED_SHA = 2b3d393edd1c5d7803eb028484724bcc98e17a82adb8cc0bd3f034292d0f1087

scorched.sms:
	curl -sSLf -o $@.tmp $(SCORCHED_URL)
	echo "$(SCORCHED_SHA)  $@.tmp" | sha256sum -c -
	mv $@.tmp $@

game.h: scorched.sms
	xxd -i -n c_rom $< | sed 's/^unsigned char/static const unsigned char/; s/^unsigned int/static const unsigned/' > $@

main.o main.dep: game.h
