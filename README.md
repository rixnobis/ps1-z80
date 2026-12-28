# ps1-z80

A Z80 on the PlayStation, built on [nugget](https://github.com/pcsx-redux/nugget) and PSYQo: an interpreter, and a
recompiler that translates Z80 code to MIPS as it runs. T-states are exact on both. On top of the cores there is a
ZX Spectrum 48K and a Sega Master System, each playing a real game with a pad, picture and sound on a console.

- `z80/`: the two cores. `z80.hh` is the interpreter, `z80jit.cpp` the recompiler.
- `bench/`: a PlayStation program that checks and times them.
- `game/`: a synthetic game frame in Z80 assembly (tile map, masked sprites, entities, collisions, blit), used as a
  workload. It assembles with sjasmplus.
- `sms/`: a Sega Master System. `sms.{hh,cpp}` is the machine (VDP mode 4, PSG, controller ports), `smsjit.cpp` puts the recompiler on its bus, `psg.{hh,cpp}` is the sound, `main.cpp` the PlayStation program. `host/sms` draws its screen on a PC.
- `spectrum/`: a ZX Spectrum 48K. `spectrum.{hh,cpp}` is the machine (ULA port, Kempston, a ROM-free tape loader),
  `zxjit.cpp` puts the recompiler on its bus, `sound.{hh,cpp}` turns the beeper into an SPU voice, and `main.cpp` is
  the PlayStation program: picture, border, sound and pad.
- `host/`: the same checks on a PC. The generated MIPS code runs in a small R3000 interpreter there. `host/zx` runs a
  Spectrum program and reports which ROM addresses it touches and what the screen looks like.
- `tests/`: [z80test](https://github.com/raxoft/z80test) by Patrik Rak (MIT, see `tests/z80test-license.txt`), and
  T-states transcribed from Zilog's user manual.

## The cores

```
git clone --recursive https://github.com/rixnobis/ps1-z80
(cd ps1-z80/game && sjasmplus --raw=game.bin game.asm)
make -C ps1-z80/bench
make -C ps1-z80/host check
```

`make check` needs a compiler that can build 32-bit x86 programs. Not implemented: the internal WZ register and the
dependence of SCF and CCF on the previous instruction, which only show in the undocumented flag bits 3 and 5.

On a SCPH-1001 the recompiler runs the z80test documented-flags suite at 17 MHz and a game-shaped frame at 27 MHz; the
interpreter, 3.4 and 5 MHz. The Z80 in a Spectrum is 3.5 MHz.

clangd works without setting anything up: `compile_flags.txt` and `.clangd` have the flags. It needs the submodules,
`mipsel-none-elf-g++` on `PATH` (a link to `mipsel-linux-gnu-g++` with that name will do),
and an editor that passes `--query-driver=**/mipsel-*-g*` to clangd, as `.vscode/` does. Three files
include a header that `make` generates, from the test and game images, and `host/jit.cpp` needs the headers of a 32-bit C library.

## The Spectrum

```
make -C ps1-z80/spectrum
```

`spectrum.ps-exe` boots a 48K Spectrum, loads a game and plays it: 256x192 of picture drawn as a 4bpp texture of the
screen with one CLUT per attribute, the border from the port FEh writes, the beeper through a looping SPU voice, and the
pad as a Kempston joystick (the D-pad and cross) plus a few keys for the menu (start presses 2 to begin, select ends a
game). The guest is paced to 50 Hz off the hblank counter.

The game is [Black Star](https://www.usebox.net/jjm/blackstar/) by Juan J. Martinez, a 48K beeper shoot-'em-up released
under the MIT licence. It brings its own interrupt handler, keyboard scan and font, so it runs with no ZX Spectrum ROM
at all; the loader in `spectrum.cpp` carries out its BASIC loader directly. The build fetches the tape from usebox.net
and checks its SHA-256; it is not kept in this tree. To play a different game, point the Makefile at another 48K tape
whose loader is the usual `CLEAR` / `LOAD ""CODE` / `RANDOMIZE USR` and which does not depend on the ROM.

Not modelled: contended memory, the floating bus, the 128K banks and AY chip, tape audio.

## The Master System

```
make -C ps1-z80/sms
```

`sms.ps-exe` runs a 48K Master System at 60 Hz, one guest frame per display frame.
The VDP's mode-4 screen is drawn from a 4bpp texture of its 512 patterns, kept in
up to four flip copies and re-uploaded only where VRAM changed; a register written
mid-screen splits the picture there. CRAM is the CLUT, read once per frame. Sprites and the in-front background tiles draw
over it. The SN76489 plays on four looping SPU voices (three squares and the noise
shift register). The pad is a standard controller on port 1; the console PAUSE
button is mapped to Start.

The game is [Scorched](https://github.com/haroldo-ok/scorched-sms) by Haroldo de
Oliveira Pinheiro, an artillery game under the MIT licence, 48K with no bank
switching. The build fetches it and checks its SHA-256; it is not kept in this
tree. Another 48K no-mapper .sms can be dropped in by pointing the Makefile at it.

Not modelled: bank switching, sprite zoom, sprite collision, the FM chip, the
light phaser.
