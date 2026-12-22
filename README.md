# ps1-z80

A Z80 on the PlayStation, built on [nugget](https://github.com/pcsx-redux/nugget) and PSYQo: an interpreter, and a
recompiler that translates Z80 code to MIPS as it runs. T-states are exact on both.

- `z80/`: the two cores. `z80.hh` is the interpreter, `z80jit.cpp` the recompiler.
- `bench/`: a PlayStation program that checks and times them.
- `game/`: a synthetic game frame in Z80 assembly (tile map, masked sprites, entities, collisions, blit), used as a
  workload. It assembles with sjasmplus.
- `host/`: the same checks on a PC. The generated MIPS code runs in a small R3000 interpreter there.
- `tests/`: [z80test](https://github.com/raxoft/z80test) by Patrik Rak (MIT, see `z80test-license.txt`), and T-states
  transcribed from Zilog's user manual.

```
git clone --recursive https://github.com/rixnobis/ps1-z80
(cd ps1-z80/game && sjasmplus --raw=game.bin game.asm)
make -C ps1-z80/bench
make -C ps1-z80/host check
```

`make check` needs a compiler that can build 32-bit x86 programs.

Not implemented: the internal WZ register and the dependence of SCF and CCF on the previous instruction, which only show
in the undocumented flag bits 3 and 5.
