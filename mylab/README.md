# My Lab on the Paradise

Board adapter for the My Lab firmware (v1.0.00) on the Tamagotchi Paradise. The
Studio (src/mylab.js) puts it twice into free gaps of the user's own My Lab ROM
(0x40000 for the loader, 0x1F0000 for the game) and changes the places listed
there. Nothing of the My Lab firmware is part of this repository.

- `pdx.bin`: the adapter (position independent).
- `src/pdx.c`, `src/entry.S`: source.
  - panel init of the Paradise, turned by 90 degrees, window 128x128; the
    game's init right after the loader's skips the panel reset,
  - backlight off until the game shows its first picture (no white panel),
  - watchdogs fed in every wait (the loader's start is fast),
  - Paradise pins (SPI0 pin group, buttons, panel power, pulls),
  - C held for a second at switching on starts the flash app of the rescue
    start (0xFF0000), so the device can always be written over UART,
  - the frame push: the picture turned by us and sent line by line in the
    panel's own direction, from the next TE on (no tear but a little while the
    wheel moves the picture), the next line
    worked out while the DMA sends the one before. Wheel button opens the
    settings, kept in the sector 0xE00000 with the game's own flash routines:
    - SCREEN: CROP (middle 128 of the 160 lines), SCROLL (CROP moved with the
      wheel), FIT (128 x 102), SMOOTH (FIT with the pixels mixed), STRETCH
      (the whole picture on 128 x 128), ZOOM (between FIT and CROP, set with
      the wheel or in the settings),
    - BANDS around a smaller picture: BLACK, GREY, BLUE or AMBIENT (the
      picture's edge, darker),
    - BATTERY in a band, SOUND (off stops the game's sound timer 7), flash
      screen.
  - the wheel (P2.0/P2.1): its edges counted by the GPIO2 interrupt, whose
    vector in the game's PRAM the Studio points to entry +32.
  - PROGRAMS (switch PDX_APPS): the Paramix emulators the Studio placed in the
    free flash, listed at 0x1FF000 ("PXAP", count, per program flash offset
    and name). Starting one copies its 64 KB image into the PRAM and restarts,
    as the Paramix stub does; a program goes back with a restart (My Lab).

## Build

```
sh src/build.sh     # clang, ld.lld, llvm-objcopy -> pdx.bin
```

License: GNU GPL version 3 or later.
