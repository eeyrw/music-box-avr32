# Vendored UC3B DFP headers

This directory contains the device-family-pack headers needed to build the
firmware, copied from:

```text
Atmel Studio 7.0
  packs/atmel/UC3B_DFP/1.0.29/include/AT32UC3B0512
```

Contents:

```text
AT32UC3B0512/
├─ component-version.h       # pack version/build metadata
└─ avr32/
   ├─ io.h                   # part dispatch
   ├─ uc3b0512.h             # AT32UC3B0512 register map
   └─ *_*.h                  # peripheral register maps
```

The copy is intentionally minimal: only the headers used by this project.
It removes the build-time dependency on an external Atmel Studio DFP pack;
the AVR32 GCC toolchain (compiler/newlib) is still required.

The files retain their original Atmel copyright and BSD-style license headers.
