# Agent guide

The Valve Tester is an Arduino-based valve analyser, part of the open-hardware range from Perspective Amplification. This repository holds the hardware design only. The firmware ([ValveTesterFirmware](https://github.com/perspective-amplification/ValveTesterFirmware)) and the PC application ([ValveTesterSoftware](https://github.com/perspective-amplification/ValveTesterSoftware)) are separate repositories with their own licences.

Conventions shared by the Perspective Amplification hardware repositories are in the [hardware repository standard](https://github.com/perspective-amplification/standards/blob/main/hardware-repo-standard.md). It is written for pedals, so where it mentions pedals read "this analyser". The rules below are the essential ones and apply even if that document cannot be read.

## Layout

- `hardware/` - EasyEDA projects (`*.eprj`, `*.eprj2`)
- `mechanical/Analyser.dxf` - enclosure artwork
- `docs/reference/` - index of third-party documents

## Rules

- Treat `*.eprj`, `*.eprj2` and `*.dxf` as design sources. Do not edit them unless explicitly asked; `.eprj2` files are SQLite databases, so open them read-only.
- Do not invent component values, measurements or behaviour. Check the design files, and say when something is unverified.
- The analyser drives high voltages. Do not change protection, scaling or calibration-related design values unless explicitly asked, and say plainly which firmware and software constants (for example `hw_scaling.h` in ValveTesterSoftware) a hardware change would affect.
- Keep the serial protocol and scaling constants consistent between this design, the firmware and the software. Record compatibility in the README table.
- Do not commit third-party datasheets, manuals or service documents. Keep them ignored and list them in `docs/reference/README.md`.
- Use relative links, and keep images in `assets/` if any are added.
- Write in British English.
- The licence is CERN-OHL-S v2. Keep `LICENSE` unmodified and preserve copyright notices. Check the licence of any third-party material before adding it.
- Commit or push only when asked.
