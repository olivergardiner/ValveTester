# ValveTester

Open hardware project for an Arduino valve analyser based on the work of the Valve Wizard: https://valvewizard.co.uk/analyser_mk2.html

## Companion projects

The analyser is controlled over USB serial by a PC application, and the Arduino runs its own firmware. These live in their own repositories, with their own (GPL) licences.

| Project | Contents | Tested with this hardware |
|---------|----------|---------------------------|
| [ValveTesterFirmware](https://github.com/perspective-amplification/ValveTesterFirmware) | Arduino firmware (PlatformIO) | *[Check: version]* |
| [ValveTesterSoftware](https://github.com/perspective-amplification/ValveTesterSoftware) | Valve Workbench, the Qt6 PC application | *[Check: version]* |

## Repository layout

| Path | Contents |
|------|----------|
| `hardware/` | EasyEDA projects: `ValveTester.eprj`, `AdapterBoard.eprj2` and the `TB-12AX7`, `TB-6SL7`, `TB-EL34` and `TB-EL84` projects *[Check: describe what each board is]* |
| `mechanical/` | `Analyser.dxf`, the enclosure artwork *[Check: confirm]* |
| `docs/reference/` | Index of third-party documents (the documents themselves are not committed) |

## Licence

Copyright (c) 2026 Oliver Gardiner.

This source describes Open Hardware and is licensed under the CERN-OHL-S v2. You may redistribute and modify it under the terms of the [CERN Open Hardware Licence Version 2 - Strongly Reciprocal](LICENSE).

This source is distributed WITHOUT ANY EXPRESS OR IMPLIED WARRANTY, INCLUDING OF MERCHANTABILITY, SATISFACTORY QUALITY AND FITNESS FOR A PARTICULAR PURPOSE. Please see the CERN-OHL-S v2 for applicable conditions.

Earlier revisions that were published under CC0 remain available under that licence.

The firmware and software are separate projects with their own licences.

Source location: https://github.com/perspective-amplification/ValveTester
