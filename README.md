# VCS-FM1

Experimental VCS3-inspired synthesizer firmware for the M-VAVE FM-1 with modulation matrix and virtual joystick.

## New in v1.10.1

* The sound engine is based on the original EMS VCS 3 service schematics (PC boards A, B and C). It is a digital approximation.
* Eight sound presets on the **PRESET** knob; position 0 is your own patch.
* Starts silent, with an empty pin matrix.
* New [User Manual v1.10.1](docs/VCS3_FM-1_User_Manual_v1.10.1.pdf). Details and compatibility notes: [CHANGELOG](CHANGELOG.md).

## 📖 User Manual (PDF)

👉 **[Download the User Manual v1.10.1 (PDF)](https://github.com/DanielB2810/VCS-FM1/blob/main/docs/VCS3_FM-1_User_Manual_v1.10.1.pdf)**: quick start, controls, sound reference and the eight presets.

## Licence and source

MPL-2.0 (see [LICENSE](LICENSE)). The platform layer comes from [fm1-base](https://github.com/charlesvestal/fm1-base) (MPL-2.0), commit `f5e3afd`, with [felucca-bsp](https://github.com/hugelton/felucca-bsp) (MPL-2.0).

## Building

Copy `bsp/` and `assets/` from that fm1-base commit (with its submodules) into this folder, install the JieLi toolchain and AC79 SDK, then:

    mkdir app && cp -r app.c app.h fm1.toml words.tsv docs app/
    python3 tools/build.py app --release 1.10.1
