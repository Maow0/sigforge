# SigForge v1.0 (Flipper Zero — Momentum Firmware)

An on-device **Sub-GHz & Infrared Signal Reverse-Engineering Workbench** for 100% stock Flipper Zero hardware (no external modules required).

Load any `.sub` (RAW or parsed protocol) or `.ir` (RAW or parsed, including multi-signal remote files) from your SD card—or capture a live 38 kHz IR signal right inside the app—then inspect its microsecond waveform, pulse-width histogram, auto-decoded bitstream, and 2-capture **A vs B** security diff directly on the Flipper screen.

## Features
- **`WAVE` — Zoomable Microsecond Oscilloscope:** Step pulse-by-pulse (`+mark` / `-space` in µs), zoom from `5 µs/px` to `400 µs/px`, and cycle individual buttons inside multi-signal `.ir` files.
- **`HIST` — 16-Bin Pulse-Width Histogram & `TE` Estimator:** Filters `ALL` / `HIGH (Marks)` / `LOW (Spaces)`, detects Short/Long/Sync clusters, computes `L/S` ratio, counts repeat frames, and auto-classifies modulation (`PWM`, `PPM`, `MANCH`, `OOK`).
- **`BITS` — Multi-Mode Bitstream Decoder & Fingerprinter:** Auto or manual override (`AUTO`, `PWM`, `PPM`, `MANCH`, `OOK`), live bit polarity invert (`0↔1`), `MSB/LSB` byte order toggle, hex + scrollable binary output, NEC inverse-byte & XOR/SUM-8 checksum checks, and protocol fingerprint hints.
- **`DIFF` — 2-Capture Side-by-Side Bit & Timing Diff (`Slot A` vs `Slot B`):** Visual aligned bit comparison with `^` diff markers, Hamming distance, similarity %, `TE` delta, and security classification:
  - `STATIC CODE (Replayable)`
  - `FIXED ID + CMD/CTR`
  - `MUTATING / CHECKSUM`
  - `ROLLING / HIGH ENTROPY!`
- **Built-In Live IR RX + 3 Lab Demo Pairs:** Pre-loaded with PWM Static/Counter, Manchester Rolling/Avalanche, and NEC IR demo pairs so you can explore every view immediately—or browse `/ext/subghz`, `/ext/infrared`, and `/ext/apps_data/fluxmon/captures`.
- **Report Exporter:** Writes clean, timestamped analysis & diff reports to `/ext/apps_data/sigforge/reports/sf_YYYYMMDD_HHMMSS.txt`.

## Controls

| View | Up / Down | Left / Right | OK (Short) | Hold Actions |
| :--- | :--- | :--- | :--- | :--- |
| **Hub** | Navigate menu | — | Open view / Load / Export | **Hold Back:** Exit |
| **WAVE** | Zoom In / Out (`5..400 µs/px`) | Step pulse cursor | Next tab (`HIST`) | **Hold OK:** Slot A↔B · **Hold Up:** Next signal in `.ir` |
| **HIST** | Filter (`ALL`/`HI`/`LO`) | Inspect specific bin | Next tab (`BITS`) | **Hold OK:** Slot A↔B |
| **BITS** | Switch decoder (`AUTO`/`PWM`/`PPM`/`MANCH`/`OOK`) | Scroll bits (`±8`) | Next tab (`DIFF`) | **Hold Up:** Invert · **Hold Down:** MSB↔LSB · **Hold OK:** Slot A↔B |
| **DIFF** | Switch decoder on A & B | Scroll diff bits (`±8`) | Next tab (`WAVE`) | **Hold OK:** Export report to SD |

*(Short **Back** from any analysis screen returns to the Hub.)*

## Install on Flipper Zero
Copy `sigforge.fap` to your Flipper Zero's SD card at:
```text
/ext/apps/Tools/sigforge.fap
```
