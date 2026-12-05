# SigForge v1.1 (Flipper Zero — Momentum Firmware)

A full-fledged on-device **Sub-GHz & Infrared Signal Reverse-Engineering Toolkit** for 100% stock Flipper Zero hardware (no external modules required).

Capture live **Sub-GHz RAW** or **38 kHz IR** bursts directly inside SigForge (including one-tap **A→B Auto-Diff** mode), or load any `.sub` / `.ir` file from your SD card—then inspect waveforms with time calipers, pulse histograms, multi-frame decoders, checksum/entropy heuristics, 2-capture diffs, and an interactive **Bit-Flip Forge** exporter.

## Features in v1.1
- **Live Sub-GHz RAW Capture + `A→B Auto-Diff` (`CC1101` Async RX):**
  - Tune across 6 ISM bands (`315.0`, `390.0`, `433.42`, `433.92`, `868.35`, `915.0 MHz`) and 4 modulations (`AM650`, `AM270`, `FM238`, `FM476`).
  - Real-time **RSSI meter bar + adjustable Squelch (`-86..-40 dBm`)** filters out OOK background static cleanly (plus **Hold OK** manual gate override for weak signals).
  - **`A→B Auto-Diff` mode** captures two consecutive presses into Slot A and Slot B and jumps straight into **`DIFF`** for an instant static vs. counter vs. rolling-code verdict!
  - Save any live RF or IR capture as a standard Flipper RAW `.sub` / `.ir` file in `/ext/apps_data/sigforge/captures/`.
- **`WAVE` — Zoomable Oscilloscope + Time Calipers:** Step pulse-by-pulse (`5..400 µs/px`), drop a reference marker (**Hold Left**) to measure exact **`Δt` in µs & `TE` multiples**, and cycle buttons inside multi-signal `.ir` files.
- **`HIST` — 16-Bin Pulse-Width Histogram & `TE` Estimator:** Filters `ALL` / `HI` / `LO`, detects Short/Long/Sync clusters, computes `L/S` ratio, counts repeat frames, and auto-classifies modulation (`PWM`, `PPM`, `MANCH`, `OOK`).
- **`BITS` — Multi-Frame Decoder, Entropy & Checksum Hunter:**
  - Auto or manual decoder (`AUTO`, `PWM`, `PPM`, `MANCH`, `OOK`), polarity invert (`0↔1`), `MSB/LSB` byte order, and **Frame Selector (`Hold Right`)** to inspect individual frames in a multi-frame burst.
  - Built-in **Entropy Score (`LOW`/`MED`/`HIGH`)** + automatic checksum hunter (**NEC Inv-Byte**, **CRC-8 `0x07`**, **CRC-8 `0x31`**, **XOR-8**, **SUM-8**, **Nibble-XOR4**).
- **`DIFF` — 2-Capture Side-by-Side Bit & Timing Diff (`Slot A` vs `Slot B`):** Visual aligned bit comparison with `^` diff markers, Hamming distance, similarity %, `TE` delta, and security verdict (`STATIC CODE`, `FIXED ID + CMD/CTR`, `MUTATING / CHECKSUM`, `ROLLING / HIGH ENTROPY!`).
- **`FORGE` — Interactive Bit-Flip Workbench & `.sub`/`.ir` Exporter:** Flip any decoded bit (`0↔1`), preview updated hex & `*` change markers live, and synthesize a clean Flipper-ready mutated `.sub` / `.ir` file to `/ext/apps_data/sigforge/forged/` using the original signal's measured `TE`, sync preamble, and modulation.
- **Report Exporter:** Writes full timestamped analysis & diff reports to `/ext/apps_data/sigforge/reports/sf_YYYYMMDD_HHMMSS.txt`.

## Controls

| View | Up / Down | Left / Right | OK (Short) | Hold Actions |
| :--- | :--- | :--- | :--- | :--- |
| **Hub** | Navigate menu | — | Open / Capture / Export | **Hold Back:** Exit |
| **Live RF** | Squelch (`±2 dBm`) | Frequency (`315..915 MHz`) | Toggle `A→B Auto-Diff` | **Hold Up:** Mod (`AM650`/`AM270`/`FM238`/`FM476`) · **Hold OK:** Manual Gate |
| **Live IR** | — | — | Toggle `A→B Auto-Diff` | **Back:** Cancel |
| **WAVE** | Zoom (`5..400 µs/px`) | Step pulse cursor | Next tab (`HIST`) | **Hold Left:** Caliper Mark · **Hold Up:** Next `.ir` sig · **Hold OK:** A↔B |
| **HIST** | Filter (`ALL`/`HI`/`LO`) | Inspect specific bin | Next tab (`BITS`) | **Hold OK:** Slot A↔B |
| **BITS** | Switch decoder | Scroll bits (`±8`) | Next tab (`DIFF`) | **Hold Up:** Invert · **Hold Down:** MSB↔LSB · **Hold Right:** Frame · **Hold OK:** A↔B |
| **DIFF** | Switch decoder (A & B) | Scroll diff bits (`±8`) | Next tab (`FORGE`) | **Hold OK:** Export Report to SD |
| **FORGE** | Flip bit (`0↔1`) | Move bit cursor | Next tab (`WAVE`) | **Hold Left:** Reset bits · **Hold OK:** Export Forged `.sub`/`.ir` |

*(Short **Back** from any screen returns to the Hub.)*

## Install on Flipper Zero
Copy `sigforge.fap` to your Flipper Zero's SD card at:
```text
/ext/apps/Tools/sigforge.fap
```
