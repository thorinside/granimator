# Granimator

Stereo granular motion effect plug-in for the Expert Sleepers disting NT.

- **Community GUID:** `ThG8` (`NT_MULTICHAR('T', 'h', 'G', '8')`)
- **API Baseline:** `distingNT_API` v13 (submodule pinned to `f440d20c2a96a9ca43892c7418a1d8185ad47eb5`, tag `v1.18.0`, compatible with `nt_emu` / `DistingNT-2.0.0`)
- **Category:** Stereo Audio Effect (`kNT_tagEffect`)

## Controls and Parameter Pages

Granimator exposes standard disting NT stereo bus routing, one discrete **Gesture** selector, and four continuous musical controls (**Speed**, **Spread**, **Size**, **Decay**). There are no extra musical controls, no modulation matrix, and no user-facing voice-cap parameter. All persistent state is stored in the host's parameter values so standard disting NT preset recall restores every setting.

### Page 1: `Motion`

| Index | Parameter | Range | Unit | Scaling | Default | Description |
| ---: | --- | --- | --- | --- | --- | --- |
| 6 | **Gesture** | `0` – `2` (`Fireworks`, `Vortex`, `Black Hole`) | `kNT_unitEnum` | None | `0` (`Fireworks`) | Selects the stereo granular motion gesture. |
| 7 | **Speed** | `0.0%` – `100.0%` (raw `0`–`1000`) | `kNT_unitPercent` | `kNT_scaling10` | `50.0%` (`500`) | Controls motion rate without transposing grain pitch. |
| 8 | **Spread** | `0.0%` – `100.0%` (raw `0`–`1000`) | `kNT_unitPercent` | `kNT_scaling10` | `75.0%` (`750`) | Sets maximum stereo reach (`0.0%` collapses output to centre). |
| 9 | **Size** | `0.0%` – `100.0%` (raw `0`–`1000`) | `kNT_unitPercent` | `kNT_scaling10` | `50.0%` (`500`) | Shapes perceived size via attack/body weighting and fragment timing. |
| 10 | **Decay** | `0.0%` – `100.0%` (raw `0`–`1000`) | `kNT_unitPercent` | `kNT_scaling10` | `50.0%` (`500`) | Controls bounded trail persistence. |

### Page 2: `Routing`

| Index | Parameter | Range | Unit | Scaling | Default | Description |
| ---: | --- | --- | --- | --- | --- | --- |
| 0 | **Input L** | `1` – `64` (`kNT_lastBus`) | `kNT_unitAudioInput` | None | `1` | Left audio input bus. |
| 1 | **Input R** | `1` – `64` (`kNT_lastBus`) | `kNT_unitAudioInput` | None | `2` | Right audio input bus. |
| 2 | **Output L** | `1` – `64` (`kNT_lastBus`) | `kNT_unitAudioOutput` | None | `13` | Left audio output bus. |
| 3 | **Output L mode** | `0` (`Add`), `1` (`Replace`) | `kNT_unitOutputMode` | None | `0` (`Add`) | Selects Add or Replace output mode for Output L. |
| 4 | **Output R** | `1` – `64` (`kNT_lastBus`) | `kNT_unitAudioOutput` | None | `14` | Right audio output bus. |
| 5 | **Output R mode** | `0` (`Add`), `1` (`Replace`) | `kNT_unitOutputMode` | None | `0` (`Add`) | Selects Add or Replace output mode for Output R. |

## Input Band Analysis

Inside `step()`, Granimator analyzes the stereo input without modifying or synthesizing audio content. Each channel (`L` and `R`) is split independently by a 4th-order Linkwitz-Riley-style crossover (cascaded 2nd-order Butterworth transposed direct-form II biquads, 24 dB/oct per edge), and band energies are computed from phase-invariant summed channel power (`L^2 + R^2`, in `V^2`):

| Band / Detector | Edges | Smoothing Time Constant | Open Threshold | Close Threshold | Spectral Share Guard (Open / Close) |
| --- | --- | --- | --- | --- | --- |
| **Quiet-input holdoff** (`envTotal`) | Broadband | `15 ms` (symmetric true-power) | `0.0010 V^2` (`~0.0316 V` RMS, `-30 dBV`) | `0.0004 V^2` (`~0.0200 V` RMS, `-34 dBV`) | — |
| **Low** (`envLow`) | `< 200 Hz` | `35 ms` (symmetric true-power) | `0.020 V^2` (`~0.141 V` RMS) | `0.008 V^2` (`~0.089 V` RMS) | `>= 12%` / `<= 6%` |
| **Mid** (`envMid`) | `200 Hz – 2200 Hz` | `20 ms` (symmetric true-power) | `0.020 V^2` (`~0.141 V` RMS) | `0.008 V^2` (`~0.089 V` RMS) | `>= 12%` / `<= 6%` |
| **High** (`envHigh`) | `> 2200 Hz` | `12 ms` (symmetric true-power) | `0.015 V^2` (`~0.122 V` RMS) | `0.006 V^2` (`~0.077 V` RMS) | `>= 10%` / `<= 5%` |

- **Hysteresis:** Both the quiet-input holdoff (`2.5:1` / `4.0 dB` deadband) and all three band gates (`2.5:1` / `4.0 dB` power deadband plus `2:1` spectral-share deadband) use Schmitt hysteresis so small fluctuations around thresholds do not chatter.
- **Quiet-input holdoff:** While `envTotal` stays below the holdoff thresholds (silence or near-silence noise floor), `inputActive` remains `0`, all band gates are forced to `0`, and no normal grains are admitted—silence in produces exact silence out.
- **No fabricated content:** Every grain is read at unit rate (untransposed) from the shared DRAM input history; nothing is synthesized. The 24 dB/oct crossover plus spectral-share guards prevent bass-free input from driving Low-band motion.

## Gestures

Each gesture is driven by one fixed band, and **Spread** strictly bounds the stereo radius (`|pan| <= Spread` and `stereoWidth <= Spread`) in every gesture (`0.0%` collapses output identically to centre):

- **Fireworks (High band `> 2200 Hz`):** Holds a pitched central ring of protected anchor grains (`pan = 0`, 50%-overlapped Hann COLA). When the High gate opens on a treble swell, pairs of opposing outward spark grains read from recent input history and scatter across `[±0.45, ±1.0] * Spread` while the central anchor ring remains protected.
  - **Qualified-release condition:** The central ring becomes qualified after holding continuously for at least `150 ms` with live input arriving (inter-sample live gap `<= 12 ms`) and `envTotal >= 0.008 V^2`. When a qualified ring subsequently drops to `<= 25%` (`-12 dB` power / `-6 dB` amplitude) of its held peak power—or when quiet-input holdoff engages—Fireworks triggers a one-shot release burst of `6` staggered opposing spark waves (`30 ms` spacing, `12` grains total) reading from the held ring's recorded history, followed by a `250 ms` refractory cooldown. Short blips (`< 150 ms`) do not qualify.
- **Vortex (Mid band `200 Hz – 2200 Hz`):** Runs a continuous stereo orbit (`0.35 Hz – 1.50 Hz` cruising rate scaled by **Speed**) with primary and trailing wake grains. When the Mid gate opens, the orbit rate accelerates smoothly (`80 ms` spin-up time constant); when the mid swell eases, the orbit coasts smoothly back down (`450 ms` deceleration time constant) rather than snapping like a switch.
- **Black Hole (Low band `< 200 Hz`):** Starts wide at full **Spread** when no bass is present (`bassPull = 0.0` on bass-free input). As Low-band energy rises, gravitational pull (`35 ms` attack / `110 ms` release, scaled by **Speed**) shrinks stereo radius by up to `88%` and narrows field width by up to `90%`. Once pull reaches `>= 0.30` for at least `60 ms`, falling bass (`lowGate` closing or pull dropping to `<= 45%` of peak, `250 ms` cooldown) releases escaping stereo fragments (`2`–`8` fragments scaled by **Decay**, `5` at `50%`, expanding across `[±0.45, ±0.95] * Spread`) read from recorded input history.

## Shared Musical Controls & Click-Free Transitions

- **Speed (`0.0%`–`100.0%`, default `50.0%`):** Scales motion rate only (Vortex orbit rate, Fireworks spark scatter and release cadence, Black Hole pull/escape cadence). Every grain always reads the shared history at exact unit rate (`1` sample per frame) with zero pitch transposition.
- **Spread (`0.0%`–`100.0%`, default `75.0%`):** Sets maximum stereo reach across all gestures (`|pan| <= Spread` and `stereoWidth <= Spread`). At `0.0%`, stereo output collapses cleanly to centre (`L == R`).
- **Size (`0.0%`–`100.0%`, default `50.0%`):** Shapes perceived object size by coupling four cues (not a static brightness filter): grain length (`20 ms`–`60 ms`, `40 ms` at `50%`), a Size-warped Hann envelope (fast front-loaded contact when small, slower bloom when large, exact symmetric Hann at `50%`), attack-vs-body grain selection and fragment arrival spacing (`0.55x`–`1.45x`), and shared two-bus complementary (`900 Hz`) attack/body band weighting (exact flat unity pass-through at `50%`; weights only existing source bands and never fabricates bass).
- **Decay (`0.0%`–`100.0%`, default `50.0%`):** Controls bounded trail persistence across all gestures: scales Fireworks release waves (`3`–`9`, `6` at `50%`), Vortex coasting time constant (`220 ms`–`850 ms`, `450 ms` at `50%`), Black Hole escape fragments (`2`–`8`, `5` at `50%`), and a bounded post-input decaying trail (`0 ms` at `0%`, `225 ms` at `50%`, hard-capped at `900 ms` at `100%`) that always settles to exact silence.
- **Parameter Smoothing & Gesture Cross-Fade:** All four continuous controls use per-sample one-pole smoothing (`8 ms` time constant). Switching **Gesture** smoothly tapers currently sounding voices over `25 ms` while admitting the incoming gesture's bridge grains into the `2` transition-reserve slots (`32`-slot compile-time cap total), avoiding clicks, gaps, or clips even during rapid moves with live tails.

## Audio Architecture, Safety, Memory Budget & Voice Cap

- **Shared stereo input history (DRAM):** 131,072 stereo `float` frames (`1,048,576` bytes = 1 MiB, 2.73 s at 48 kHz / 1.365 s at 96 kHz), preallocated via `calculateRequirements()`. Every grain is read directly from this shared history at unit rate (untransposed) with a Hann window; no hybrid taps or FDN tail renderers are used.
- **Hot DSP and voice state (DTC / SRAM):** The 257-point Hann window LUT, 3-band LR4 crossover filters, smoothed band/motion state, shared attack/body split states, headroom-preserving gain state, fixed-size voice pool (single compile-time cap `kMaxVoices = 32` physical slots including `kTransitionReserve = 2` transition reserves), and smoothed control/cross-fade state live in per-instance DTC (`3,376` bytes), with the algorithm shell in per-instance SRAM (`28` bytes on ARM Cortex-M7).
- **Object memory footprint (`plugins/granimator.o`):**
  - `.text*` (ITC): `12,750` bytes (`12.45 KiB`).
  - `.data` (`0` B) + `.bss` (`0` B) + `.data.rel.ro.local*` (`316` B) = `316` bytes static DTC.
  - `.rodata*` (static DRAM): `189` bytes.
  - Per-instance `calculateRequirements()` (from the global algorithm pool): `sram = 28 B` (ARM), `dtc = 3,376 B`, `dram = 1,048,576 B`, `itc = 0 B`.
  - Undefined symbols in `plugins/granimator.o`: only `NT_globals`, `_GLOBAL_OFFSET_TABLE_`, `memcpy`, and `memset` (zero dynamic allocation, lock, I/O, or network symbols).
- **Scratch buffer:** `step()` uses `NT_globals.workBuffer` for non-persistent per-block stereo wet accumulation when `workBufferSizeBytes` is sufficient, with a bounded 64-frame stack-chunk fallback otherwise.
- **Admission, headroom, and output limiting:** Per-block grain admissions are capped at `8` per `64` frames (scaled proportionally to `numFramesBy4 * 4`). Anchors and grain attacks are protected; when full, the pool steals the quietest eligible non-anchor voice with a 3 ms click-safe taper or drops excess starts with no backlog queue. Input samples are sanitized against non-finite and extreme overflow values (`±100 V` internal guard), polyphonic coherent pileup is smoothly trimmed (`0.5 ms` attack / `40 ms` release above unity weight `2.4`), and Granimator bounds **its own output contribution** to `±5.0 V` (linear for `|x| <= 4.5 V`, smooth soft saturation in `(4.5, 5.0] V`, hard-clamped at `±5.0 V`, non-finite guarded to `0.0 V`). In **Replace** mode this is also the final bus value; in **Add** mode Granimator sums its bounded contribution onto pre-existing bus content without clipping other algorithms. Silence settles to exact `0.0 V`.
- **Provisional voice cap & desktop timing gate:** The single compile-time cap remains `kMaxVoices = 32` (including `2` transition reserves; no reduction required on desktop). In the host-independent desktop timing gate (Apple M1 Max, macOS, stereo `48 kHz / 64 frames`, `1.333 ms` period, `<= 0.667 ms` 50% budget, worst-case `Size = 100%` / `Spread = 100%` / `Decay = 100%`, 3 repeats x 750 blocks per scenario), stepped occupancy `8..32` plus full-pool overload, full-pool aligned 16-start bursts, and full-pool gesture switching all passed with worst observed block `<= 107.3 us` (`8.05%` of period), `0` misses, and `0` non-finite or clipped samples.
  - **Desktop timing-only ceiling:** `32` physical voices (host/settings-specific, provisional).
  - **Timing-plus-listening ceiling:** **Pending** (human blind-listening qualification not yet run).
  - **Hardware qualification (physical disting NT <50% CPU, zero glitches at delivered cap):** **Pending** (owner-final).
  - **Blind-listening qualification (delivered kit):** **Pending** (owner-final).

## Pinned Dependencies

- **disting NT C++ API (`distingNT_API`):** Git submodule pinned to commit `f440d20c2a96a9ca43892c7418a1d8185ad47eb5` (tag `v1.18.0`, API v13, source `https://github.com/expertsleepersltd/distingNT_API.git`). Initialize locally if needed with `git submodule update --init --recursive`.
- **Hardware cross-compiler:** `arm-none-eabi-g++` (verified with Arm GNU Toolchain `15.3.Rel2 (Build arm-15.181)` / GCC `15.3.1 20260627`).
- **Host C/C++ compiler (desktop `nt_emu` library and test harness):** `clang` / `clang++` on macOS (verified with Apple clang `21.0.0`, `arm64-apple-darwin25.6.0`), or `gcc` / `g++` on Linux.
- **Desktop emulator (optional):** VCV Rack 2 Pro (`2.6.6` ARM64) with the `nt_emu` (`2.0.1`) VCV Rack plug-in.

## Local Build and Verification

Run from the root of this checkout:

```bash
# Clean previous build outputs (build/ and plugins/)
make clean

# Build ARM Cortex-M7 hardware object (plugins/granimator.o)
make hardware

# Check undefined symbols, ELF32 ARM relocatable structure, pluginEntry export, and section sizes
make check TARGET=hardware
make inspect TARGET=hardware
make size TARGET=hardware

# Build desktop nt_emu shared library (plugins/granimator.dylib on macOS, .so on Linux, .dll on Windows)
make test

# Build and run the host-independent C++ test harness
# Writes deterministic per-block CSV traces and stereo 48 kHz WAV renders to out/band_gestures/
# and the safety, RT-discipline, memory-budget, and desktop timing-gate report to out/safety_timing_report.md (gitignored)
make harness

# Build and run the seeded blind-listening kit generator
# Writes 4 level-matched synthetic pair sets (stereo & mono fold-down WAVs),
# mono fold-down report, randomized blind-trial sheet, answer key, and manifest to out/listening_kit/ (gitignored)
make kit

# Run hardware build, desktop build, symbol/ELF inspection, and full harness verification
make verify
```

Delivered build products:
- `plugins/granimator.o` — ARM Cortex-M7 ELF32 relocatable hardware plug-in for Expert Sleepers disting NT.
- `plugins/granimator.dylib` (macOS; `.so` on Linux, `.dll` on Windows) — Desktop shared library for `nt_emu`.

## Installation

All installation steps add **only** the Granimator plug-in file and never overwrite existing plug-ins, presets, patches, or other user files.

### Physical disting NT (MicroSD Card)

1. Download `granimator.o` from the latest GitHub Release, or build it locally with `make hardware` (producing `plugins/granimator.o`).
2. Mount the disting NT MicroSD card (replace `/Volumes/DISTING_NT` with your card's mount path).
3. Copy **only** `granimator.o` into `<SD_ROOT>/programs/plug-ins/` without overwriting existing files:
   ```bash
   SD_ROOT="/Volumes/DISTING_NT"
   mkdir -p "$SD_ROOT/programs/plug-ins"
   cp -n plugins/granimator.o "$SD_ROOT/programs/plug-ins/granimator.o"
   ```
   *(If updating a previously installed Granimator build, remove only `$SD_ROOT/programs/plug-ins/granimator.o` first, then copy the new file. Never modify `<SD_ROOT>/presets/` or other files on the card.)*
4. Safely eject the MicroSD card and re-insert it into the disting NT.

### Desktop Emulator (`nt_emu` in VCV Rack 2)

1. Build the desktop shared library with `make test` (producing `plugins/granimator.dylib` on macOS).
2. Copy **only** `plugins/granimator.dylib` into the installed `nt_emu` plug-in directory without overwriting any existing file (`plugin.dylib`, `plugin.json`, patches, or other plug-ins):
   ```bash
   # macOS (Apple Silicon)
   NT_EMU_DIR="$HOME/Library/Application Support/Rack2/plugins-mac-arm64/nt_emu"
   cp -n plugins/granimator.dylib "$NT_EMU_DIR/granimator.dylib"
   ```
   *(On macOS Intel use `plugins-mac-x64/nt_emu`; on Linux copy `plugins/granimator.so` to `~/.Rack2/plugins-lin-x64/nt_emu/`.)*

## Using Granimator

- **On disting NT hardware:** In any preset, add an algorithm slot and select **Granimator** (GUID `ThG8`). On the **Routing** page, choose **Input L** / **Input R** (defaults: bus `1` / `2`), **Output L** / **Output R** (defaults: bus `13` / `14`), and **Add** or **Replace** output modes. On the **Motion** page, select **Gesture** (`Fireworks`, `Vortex`, or `Black Hole`) and shape motion with **Speed**, **Spread**, **Size**, and **Decay**. Save presets normally on the disting NT; all settings are stored in standard host parameter values and recall cleanly.
- **In `nt_emu` (VCV Rack 2):** Add the **NT Emulator** (`nt_emu`) module to a patch, open its plug-in menu and load `granimator.dylib`, patch stereo audio into Inputs `1` and `2`, and monitor Outputs `1` and `2` (buses `13` and `14`). Adjust parameters on the **Motion** and **Routing** pages.

## Removal

Removal deletes **only** the Granimator plug-in file and leaves all other plug-ins, disting NT presets, VCV Rack patches, and user files untouched.

- **Physical disting NT (MicroSD card):**
  ```bash
  rm "/Volumes/DISTING_NT/programs/plug-ins/granimator.o"
  ```
- **Desktop `nt_emu` (VCV Rack 2):**
  ```bash
  rm "$HOME/Library/Application Support/Rack2/plugins-mac-arm64/nt_emu/granimator.dylib"
  ```
  *(Do not remove `nt_emu/plugin.dylib`, `nt_emu/plugin.json`, or any other files in the directory.)*

## Privacy & Local-Only Processing

- **In-memory audio only:** Input audio exists solely in Granimator's volatile per-instance DRAM ring history (`1 MiB`) while running. Granimator contains zero network calls, zero file writes, zero stored recordings, and zero audio uploads.
- **Synthetic fixtures:** All automated test-harness stimuli and blind-listening kit renders are synthesized deterministically from code; no private audio is stored or included in the repository.
