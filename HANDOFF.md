# GravityEngine — AI Technical Handoff

## Current Goal
> _[Describe what you want help with here — e.g., DSP modification, UI redesign, bug investigation, new feature, preset system, etc.]_

---

## Project Snapshot
- **Product**: GravityEngine — relativistic physics stereo audio effect processor (macOS Audio Unit for Logic Pro)
- **Stack**: JUCE `8.0.17-security` (via CMake `FetchContent`), CMake ≥ 3.22, C++17, macOS 12.0+ deployment target
- **Plugin Identity**: `COMPANY_NAME = "GravityEngine"`, `PLUGIN_MANUFACTURER_CODE = GEng`, `PLUGIN_CODE = Grav`, `AU_MAIN_TYPE = kAudioUnitType_Effect`, `BUNDLE_ID = com.gravityengine.GravityEngine`
- **Formats**: `AU` only (`COPY_PLUGIN_AFTER_BUILD FALSE`)
- **Buses**: Main Input (stereo, enabled), Main Output (stereo, enabled), Sidechain Input (mono or stereo, optional/disabled by default)
- **MIDI**: None (`IS_SYNTH FALSE`, `NEEDS_MIDI_INPUT FALSE`, `NEEDS_MIDI_OUTPUT FALSE`, `IS_MIDI_EFFECT FALSE`)
- **Latency / Tail**: `setLatencySamples(0)`, `getTailLengthSeconds() == 2.5`
- **Installed AU**: `~/Library/Audio/Plug-Ins/Components/GravityEngine.component`
- **Repository**: `https://github.com/dreamvine/gravityengine` (`main`)

---

## File Map (17 Source/Build/Test Files, 4,805 Lines)

| File | Lines | Responsibility |
| --- | ---: | --- |
| `.gitignore` | 4 | Ignores `build/`, `Builds/`, `.DS_Store`, `*.xcodeproj` |
| `CMakeLists.txt` | 85 | Fetches JUCE `8.0.17-security`; defines `GravityEngine` (AU) and `GravityDspTest` (standalone CLI) |
| `Source/PluginProcessor.h` | 90 | `GravityEngineAudioProcessor` declaration, cached `std::atomic<float>*` parameter pointers, LIGO metadata lock |
| `Source/PluginProcessor.cpp` | 492 | APVTS layout (22 params), bus negotiation, non-realtime reset & playhead jump detection, XML + `ligoCsvPath` state persistence |
| `Source/PluginEditor.h` | 101 | `GravityEngineAudioProcessorEditor` declaration, `KnobControl` wrapper, card layout rects, timer-driven telemetry UI |
| `Source/PluginEditor.cpp` | 388 | Constructs knobs/combo/buttons, LIGO CSV file chooser, layout & `timerCallback()` syncing visualizer and memory meter |
| `Source/DSP/GravityEngineDsp.h` | 290 | Top-level DSP orchestrator: envelope blending, chunked `Stiffness` + per-sample `Dilation` → `Inspiral` → `Memory`, dry/wet, `softLimit`, telemetry push |
| `Source/DSP/DspUtils.h` | 334 | Shared utilities (`OnePoleSmoother`, `EnvelopeDetector`, delay lines, ZDF/SVF filters, `softLimit`, `sanitizeFloat`, `dbToGain`, `clampf`) |
| `Source/DSP/StiffnessModule.h` | 300 | 4× oversampled polyphase IIR saturation + 2-mode resonant glass filter (`kMaxChunkSize = 2048`), 20 ms RMS env, ~140 Hz pre-HP, ~4.8 kHz 18 dB/oct post-LP, ~12 Hz DC blocker |
| `Source/DSP/DilationModule.h` | 382 | Redshift + bipolar frame-dragging stereo delay (0.25 s max, 7 kHz damping) + 4-voice PaulStretch granular engine (1×–8×) & Event-Horizon Freeze (`stretch >= 0.85`, ≥4 s power-of-two ring buffer) |
| `Source/DSP/InspiralModule.h` | 227 | Binary-merger chirp (`tau^(-3/8)`) + quasinormal ringdown trajectory modulating fundamental & quadrupole SVFs (`postLp` at 4 kHz); optional LIGO table playback |
| `Source/DSP/LigoTable.h` | 254 | Triple-buffered lock-free `LigoStrainBuffer` (`kLigoTableSize = 4096`), double-precision CSV parsing/normalization (handles `1e-21` GWOSC values) + RAII `ScopedAudioSlot` |
| `Source/DSP/MemoryModule.h` | 235 | Stereo energy integrator driving opposite-polarity 2-stage allpass dispersion + Hann-windowed dual-tap micro-detune (up to ±18 cents, 40 ms window) + fade reset |
| `Source/DSP/TelemetryFifo.h` | 133 | Lock-free `TelemetryBridge`: `waveFifo` (`WaveSample { l, r, chirp }`) + relaxed atomic `metrics` struct for UI polling |
| `Source/UI/GravityLookAndFeel.h` | 182 | Custom JUCE `LookAndFeel` and `ColoursPalette` theme |
| `Source/UI/SpacetimeVisualizer.h` | 818 | Interactive spacetime canvas; bidirectionally bound to `dilationStretch`, `dilationDrag`, and `dilationDepth` with double-click spring-back animation |
| `Tests/GravityDspTest.cpp` | 490 | Standalone C++ unit tests (`GravityDspTest` target) covering all DSP modules and invariants |

---

## Exact Signal Flow

```text
PluginProcessor::processBlock(buffer, midi)
  ├─ ScopedNoDenormals
  ├─ Copy Main In (L/R) → Main Out (L/R); read optional Sidechain (mono duplicated to L/R, or stereo)
  ├─ Handle pending non-realtime bounce reset (dsp.reset() + needsParameterSnap)
  ├─ Handle needsParameterSnap (dsp.snapParameters(params))
  ├─ Detect playhead discontinuity (|curSample - expectedNextSample| > 1) → playHeadJumped
  └─ GravityEngineDsp::processBlock(outL, outR, scL, scR, numSamples, params, nonRealtime, playHeadJumped, playHeadSample)
       ├─ If playHeadJumped: inspiral.setPhaseFromSampleTime(playHeadSample, inspiralLfoRateHz)
       ├─ Acquire triple-buffered LigoStrainBuffer::ScopedAudioSlot (lock-free)
       └─ Process in chunks of <= StiffnessModule::kMaxChunkSize (2048):
            1. Per-sample envelope extraction:
                 mainEnv.process(dryL, dryR)
                 sidechainEnv.process(scL * scGain, scR * scGain)   // or (0, 0) if disabled
                 Blend envL, envR, envLinked, envDiff, strainRate by scBlend (0 if no sidechain)
            2. StiffnessModule::processBlock(chunk, scEnvL, scEnvR)
                 (4× oversampled polyphase IIR saturation + 2-mode resonant glass filter)
            3. Per-sample loop over chunk:
                 dilation.processSample(wetL, wetR, modLinked, modDiff, nonRealtime)
                 inspiral.processSample(wetL, wetR, modLinked, modStrain, inspiralSource, ligoSlot)
                 memory.processSample(wetL, wetR, modEnvL, modEnvR, memoryReset, nonRealtime)
                 out = sanitizeFloat(softLimit((dry + masterMix * (wet - dry)) * outputGain))
                 Every 8th sample: telemetry.waveFifo.push({ outL, outR, inspiral.getLastStrain() })
       └─ Store relaxed atomic summary metrics into telemetry.metrics
```

---

## Complete APVTS Parameter Table (22 Parameters)

| Param ID | Display Name | Type / Range | Skew | Default |
| --- | --- | --- | --- | --- |
| `scBlend` | Sidechain Blend | Float `0.0 .. 1.0` (step `0.001`) | — | `0.0` |
| `scGain` | Sidechain Gain | Float `-24.0 .. 36.0` (step `0.1`) | — | `0.0` |
| `stiffAmount` | Stiffness Amount | Float `0.0 .. 1.0` (step `0.001`) | — | `0.35` |
| `stiffThreshold` | Stiffness Threshold | Float `-48.0 .. 0.0` (step `0.1`) | — | `-18.0` |
| `stiffFreq` | Stiffness Glass Freq | Float `400.0 .. 9000.0` (step `1.0`) | `0.35` | `2600.0` |
| `stiffQ` | Stiffness Glass Q | Float `1.0 .. 20.0` (step `0.05`) | `0.5` | `10.0` |
| `dilationDepth` | Dilation Redshift | Float `0.0 .. 1.0` (step `0.001`) | — | `0.30` |
| `dilationDrag` | Dilation Frame Drag | Float `-1.0 .. 1.0` (step `0.001`) | — | `0.25` |
| `dilationMass` | Dilation Well Inertia | Float `0.0 .. 1.0` (step `0.001`) | — | `0.45` |
| `dilationStretch` | Dilation Stretch | Float `0.0 .. 1.0` (step `0.001`) | — | `0.0` |
| `dilationGrainSize` | Dilation Grain Size | Float `180.0 .. 320.0` (step `0.5`) | — | `250.0` |
| `dilationStretchMix` | Dilation Stretch Mix | Float `0.0 .. 1.0` (step `0.001`) | — | `0.55` |
| `inspiralMix` | Inspiral Mix | Float `0.0 .. 1.0` (step `0.001`) | — | `0.30` |
| `inspiralSource` | Inspiral Source | Choice: `0 = Envelope (Main/SC)`, `1 = Binary Merger LFO`, `2 = Hybrid (Env + LFO)` | — | `0` |
| `inspiralFreq` | Inspiral Base Freq | Float `40.0 .. 1200.0` (step `0.5`) | `0.35` | `140.0` |
| `inspiralRingdown` | Inspiral Ringdown | Float `0.0 .. 1.0` (step `0.001`) | — | `0.55` |
| `inspiralLfoRate` | Inspiral Merger Rate | Float `0.05 .. 4.0` (step `0.001`) | `0.4` | `0.25` |
| `memoryDepth` | Memory Depth | Float `0.0 .. 1.0` (step `0.001`) | — | `0.35` |
| `memoryRate` | Memory Accumulation | Float `0.0 .. 1.0` (step `0.001`) | — | `0.40` |
| `memoryReset` | Memory Reset | Bool | — | `false` |
| `mix` | Master Mix | Float `0.0 .. 1.0` (step `0.001`) | — | `1.0` |
| `outputGain` | Output Gain | Float `-24.0 .. 12.0` (step `0.1`) | — | `0.0` |

---

## Key Engineering Invariants & Gotchas
- **Audio-thread realtime safety**: No heap allocations, no mutexes/locks, no file I/O in `processBlock`. All scratch buffers (`dryLBuf`, `satScratch`, `captureL/R`, etc.) are pre-allocated in `prepare()`.
- **Lock-free cross-thread bridges**:
  - DSP → UI uses `TelemetryBridge` (`waveFifo` + relaxed atomics).
  - UI CSV load → DSP uses triple-buffered `LigoStrainBuffer` (`publishedSlot` / `inFlightSlot` acquire-release handshake via `ScopedAudioSlot`).
  - `ligoMetaLock` (`juce::SpinLock`) is ONLY used on message/state threads for `loadedLigoName` / `loadedLigoPath`.
- **Offline / bounce determinism**:
  - Transitioning into non-realtime mode sets `pendingNonRealtimeReset`, which calls `dsp.reset()` and snaps smoothers on the next block.
  - `DilationModule` uses a deterministic LCG (`rngState = 0x9E3779B9U`) so offline renders match bit-for-bit.
  - Playhead jumps resync `InspiralModule` LFO phase from sample time (`setPhaseFromSampleTime`).
- **Extreme LIGO values**: CSV parser normalizes in `double` before casting to `float` so GWOSC `~1e-21` strain readings don't underflow to zero.
- **State persistence**: `getStateInformation()` / `setStateInformation()` serialize APVTS XML plus an optional `ligoCsvPath` attribute; restoring reloads the CSV file from disk if it exists, or clears the LIGO table otherwise.
- **UI ↔ Parameter coupling**: `SpacetimeVisualizer` pushes `dilationStretch` / `dilationDrag` / `dilationDepth` gestures directly to APVTS via `setValueNotifyingHost()` and reads them back each timer tick so automation, knobs, and sphere drags stay synced.
- **Denormal / NaN hygiene**: `ScopedNoDenormals` at entry, `sanitizeFloat()` on inputs and outputs, `softLimit()` on wet/dry sum.

---

## CMake Targets & Unit Tests
- `GravityEngine` — AU plugin bundle (`GravityEngine.component`).
- `GravityDspTest` — standalone DSP test binary (`Tests/GravityDspTest.cpp`) running 7 test suites:
  1. `testStiffnessTransparencyAndHarmonics()`
  2. `testDilationFrameDragging()`
  3. `testInspiralAndSidechain()`
  4. `testMemoryAccumulationAndReset()`
  5. `testOfflineDeterminismAndEdgeCases()`
  6. `testLigoCsvAndTelemetry()`
  7. `testPaulStretchAndFreeze()`

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
./build/GravityDspTest
```
