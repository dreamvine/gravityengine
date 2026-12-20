# GravityEngine

A relativistic physics stereo audio effect plugin (macOS Audio Unit) built with **JUCE 8 (`8.0.17-security`)**, **CMake**, and **C++17** for Logic Pro.

- **Format**: macOS Audio Unit (`AU`, `kAudioUnitType_Effect`)
- **Manufacturer / Plugin Codes**: `GEng` / `Grav` (`com.gravityengine.GravityEngine`)
- **Bus Layout**: Stereo In / Stereo Out + optional Mono or Stereo Sidechain
- **Reported Latency**: `0` samples (`2.5 s` tail length)

---

## DSP Modules

Audio passes through four sequential relativistic processing stages inside `gravity::dsp::GravityEngineDsp`:

1. **Stiffness** (`Source/DSP/StiffnessModule.h`)
   4× oversampled polyphase IIR saturation driving a 2-mode resonant "glass" filter bank, controlled by a 20 ms RMS envelope detector with ~140 Hz pre-emphasis high-pass, ~4.8 kHz 18 dB/oct post low-pass, and ~12 Hz DC blocker at the oversampled rate.
2. **Dilation** (`Source/DSP/DilationModule.h`)
   Gravitational redshift and bipolar frame-dragging stereo delay with mass inertia, paired with a PaulStretch-style 4-voice granular time-dilation engine (1×–8× stretch) and **Event-Horizon Freeze** (`dilationStretch >= 0.85`) backed by a pre-allocated 4-second power-of-two stereo capture ring buffer.
3. **Inspiral + LIGO CSV** (`Source/DSP/InspiralModule.h`, `Source/DSP/LigoTable.h`)
   Physical binary-merger chirp (`tau^(-3/8)`) and quasinormal ringdown trajectory modulating dual state-variable filters. Driven by `Envelope (Main/SC)`, `Binary Merger LFO`, or `Hybrid (Env + LFO)`. Optionally loads real **LIGO/GWOSC `.csv` strain waveforms** into a triple-buffered, lock-free 4,096-sample lookup table (double-precision normalization handles `~1e-21` strain magnitudes safely).
4. **Memory** (`Source/DSP/MemoryModule.h`)
   Energy-integrating stereo metric memory that accumulates signal energy into opposite-polarity 2-stage allpass phase dispersion and Hann-windowed dual-tap micro-detune (up to ±18 cents), with a smooth fade reset trigger.

### Visualizer & UI
- Custom JUCE `LookAndFeel` (`Source/UI/GravityLookAndFeel.h`) and interactive `SpacetimeVisualizer` (`Source/UI/SpacetimeVisualizer.h`).
- Bidirectionally bound to `dilationStretch`, `dilationDrag`, and `dilationDepth` (double-click springs back to neutral).
- Fed by a lock-free `TelemetryBridge` (`Source/DSP/TelemetryFifo.h`) containing a decimated stereo/chirp waveform FIFO and relaxed atomic telemetry metrics.

---

## Parameters (22 APVTS Parameters)

| Group | ID | Label | Range | Default |
| --- | --- | --- | --- | --- |
| Global | `scBlend` | Sidechain Blend | `0.0` – `1.0` | `0.0` |
| Global | `scGain` | Sidechain Gain | `-24.0` – `+36.0` dB | `0.0` dB |
| Global | `mix` | Master Mix | `0.0` – `1.0` | `1.0` |
| Global | `outputGain` | Output Gain | `-24.0` – `+12.0` dB | `0.0` dB |
| Stiffness | `stiffAmount` | Stiffness Amount | `0.0` – `1.0` | `0.35` |
| Stiffness | `stiffThreshold` | Stiffness Threshold | `-48.0` – `0.0` dB | `-18.0` dB |
| Stiffness | `stiffFreq` | Stiffness Glass Freq | `400` – `9000` Hz (skew `0.35`) | `2600` Hz |
| Stiffness | `stiffQ` | Stiffness Glass Q | `1.0` – `20.0` (skew `0.5`) | `10.0` |
| Dilation | `dilationDepth` | Dilation Redshift | `0.0` – `1.0` | `0.30` |
| Dilation | `dilationDrag` | Dilation Frame Drag | `-1.0` – `+1.0` | `0.25` |
| Dilation | `dilationMass` | Dilation Well Inertia | `0.0` – `1.0` | `0.45` |
| Dilation | `dilationStretch` | Dilation Stretch | `0.0` – `1.0` | `0.0` |
| Dilation | `dilationGrainSize` | Dilation Grain Size | `180` – `320` ms | `250` ms |
| Dilation | `dilationStretchMix` | Dilation Stretch Mix | `0.0` – `1.0` | `0.55` |
| Inspiral | `inspiralMix` | Inspiral Mix | `0.0` – `1.0` | `0.30` |
| Inspiral | `inspiralSource` | Inspiral Source | Choice (`Envelope`, `Binary Merger LFO`, `Hybrid`) | `Envelope (Main/SC)` |
| Inspiral | `inspiralFreq` | Inspiral Base Freq | `40` – `1200` Hz (skew `0.35`) | `140` Hz |
| Inspiral | `inspiralRingdown` | Inspiral Ringdown | `0.0` – `1.0` | `0.55` |
| Inspiral | `inspiralLfoRate` | Inspiral Merger Rate | `0.05` – `4.0` Hz (skew `0.4`) | `0.25` Hz |
| Memory | `memoryDepth` | Memory Depth | `0.0` – `1.0` | `0.35` |
| Memory | `memoryRate` | Memory Accumulation | `0.0` – `1.0` | `0.40` |
| Memory | `memoryReset` | Memory Reset | Bool (`false` / `true`) | `false` |

---

## Build, Test, and Install (macOS)

Requires CMake 3.22+, Xcode Command Line Tools (C++17), and macOS 12.0+ deployment target. JUCE `8.0.17-security` is fetched automatically via CMake `FetchContent`.

```bash
# Configure & build AU plugin + DSP test runner
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release

# Run the standalone DSP test suite
./build/GravityDspTest

# Install Audio Unit component for Logic Pro
cp -R build/GravityEngine_artefacts/Release/AU/GravityEngine.component ~/Library/Audio/Plug-Ins/Components/
```

*(Note: `COPY_PLUGIN_AFTER_BUILD` is set to `FALSE` in `CMakeLists.txt`, so copying to `~/Library/Audio/Plug-Ins/Components/` is explicit.)*
