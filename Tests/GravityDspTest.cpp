#include "DSP/GravityEngineDsp.h"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <vector>

namespace
{
using namespace gravity::dsp;

void check (bool cond, const char* msg)
{
    if (! cond)
    {
        std::cerr << "FAIL: " << msg << "\n";
        std::exit (1);
    }
}

GravityParams makeNeutralParams()
{
    GravityParams p;
    p.scBlend = 0.0f;
    p.scGainDb = 0.0f;
    p.stiffAmount = 0.0f;
    p.stiffThresholdDb = -18.0f;
    p.stiffFreqHz = 2600.0f;
    p.stiffQ = 10.0f;
    p.dilationDepth = 0.0f;
    p.dilationDrag = 0.0f;
    p.dilationMass = 0.45f;
    p.dilationStretch = 0.0f;
    p.dilationGrainSizeMs = 250.0f;
    p.dilationStretchMix = 0.0f;
    p.inspiralMix = 0.0f;
    p.inspiralSource = 0;
    p.inspiralFreqHz = 140.0f;
    p.inspiralRingdown = 0.55f;
    p.inspiralLfoRateHz = 0.5f;
    p.memoryDepth = 0.0f;
    p.memoryRate = 0.0f;
    p.memoryReset = false;
    p.masterMix = 1.0f;
    p.outputGainDb = 0.0f;
    return p;
}

bool allFinite (const std::vector<float>& buf)
{
    for (float x : buf)
    {
        if (! std::isfinite (x))
            return false;
    }
    return true;
}

double rmsDiff (const std::vector<float>& a, const std::vector<float>& b, size_t start = 0)
{
    check (a.size() == b.size(), "rmsDiff size mismatch");
    double sumSq = 0.0;
    const size_t n = a.size() - start;
    for (size_t i = start; i < a.size(); ++i)
    {
        const double d = static_cast<double> (a[i]) - static_cast<double> (b[i]);
        sumSq += d * d;
    }
    return std::sqrt (sumSq / static_cast<double> (std::max<size_t> (n, 1U)));
}

void testStiffnessTransparencyAndHarmonics()
{
    constexpr double sr = 48000.0;
    constexpr int numSamples = 4096;

    GravityEngineDsp dsp;
    dsp.prepare (sr);

    auto p = makeNeutralParams();
    p.stiffAmount = 0.85f;
    p.stiffThresholdDb = -18.0f;
    p.stiffFreqHz = 2400.0f;
    p.stiffQ = 12.0f;
    dsp.snapParameters (p);

    // 1) Quiet signal (-60 dBFS) should stay transparent (< -90 dB error)
    std::vector<float> dry (numSamples);
    std::vector<float> wetL (numSamples);
    std::vector<float> wetR (numSamples);
    const float quietAmp = dbToGain (-60.0f);
    for (int i = 0; i < numSamples; ++i)
    {
        const float s = quietAmp * std::sin (kTwoPi * 440.0f * static_cast<float> (i) / static_cast<float> (sr));
        dry[static_cast<size_t> (i)] = s;
        wetL[static_cast<size_t> (i)] = s;
        wetR[static_cast<size_t> (i)] = s;
    }

    dsp.processBlock (wetL.data(), wetR.data(), nullptr, nullptr, numSamples, p, false, true, 0);
    check (allFinite (wetL) && allFinite (wetR), "stiffness quiet finite");
    const double quietErr = rmsDiff (dry, wetL, 256U);
    check (quietErr < 3.16e-5, "stiffness quiet transparency"); // < -90 dBFS

    // 2) Loud signal (0 dBFS) should generate significant nonlinear/glassy harmonics
    dsp.reset();
    dsp.snapParameters (p);
    for (int i = 0; i < numSamples; ++i)
    {
        const float s = 0.95f * std::sin (kTwoPi * 440.0f * static_cast<float> (i) / static_cast<float> (sr));
        dry[static_cast<size_t> (i)] = s;
        wetL[static_cast<size_t> (i)] = s;
        wetR[static_cast<size_t> (i)] = s;
    }

    dsp.processBlock (wetL.data(), wetR.data(), nullptr, nullptr, numSamples, p, false, true, 0);
    check (allFinite (wetL) && allFinite (wetR), "stiffness loud finite");
    const double loudDiff = rmsDiff (dry, wetL, 256U);
    check (loudDiff > 0.02, "stiffness loud harmonics");
    std::cout << "[PASS] Stiffness transparency (err=" << quietErr << ") & peak harmonics (diff=" << loudDiff << ")\n";
}

void testDilationFrameDragging()
{
    constexpr double sr = 48000.0;
    constexpr int numSamples = 8192;

    GravityEngineDsp dsp;
    dsp.prepare (sr);

    auto p = makeNeutralParams();
    p.dilationDepth = 0.75f;
    p.dilationDrag = 0.80f;
    p.dilationMass = 0.50f;
    dsp.snapParameters (p);

    std::vector<float> bufL (numSamples);
    std::vector<float> bufR (numSamples);
    for (int i = 0; i < numSamples; ++i)
    {
        const float s = 0.7f * std::sin (kTwoPi * 330.0f * static_cast<float> (i) / static_cast<float> (sr));
        bufL[static_cast<size_t> (i)] = s;
        bufR[static_cast<size_t> (i)] = s;
    }

    dsp.processBlock (bufL.data(), bufR.data(), nullptr, nullptr, numSamples, p, false, true, 0);
    check (allFinite (bufL) && allFinite (bufR), "dilation finite");

    const double stereoDiff = rmsDiff (bufL, bufR, 2048U);
    check (stereoDiff > 0.05, "dilation stereo frame drag");
    std::cout << "[PASS] Dilation redshift & stereo frame-dragging (L/R diff=" << stereoDiff << ")\n";
}

void testInspiralAndSidechain()
{
    constexpr double sr = 48000.0;
    constexpr int numSamples = 8192;

    for (int mode = 0; mode < 3; ++mode)
    {
        GravityEngineDsp dsp;
        dsp.prepare (sr);

        auto p = makeNeutralParams();
        p.inspiralMix = 0.75f;
        p.inspiralSource = mode;
        p.inspiralFreqHz = 160.0f;
        p.inspiralRingdown = 0.70f;
        p.inspiralLfoRateHz = 1.5f;
        dsp.snapParameters (p);

        std::vector<float> l1 (numSamples);
        std::vector<float> r1 (numSamples);
        for (int i = 0; i < numSamples; ++i)
        {
            const float s = 0.5f * std::sin (kTwoPi * 220.0f * static_cast<float> (i) / static_cast<float> (sr));
            l1[static_cast<size_t> (i)] = s;
            r1[static_cast<size_t> (i)] = s;
        }

        dsp.processBlock (l1.data(), r1.data(), nullptr, nullptr, numSamples, p, false, true, 0);
        check (allFinite (l1) && allFinite (r1), "inspiral finite");
    }

    // Sidechain modulation check: mode 0 (Envelope), scBlend = 1.0
    GravityEngineDsp dspNoSc;
    GravityEngineDsp dspWithSc;
    dspNoSc.prepare (sr);
    dspWithSc.prepare (sr);

    auto p = makeNeutralParams();
    p.inspiralMix = 0.85f;
    p.inspiralSource = 0;
    p.scBlend = 1.0f;
    p.scGainDb = 6.0f;
    dspNoSc.snapParameters (p);
    dspWithSc.snapParameters (p);

    std::vector<float> mainNoScL (numSamples), mainNoScR (numSamples);
    std::vector<float> mainScL (numSamples), mainScR (numSamples);
    std::vector<float> scL (numSamples, 0.0f), scR (numSamples, 0.0f);

    for (int i = 0; i < numSamples; ++i)
    {
        const float s = 0.25f * std::sin (kTwoPi * 220.0f * static_cast<float> (i) / static_cast<float> (sr));
        mainNoScL[static_cast<size_t> (i)] = s;
        mainNoScR[static_cast<size_t> (i)] = s;
        mainScL[static_cast<size_t> (i)] = s;
        mainScR[static_cast<size_t> (i)] = s;
        scL[static_cast<size_t> (i)] = (i > 1000 && i < 5000) ? 0.9f : 0.0f;
        scR[static_cast<size_t> (i)] = scL[static_cast<size_t> (i)];
    }

    dspNoSc.processBlock (mainNoScL.data(), mainNoScR.data(), nullptr, nullptr, numSamples, p, false, true, 0);
    dspWithSc.processBlock (mainScL.data(), mainScR.data(), scL.data(), scR.data(), numSamples, p, false, true, 0);

    const double scDelta = rmsDiff (mainNoScL, mainScL, 1200U);
    check (scDelta > 0.01, "inspiral sidechain modulation");
    std::cout << "[PASS] Inspiral modes & sidechain modulation (delta=" << scDelta << ")\n";
}

void testMemoryAccumulationAndReset()
{
    constexpr double sr = 48000.0;
    GravityEngineDsp dsp;
    dsp.prepare (sr);

    auto p = makeNeutralParams();
    p.memoryDepth = 0.85f;
    p.memoryRate = 0.90f;
    p.memoryReset = false;
    dsp.snapParameters (p);

    std::vector<float> bufL (12000, 0.8f);
    std::vector<float> bufR (12000, 0.6f);
    for (int i = 0; i < 12000; ++i)
    {
        bufL[static_cast<size_t> (i)] *= std::sin (kTwoPi * 180.0f * static_cast<float> (i) / static_cast<float> (sr));
        bufR[static_cast<size_t> (i)] *= std::sin (kTwoPi * 185.0f * static_cast<float> (i) / static_cast<float> (sr));
    }

    dsp.processBlock (bufL.data(), bufR.data(), nullptr, nullptr, 12000, p, false, true, 0);
    const float accumulated = dsp.getMemoryState();
    check (accumulated > 0.1f, "memory accumulated");

    // Let envelope release settle over 1s of silence, then verify memory holds permanently
    std::vector<float> settleL (48000, 0.0f);
    std::vector<float> settleR (48000, 0.0f);
    dsp.processBlock (settleL.data(), settleR.data(), nullptr, nullptr, 48000, p, false, false, 12000);
    const float heldAfterSettle = dsp.getMemoryState();
    check (heldAfterSettle >= accumulated, "memory did not decay during silence");

    std::vector<float> silenceL (12000, 0.0f);
    std::vector<float> silenceR (12000, 0.0f);
    dsp.processBlock (silenceL.data(), silenceR.data(), nullptr, nullptr, 12000, p, false, false, 60000);
    const float held = dsp.getMemoryState();
    check (std::abs (held - heldAfterSettle) < 1.0e-5f, "memory held permanently");

    // Reset trigger smoothly decays memory back to ~0
    p.memoryReset = true;
    std::vector<float> resetL (4800, 0.0f);
    std::vector<float> resetR (4800, 0.0f);
    dsp.processBlock (resetL.data(), resetR.data(), nullptr, nullptr, 4800, p, false, false, 72000);
    check (allFinite (resetL) && allFinite (resetR), "memory reset finite");
    check (dsp.getMemoryState() < 0.01f, "memory reset cleared");
    std::cout << "[PASS] Memory accumulation (" << accumulated << "), hold (" << held << "), and reset (" << dsp.getMemoryState() << ")\n";
}

void testOfflineDeterminismAndEdgeCases()
{
    const double rates[] = { 44100.0, 48000.0, 96000.0 };
    const int sliceSizes[] = { 1, 13, 257, 1024 };

    GravityParams p;
    p.scBlend = 0.4f;
    p.scGainDb = 3.0f;
    p.stiffAmount = 0.6f;
    p.dilationDepth = 0.5f;
    p.dilationDrag = -0.4f;
    p.inspiralMix = 0.45f;
    p.inspiralSource = 2;
    p.memoryDepth = 0.6f;
    p.memoryRate = 0.7f;

    for (double sr : rates)
    {
        constexpr int totalSamples = 4096;
        std::vector<float> srcL (totalSamples), srcR (totalSamples), scL (totalSamples), scR (totalSamples);
        for (int i = 0; i < totalSamples; ++i)
        {
            srcL[static_cast<size_t> (i)] = 0.6f * std::sin (kTwoPi * 261.63f * static_cast<float> (i) / static_cast<float> (sr));
            srcR[static_cast<size_t> (i)] = 0.5f * std::cos (kTwoPi * 329.63f * static_cast<float> (i) / static_cast<float> (sr));
            scL[static_cast<size_t> (i)] = 0.4f * std::sin (kTwoPi * 110.0f * static_cast<float> (i) / static_cast<float> (sr));
            scR[static_cast<size_t> (i)] = scL[static_cast<size_t> (i)];
        }

        auto renderOffline = [&] () {
            GravityEngineDsp dsp;
            dsp.prepare (sr);
            dsp.snapParameters (p);

            std::vector<float> outL = srcL;
            std::vector<float> outR = srcR;

            // Zero-sample block must be harmless
            dsp.processBlock (outL.data(), outR.data(), scL.data(), scR.data(), 0, p, true, true, 0);

            int pos = 0;
            size_t sliceIdx = 0U;
            while (pos < totalSamples)
            {
                const int block = std::min (sliceSizes[sliceIdx % 4U], totalSamples - pos);
                dsp.processBlock (outL.data() + pos,
                                  outR.data() + pos,
                                  scL.data() + pos,
                                  scR.data() + pos,
                                  block,
                                  p,
                                  true,
                                  pos == 0,
                                  static_cast<int64_t> (pos));
                pos += block;
                ++sliceIdx;
            }
            check (allFinite (outL) && allFinite (outR), "offline render finite");
            return std::pair<std::vector<float>, std::vector<float>> (std::move (outL), std::move (outR));
        };

        const auto runA = renderOffline();
        const auto runB = renderOffline();
        check (std::memcmp (runA.first.data(), runB.first.data(), totalSamples * sizeof (float)) == 0, "offline L deterministic");
        check (std::memcmp (runA.second.data(), runB.second.data(), totalSamples * sizeof (float)) == 0, "offline R deterministic");
    }
    std::cout << "[PASS] Offline determinism (bit-identical across 44.1/48/96 kHz & odd blocks)\n";
}

void testLigoCsvAndTelemetry()
{
    constexpr double sr = 48000.0;
    constexpr int numSamples = 4096;

    // Build synthetic 2-column GWOSC-style LIGO strain CSV at 1e-21 scale
    std::ostringstream csv;
    csv << "# GW150914 synthetic test strain\n";
    csv << "time,strain\n";
    for (int i = 0; i < 256; ++i)
    {
        const double t = static_cast<double> (i) / 256.0;
        const double chirp = std::sin (2.0 * 3.141592653589793 * (2.0 + 18.0 * t * t) * t);
        const double env = std::exp (-std::pow ((t - 0.72) * 5.5, 2.0));
        const double strain = (1.2e-21 * chirp * env) + 0.3e-21; // includes DC offset
        csv << t << "," << strain << "\n";
    }

    GravityEngineDsp dspNoLigo;
    GravityEngineDsp dspWithLigo;
    dspNoLigo.prepare (sr);
    dspWithLigo.prepare (sr);

    check (dspWithLigo.getLigoBuffer().loadFromCsvText (csv.str()), "LIGO CSV parse & normalize");
    check (dspWithLigo.getLigoBuffer().isLoaded(), "LIGO buffer marked loaded");

    std::array<float, 256> preview {};
    check (dspWithLigo.getLigoBuffer().copyPreview (preview), "LIGO preview copy");

    auto p = makeNeutralParams();
    p.inspiralMix = 0.85f;
    p.inspiralSource = 1; // Binary Merger LFO / LIGO strain lookup
    p.inspiralFreqHz = 180.0f;
    p.inspiralRingdown = 0.65f;
    p.inspiralLfoRateHz = 1.25f;
    p.memoryDepth = 0.5f;
    p.memoryRate = 0.6f;

    dspNoLigo.snapParameters (p);
    dspWithLigo.snapParameters (p);

    std::vector<float> l0 (numSamples), r0 (numSamples), l1 (numSamples), r1 (numSamples);
    for (int i = 0; i < numSamples; ++i)
    {
        const float s = 0.6f * std::sin (kTwoPi * 220.0f * static_cast<float> (i) / static_cast<float> (sr));
        l0[static_cast<size_t> (i)] = s;
        r0[static_cast<size_t> (i)] = s;
        l1[static_cast<size_t> (i)] = s;
        r1[static_cast<size_t> (i)] = s;
    }

    dspNoLigo.processBlock (l0.data(), r0.data(), nullptr, nullptr, numSamples, p, false, true, 0);
    dspWithLigo.processBlock (l1.data(), r1.data(), nullptr, nullptr, numSamples, p, false, true, 0);

    check (allFinite (l1) && allFinite (r1), "LIGO inspiral output finite");
    const double ligoDelta = rmsDiff (l0, l1, 256U);
    check (ligoDelta > 0.005, "LIGO strain modulates Inspiral output");

    auto& tel = dspWithLigo.getTelemetry();
    check (tel.metrics.ligoActive.load (std::memory_order_relaxed), "telemetry ligoActive true");
    check (tel.metrics.memoryAvg.load (std::memory_order_relaxed) > 0.0f, "telemetry memoryAvg updated");

    std::array<WaveSample, 512> popped {};
    const size_t poppedCount = tel.waveFifo.pop (popped.data(), popped.size());
    check (poppedCount > 100U, "telemetry waveFifo populated");

    dspWithLigo.getLigoBuffer().clear();
    check (! dspWithLigo.getLigoBuffer().isLoaded(), "LIGO buffer cleared");

    std::cout << "[PASS] LIGO .csv parser (1e-21 scale), Inspiral lookup (delta=" << ligoDelta
              << "), & lock-free telemetry FIFO (samples=" << poppedCount << ")\n";
}

void testPaulStretchAndFreeze()
{
    constexpr double sr = 48000.0;
    constexpr int chordSamples = 24000;  // 0.5 s stereo chord
    constexpr int silenceSamples = 96000; // 2.0 s silence under Freeze

    auto renderStretch = [&] (bool offline) {
        GravityEngineDsp dsp;
        dsp.prepare (sr);

        auto p = makeNeutralParams();
        p.dilationDepth = 0.25f;
        p.dilationDrag = 0.35f;
        p.dilationStretch = 0.55f;
        p.dilationGrainSizeMs = 240.0f;
        p.dilationStretchMix = 0.85f;
        dsp.snapParameters (p);

        std::vector<float> dryL (chordSamples), dryR (chordSamples);
        std::vector<float> outL (chordSamples), outR (chordSamples);
        for (int i = 0; i < chordSamples; ++i)
        {
            const float t = static_cast<float> (i) / static_cast<float> (sr);
            const float sL = 0.45f * std::sin (kTwoPi * 220.0f * t) + 0.30f * std::sin (kTwoPi * 329.63f * t);
            const float sR = 0.45f * std::sin (kTwoPi * 220.0f * t) + 0.30f * std::sin (kTwoPi * 440.0f * t);
            dryL[static_cast<size_t> (i)] = sL;
            dryR[static_cast<size_t> (i)] = sR;
            outL[static_cast<size_t> (i)] = sL;
            outR[static_cast<size_t> (i)] = sR;
        }

        dsp.processBlock (outL.data(), outR.data(), nullptr, nullptr, chordSamples, p, offline, true, 0);
        check (allFinite (outL) && allFinite (outR), "PaulStretch chord finite");
        const double stretchDiff = rmsDiff (dryL, outL, 4096U);
        check (stretchDiff > 0.05, "PaulStretch modulates output audibly");
        check (dsp.getTelemetry().metrics.dilationStretchNorm.load (std::memory_order_relaxed) > 0.3f, "telemetry stretchNorm > 0.3");
        check (! dsp.getTelemetry().metrics.dilationFrozen.load (std::memory_order_relaxed), "not frozen below 0.85");

        // Engage Event-Horizon Freeze and feed 2 seconds of pure silence
        p.dilationStretch = 0.95f;
        std::vector<float> frozenL (silenceSamples, 0.0f);
        std::vector<float> frozenR (silenceSamples, 0.0f);
        dsp.processBlock (frozenL.data(), frozenR.data(), nullptr, nullptr, silenceSamples, p, offline, false, chordSamples);
        check (allFinite (frozenL) && allFinite (frozenR), "Event Horizon Freeze finite");
        check (dsp.getTelemetry().metrics.dilationFrozen.load (std::memory_order_relaxed), "telemetry dilationFrozen true");

        // Check second half of the 2s silence buffer sustains lush frozen cloud
        double tailSumSq = 0.0;
        for (int i = silenceSamples / 2; i < silenceSamples; ++i)
        {
            const double s = static_cast<double> (frozenL[static_cast<size_t> (i)]);
            tailSumSq += s * s;
        }
        const double tailRms = std::sqrt (tailSumSq / static_cast<double> (silenceSamples / 2));
        check (tailRms > 0.015, "Event Horizon Freeze sustains captured cloud indefinitely");

        return std::pair<std::vector<float>, std::vector<float>> (std::move (frozenL), std::move (frozenR));
    };

    const auto runA = renderStretch (true);
    const auto runB = renderStretch (true);
    check (std::memcmp (runA.first.data(), runB.first.data(), silenceSamples * sizeof (float)) == 0, "Freeze offline L deterministic");
    check (std::memcmp (runA.second.data(), runB.second.data(), silenceSamples * sizeof (float)) == 0, "Freeze offline R deterministic");
    std::cout << "[PASS] PaulStretch (1x-8x), Event-Horizon Freeze infinite sustain, & offline determinism\n";
}
} // namespace

int main()
{
    testStiffnessTransparencyAndHarmonics();
    testDilationFrameDragging();
    testInspiralAndSidechain();
    testMemoryAccumulationAndReset();
    testOfflineDeterminismAndEdgeCases();
    testLigoCsvAndTelemetry();
    testPaulStretchAndFreeze();
    std::cout << "All GravityEngine DSP tests passed!\n";
    return 0;
}
