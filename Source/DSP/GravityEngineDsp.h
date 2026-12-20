#pragma once

#include "DilationModule.h"
#include "DspUtils.h"
#include "InspiralModule.h"
#include "LigoTable.h"
#include "MemoryModule.h"
#include "StiffnessModule.h"
#include "TelemetryFifo.h"
#include <cmath>
#include <cstdint>
#include <vector>

namespace gravity::dsp
{

struct GravityParams
{
    float scBlend = 0.0f;
    float scGainDb = 0.0f;

    float stiffAmount = 0.35f;
    float stiffThresholdDb = -18.0f;
    float stiffFreqHz = 2600.0f;
    float stiffQ = 10.0f;

    float dilationDepth = 0.30f;
    float dilationDrag = 0.25f;
    float dilationMass = 0.45f;
    float dilationStretch = 0.0f;
    float dilationGrainSizeMs = 250.0f;
    float dilationStretchMix = 0.55f;

    float inspiralMix = 0.30f;
    int inspiralSource = 0;
    float inspiralFreqHz = 140.0f;
    float inspiralRingdown = 0.55f;
    float inspiralLfoRateHz = 0.25f;

    float memoryDepth = 0.35f;
    float memoryRate = 0.40f;
    bool memoryReset = false;

    float masterMix = 1.0f;
    float outputGainDb = 0.0f;
};

class GravityEngineDsp
{
public:
    void prepare (double newSampleRate)
    {
        sampleRate = std::max (newSampleRate, 1000.0);

        mainEnv.prepare (sampleRate);
        sidechainEnv.prepare (sampleRate);

        stiffness.prepare (sampleRate);
        dilation.prepare (sampleRate);
        inspiral.prepare (sampleRate);
        memory.prepare (sampleRate);

        scBlendSmoother.prepare (sampleRate, 12.0);
        scGainSmoother.prepare (sampleRate, 12.0);
        masterMixSmoother.prepare (sampleRate, 12.0);
        outputGainSmoother.prepare (sampleRate, 12.0);

        constexpr size_t kChunk = static_cast<size_t> (StiffnessModule::kMaxChunkSize);
        dryLBuf.assign (kChunk, 0.0f);
        dryRBuf.assign (kChunk, 0.0f);
        scEnvLBuf.assign (kChunk, 0.0f);
        scEnvRBuf.assign (kChunk, 0.0f);
        modEnvLBuf.assign (kChunk, 0.0f);
        modEnvRBuf.assign (kChunk, 0.0f);
        modLinkedBuf.assign (kChunk, 0.0f);
        modDiffBuf.assign (kChunk, 0.0f);
        modStrainBuf.assign (kChunk, 0.0f);
        mixBuf.assign (kChunk, 1.0f);
        outGainBuf.assign (kChunk, 1.0f);

        reset();
    }

    void reset() noexcept
    {
        mainEnv.reset();
        sidechainEnv.reset();
        stiffness.reset();
        dilation.reset();
        inspiral.reset();
        memory.reset();
        telemetry.reset();
        waveDecimCounter = 0U;
    }

    void snapParameters (const GravityParams& p) noexcept
    {
        scBlendSmoother.reset (clampf (p.scBlend, 0.0f, 1.0f));
        scGainSmoother.reset (dbToGain (clampf (p.scGainDb, -24.0f, 36.0f)));
        masterMixSmoother.reset (clampf (p.masterMix, 0.0f, 1.0f));
        outputGainSmoother.reset (dbToGain (clampf (p.outputGainDb, -24.0f, 12.0f)));

        stiffness.snapParameters (p.stiffAmount, p.stiffThresholdDb, p.stiffFreqHz, p.stiffQ);
        dilation.snapParameters (p.dilationDepth, p.dilationDrag, p.dilationMass,
                                 p.dilationStretch, p.dilationGrainSizeMs, p.dilationStretchMix);
        inspiral.snapParameters (p.inspiralMix, p.inspiralFreqHz, p.inspiralRingdown, p.inspiralLfoRateHz);
        memory.snapParameters (p.memoryDepth, p.memoryRate);
    }

    void processBlock (float* mainL,
                       float* mainR,
                       const float* scL,
                       const float* scR,
                       int numSamples,
                       const GravityParams& p,
                       bool nonRealtime,
                       bool playHeadJumped,
                       int64_t playHeadSample) noexcept
    {
        if (numSamples <= 0 || mainL == nullptr || mainR == nullptr)
            return;

        if (playHeadJumped)
            inspiral.setPhaseFromSampleTime (playHeadSample, p.inspiralLfoRateHz);

        scBlendSmoother.setTarget (clampf (p.scBlend, 0.0f, 1.0f));
        scGainSmoother.setTarget (dbToGain (clampf (p.scGainDb, -24.0f, 36.0f)));
        masterMixSmoother.setTarget (clampf (p.masterMix, 0.0f, 1.0f));
        outputGainSmoother.setTarget (dbToGain (clampf (p.outputGainDb, -24.0f, 12.0f)));

        stiffness.setTargets (p.stiffAmount, p.stiffThresholdDb, p.stiffFreqHz, p.stiffQ);
        dilation.setTargets (p.dilationDepth, p.dilationDrag, p.dilationMass,
                             p.dilationStretch, p.dilationGrainSizeMs, p.dilationStretchMix);
        inspiral.setTargets (p.inspiralMix, p.inspiralFreqHz, p.inspiralRingdown, p.inspiralLfoRateHz);
        memory.setTargets (p.memoryDepth, p.memoryRate);

        const bool hasSidechain = (scL != nullptr && scR != nullptr);
        const LigoStrainBuffer::ScopedAudioSlot ligoGuard (ligoBuffer);
        const LigoSlot* ligoSlot = ligoGuard.get();

        float sumSqL = 0.0f;
        float sumSqR = 0.0f;
        float sumDiff = 0.0f;
        float maxStiffAlpha = 0.0f;
        float maxStiffShock = 0.0f;

        int offset = 0;
        while (offset < numSamples)
        {
            const int chunk = std::min (numSamples - offset, StiffnessModule::kMaxChunkSize);

            for (int i = 0; i < chunk; ++i)
            {
                const size_t idx = static_cast<size_t> (i);
                const float dryL = sanitizeFloat (mainL[offset + i]);
                const float dryR = sanitizeFloat (mainR[offset + i]);
                dryLBuf[idx] = dryL;
                dryRBuf[idx] = dryR;

                const float scBlend = scBlendSmoother.next();
                const float scGain = scGainSmoother.next();
                mixBuf[idx] = masterMixSmoother.next();
                outGainBuf[idx] = outputGainSmoother.next();

                const EnvelopeState mEnv = mainEnv.process (dryL, dryR);
                EnvelopeState sEnv {};
                if (hasSidechain)
                {
                    const float sL = sanitizeFloat (scL[offset + i]) * scGain;
                    const float sR = sanitizeFloat (scR[offset + i]) * scGain;
                    sEnv = sidechainEnv.process (sL, sR);
                }
                else
                {
                    sEnv = sidechainEnv.process (0.0f, 0.0f);
                }

                const float effectiveBlend = hasSidechain ? scBlend : 0.0f;
                scEnvLBuf[idx] = effectiveBlend * sEnv.envL;
                scEnvRBuf[idx] = effectiveBlend * sEnv.envR;
                modEnvLBuf[idx] = mEnv.envL + effectiveBlend * (sEnv.envL - mEnv.envL);
                modEnvRBuf[idx] = mEnv.envR + effectiveBlend * (sEnv.envR - mEnv.envR);
                modLinkedBuf[idx] = mEnv.envLinked + effectiveBlend * (sEnv.envLinked - mEnv.envLinked);
                modDiffBuf[idx] = mEnv.envDiff + effectiveBlend * (sEnv.envDiff - mEnv.envDiff);
                modStrainBuf[idx] = mEnv.strainRate + effectiveBlend * (sEnv.strainRate - mEnv.strainRate);

                mainL[offset + i] = dryL;
                mainR[offset + i] = dryR;
            }

            stiffness.processBlock (mainL + offset,
                                    mainR + offset,
                                    hasSidechain ? scEnvLBuf.data() : nullptr,
                                    hasSidechain ? scEnvRBuf.data() : nullptr,
                                    chunk);

            maxStiffAlpha = std::max (maxStiffAlpha, stiffness.getLastAlpha());
            maxStiffShock = std::max (maxStiffShock, stiffness.getLastExcess());

            for (int i = 0; i < chunk; ++i)
            {
                const size_t idx = static_cast<size_t> (i);
                float wetL = mainL[offset + i];
                float wetR = mainR[offset + i];

                dilation.processSample (wetL, wetR, modLinkedBuf[idx], modDiffBuf[idx], nonRealtime);
                inspiral.processSample (wetL, wetR, modLinkedBuf[idx], modStrainBuf[idx], p.inspiralSource, ligoSlot);
                memory.processSample (wetL, wetR, modEnvLBuf[idx], modEnvRBuf[idx], p.memoryReset, nonRealtime);

                const float dryL = dryLBuf[idx];
                const float dryR = dryRBuf[idx];
                const float outL = softLimit ((dryL + mixBuf[idx] * (wetL - dryL)) * outGainBuf[idx]);
                const float outR = softLimit ((dryR + mixBuf[idx] * (wetR - dryR)) * outGainBuf[idx]);

                mainL[offset + i] = sanitizeFloat (outL);
                mainR[offset + i] = sanitizeFloat (outR);

                sumSqL += outL * outL;
                sumSqR += outR * outR;
                sumDiff += std::abs (outL - outR);

                if ((waveDecimCounter++ & 7U) == 0U)
                    telemetry.waveFifo.push ({ outL, outR, inspiral.getLastStrain() });
            }

            offset += chunk;
        }

        const float invN = 1.0f / static_cast<float> (numSamples);
        telemetry.metrics.inputRmsL.store (std::sqrt (sumSqL * invN), std::memory_order_relaxed);
        telemetry.metrics.inputRmsR.store (std::sqrt (sumSqR * invN), std::memory_order_relaxed);
        telemetry.metrics.stereoDiff.store (sumDiff * invN, std::memory_order_relaxed);
        telemetry.metrics.dilationWellNorm.store (dilation.getWellNorm(), std::memory_order_relaxed);
        telemetry.metrics.dilationDragNorm.store (dilation.getDragNorm(), std::memory_order_relaxed);
        telemetry.metrics.dilationStretchNorm.store (dilation.getStretchNorm(), std::memory_order_relaxed);
        telemetry.metrics.dilationFrozen.store (dilation.isFrozen(), std::memory_order_relaxed);
        telemetry.metrics.stiffnessAlpha.store (maxStiffAlpha, std::memory_order_relaxed);
        telemetry.metrics.stiffnessShock.store (clampf (maxStiffShock * 2.5f, 0.0f, 1.0f), std::memory_order_relaxed);
        telemetry.metrics.inspiralPhase.store (inspiral.getLastPhase(), std::memory_order_relaxed);
        telemetry.metrics.inspiralPitchNorm.store (inspiral.getLastPitchNorm(), std::memory_order_relaxed);
        telemetry.metrics.inspiralAmpNorm.store (inspiral.getLastAmpNorm(), std::memory_order_relaxed);
        telemetry.metrics.inspiralStrain.store (inspiral.getLastStrain(), std::memory_order_relaxed);
        telemetry.metrics.memoryL.store (memory.getMemoryL(), std::memory_order_relaxed);
        telemetry.metrics.memoryR.store (memory.getMemoryR(), std::memory_order_relaxed);
        telemetry.metrics.memoryAvg.store (memory.getMemoryState(), std::memory_order_relaxed);
        telemetry.metrics.ligoActive.store (ligoSlot != nullptr, std::memory_order_relaxed);
        telemetry.metrics.sidechainActive.store (hasSidechain, std::memory_order_relaxed);
        telemetry.metrics.offlineActive.store (nonRealtime, std::memory_order_relaxed);
        if (memory.consumeResetEdge())
            telemetry.metrics.resetPulseCount.fetch_add (1U, std::memory_order_relaxed);
    }

    float getMemoryState() const noexcept { return memory.getMemoryState(); }
    TelemetryBridge& getTelemetry() noexcept { return telemetry; }
    LigoStrainBuffer& getLigoBuffer() noexcept { return ligoBuffer; }
    const LigoStrainBuffer& getLigoBuffer() const noexcept { return ligoBuffer; }

private:
    double sampleRate = 48000.0;
    EnvelopeDetector mainEnv;
    EnvelopeDetector sidechainEnv;

    StiffnessModule stiffness;
    DilationModule dilation;
    InspiralModule inspiral;
    MemoryModule memory;

    OnePoleSmoother scBlendSmoother;
    OnePoleSmoother scGainSmoother;
    OnePoleSmoother masterMixSmoother;
    OnePoleSmoother outputGainSmoother;

    TelemetryBridge telemetry;
    LigoStrainBuffer ligoBuffer;
    uint32_t waveDecimCounter = 0U;

    std::vector<float> dryLBuf;
    std::vector<float> dryRBuf;
    std::vector<float> scEnvLBuf;
    std::vector<float> scEnvRBuf;
    std::vector<float> modEnvLBuf;
    std::vector<float> modEnvRBuf;
    std::vector<float> modLinkedBuf;
    std::vector<float> modDiffBuf;
    std::vector<float> modStrainBuf;
    std::vector<float> mixBuf;
    std::vector<float> outGainBuf;
};

} // namespace gravity::dsp
