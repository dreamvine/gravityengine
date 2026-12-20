#pragma once

#include "DspUtils.h"
#include <juce_dsp/juce_dsp.h>
#include <algorithm>
#include <cmath>
#include <memory>

namespace gravity::dsp
{

class StiffnessModule
{
public:
    static constexpr int kMaxChunkSize = 2048;

    void prepare (double newSampleRate)
    {
        sampleRate = std::max (newSampleRate, 1000.0);

        amountSmoother.prepare (sampleRate, 18.0);
        thresholdSmoother.prepare (sampleRate, 18.0);
        freqSmoother.prepare (sampleRate, 20.0);
        qSmoother.prepare (sampleRate, 20.0);
        driveGainSmoother.prepare (sampleRate, 20.0);
        wetBlendSmoother.prepare (sampleRate, 20.0);

        // 20 ms RMS envelope detector coefficient
        rmsCoeff = static_cast<float> (1.0 - std::exp (-1.0 / (0.020 * sampleRate)));
        // ~140 Hz 1-pole pre-emphasis high-pass coefficient
        preHpCoeff = static_cast<float> (1.0 - std::exp (-kTwoPi * 140.0 / sampleRate));
        // ~4.8 kHz 1-pole stage (cascaded with 12 dB/oct ZDF LP = 18 dB/oct)
        postLp1Coeff = static_cast<float> (1.0 - std::exp (-kTwoPi * 4800.0 / sampleRate));
        // ~12 Hz DC blocker at 4x oversampled rate
        dcBlockCoeff = static_cast<float> (1.0 - std::exp (-kTwoPi * 12.0 / (sampleRate * 4.0)));

        for (int ch = 0; ch < 2; ++ch)
        {
            mode1[ch].prepare (sampleRate);
            mode2[ch].prepare (sampleRate);
            postLp2[ch].prepare (sampleRate);
            postLp2[ch].setParameters (4800.0f, 0.707f);
        }

        // 4x oversampling (factor = 2 => 2^2 = 4x) with IIR polyphase half-band filtering
        oversampling = std::make_unique<juce::dsp::Oversampling<float>> (
            2, 2, juce::dsp::Oversampling<float>::filterHalfBandPolyphaseIIR, true);
        oversampling->initProcessing (static_cast<size_t> (kMaxChunkSize));

        satScratch.setSize (2, kMaxChunkSize, false, true, true);
        resScratch.setSize (2, kMaxChunkSize, false, true, true);
        blendScratch.assign (static_cast<size_t> (kMaxChunkSize), 0.0f);

        reset();
    }

    void reset() noexcept
    {
        for (int ch = 0; ch < 2; ++ch)
        {
            mode1[ch].reset();
            mode2[ch].reset();
            postLp2[ch].reset();
            rmsSqState[ch] = 0.0f;
            preHpState[ch] = 0.0f;
            postLp1State[ch] = 0.0f;
            dcPrevIn[ch] = 0.0f;
            dcPrevOut[ch] = 0.0f;
        }
        if (oversampling != nullptr)
            oversampling->reset();

        driveGainSmoother.reset (1.0f);
        wetBlendSmoother.reset (0.0f);
        lastAlpha = 0.0f;
        lastExcess = 0.0f;
    }

    void snapParameters (float amount, float thresholdDb, float glassFreqHz, float glassQ) noexcept
    {
        amountSmoother.reset (clampf (amount, 0.0f, 1.0f));
        thresholdSmoother.reset (dbToGain (clampf (thresholdDb, -48.0f, 0.0f)));
        freqSmoother.reset (clampf (glassFreqHz, 400.0f, 9000.0f));
        qSmoother.reset (clampf (glassQ, 1.0f, 20.0f));
    }

    void setTargets (float amount, float thresholdDb, float glassFreqHz, float glassQ) noexcept
    {
        amountSmoother.setTarget (clampf (amount, 0.0f, 1.0f));
        thresholdSmoother.setTarget (dbToGain (clampf (thresholdDb, -48.0f, 0.0f)));
        freqSmoother.setTarget (clampf (glassFreqHz, 400.0f, 9000.0f));
        qSmoother.setTarget (clampf (glassQ, 1.0f, 20.0f));
    }

    void processBlock (float* left,
                       float* right,
                       const float* scEnvL,
                       const float* scEnvR,
                       int numSamples) noexcept
    {
        if (numSamples <= 0 || left == nullptr || right == nullptr || oversampling == nullptr)
            return;

        int offset = 0;
        while (offset < numSamples)
        {
            const int chunk = std::min (numSamples - offset, kMaxChunkSize);
            processChunk (left + offset,
                          right + offset,
                          (scEnvL != nullptr) ? (scEnvL + offset) : nullptr,
                          (scEnvR != nullptr) ? (scEnvR + offset) : nullptr,
                          chunk);
            offset += chunk;
        }
    }

    float getLastAlpha() const noexcept { return lastAlpha; }
    float getLastExcess() const noexcept { return lastExcess; }

private:
    void processChunk (float* left,
                       float* right,
                       const float* scEnvL,
                       const float* scEnvR,
                       int chunk) noexcept
    {
        const float quietFloorGain = dbToGain (-55.0f);
        float maxAlpha = 0.0f;

        float* satL = satScratch.getWritePointer (0);
        float* satR = satScratch.getWritePointer (1);
        float* resL = resScratch.getWritePointer (0);
        float* resR = resScratch.getWritePointer (1);

        // 1) Pre-emphasis (~140 Hz HPF), 20 ms RMS envelope, and parallel singing-bowl resonators
        for (int i = 0; i < chunk; ++i)
        {
            const float xL = sanitizeFloat (left[i]);
            const float xR = sanitizeFloat (right[i]);

            const float amount = amountSmoother.next();
            const float thr = thresholdSmoother.next();
            const float freq = freqSmoother.next();
            const float q = qSmoother.next();

            // 20 ms RMS envelope
            rmsSqState[0] += rmsCoeff * (xL * xL - rmsSqState[0]);
            rmsSqState[1] += rmsCoeff * (xR * xR - rmsSqState[1]);
            const float rmsL = std::sqrt (std::max (0.0f, sanitizeFloat (rmsSqState[0])));
            const float rmsR = std::sqrt (std::max (0.0f, sanitizeFloat (rmsSqState[1])));
            const float modL = (scEnvL != nullptr) ? std::max (rmsL, scEnvL[i]) : rmsL;
            const float modR = (scEnvR != nullptr) ? std::max (rmsR, scEnvR[i]) : rmsR;
            const float peakRms = std::max (modL, modR);

            // Strictly 0 wet blend below -55 dBFS for 100% transparency on quiet signals
            const float effAmount = std::pow (amount, 0.58f);
            const float effectiveThr = std::max (quietFloorGain * 1.15f, thr * 0.55f);
            const float envAlpha = (peakRms <= quietFloorGain || amount <= 1.0e-5f)
                                       ? 0.0f
                                       : smoothstep (quietFloorGain, effectiveThr + 0.02f, peakRms);

            maxAlpha = std::max (maxAlpha, envAlpha);

            const float targetBlend = envAlpha * effAmount;
            const float targetDrive = 1.0f + envAlpha * effAmount * 5.5f;
            wetBlendSmoother.setTarget (targetBlend);
            driveGainSmoother.setTarget (targetDrive);
            const float smoothBlend = wetBlendSmoother.next();
            const float smoothDrive = driveGainSmoother.next();
            blendScratch[static_cast<size_t> (i)] = smoothBlend;

            // Gentle ~140 Hz pre-emphasis high-pass before saturator
            preHpState[0] += preHpCoeff * (xL - preHpState[0]);
            preHpState[1] += preHpCoeff * (xR - preHpState[1]);
            const float hpL = sanitizeFloat (xL - preHpState[0]);
            const float hpR = sanitizeFloat (xR - preHpState[1]);

            satL[i] = hpL * smoothDrive;
            satR[i] = hpR * smoothDrive;

            // Parallel singing-bowl golden-ratio resonators fed from clean pre-filtered signal (Q <= 2.4)
            const float maxModeFreq = static_cast<float> (sampleRate) * 0.40f;
            const float f1L = clampf (freq * 0.985f, 200.0f, maxModeFreq);
            const float f1R = clampf (freq * 1.015f, 200.0f, maxModeFreq);
            const float f2L = clampf (f1L * 1.618034f, 200.0f, maxModeFreq);
            const float f2R = clampf (f1R * 1.618034f, 200.0f, maxModeFreq);

            const float modQ1 = clampf (1.1f + (q - 1.0f) * (1.1f / 19.0f), 1.1f, 2.2f);
            const float modQ2 = clampf (modQ1 * 1.09f, 1.1f, 2.4f);
            mode1[0].setParameters (f1L, modQ1);
            mode1[1].setParameters (f1R, modQ1);
            mode2[0].setParameters (f2L, modQ2);
            mode2[1].setParameters (f2R, modQ2);

            const float r1L = mode1[0].processBandpass (hpL);
            const float r2L = mode2[0].processBandpass (hpL);
            const float r1R = mode1[1].processBandpass (hpR);
            const float r2R = mode2[1].processBandpass (hpR);
            resL[i] = (0.65f * r1L + 0.45f * r2L) * 0.85f;
            resR[i] = (0.65f * r1R + 0.45f * r2R) * 0.85f;
        }

        // 2) 4x Oversampled asymmetric tube/tape saturation + DC blocker
        juce::dsp::AudioBlock<float> satBlock (satScratch.getArrayOfWritePointers(), 2, static_cast<size_t> (chunk));
        auto osBlock = oversampling->processSamplesUp (satBlock);
        const size_t osSamples = osBlock.getNumSamples();

        constexpr float kBias = 0.14f;
        const float tanhBias = std::tanh (kBias);

        for (size_t ch = 0U; ch < 2U; ++ch)
        {
            float* osPtr = osBlock.getChannelPointer (ch);
            float dcX = dcPrevIn[ch];
            float dcY = dcPrevOut[ch];

            for (size_t s = 0U; s < osSamples; ++s)
            {
                const float u = osPtr[s];
                // Smooth asymmetric tube/tape curve: tanh + subtle 2nd harmonic warmth
                const float asym = std::tanh (u + kBias) - tanhBias + 0.08f * (u * u) / (1.0f + std::abs (u));
                // 1-pole DC blocker at ~12 Hz (4x rate)
                const float dcOut = asym - dcX + (1.0f - dcBlockCoeff) * dcY;
                dcX = asym;
                dcY = sanitizeFloat (dcOut);
                osPtr[s] = dcY;
            }

            dcPrevIn[ch] = dcX;
            dcPrevOut[ch] = dcY;
        }

        oversampling->processSamplesDown (satBlock);

        // 3) Post-distortion 18 dB/oct warmth low-pass (~4.8 kHz) + parallel resonator blend
        float maxExcess = 0.0f;
        for (int i = 0; i < chunk; ++i)
        {
            const float blend = blendScratch[static_cast<size_t> (i)];
            if (blend <= 1.0e-5f)
            {
                // Still keep post-filter states relaxed cleanly
                postLp1State[0] *= 0.99f;
                postLp1State[1] *= 0.99f;
                continue;
            }

            // 18 dB/oct = 12 dB/oct ZDF LP + 6 dB/oct 1-pole LP at ~4.8 kHz
            const float lp12L = postLp2[0].processLowpass (satL[i]);
            const float lp12R = postLp2[1].processLowpass (satR[i]);
            postLp1State[0] += postLp1Coeff * (lp12L - postLp1State[0]);
            postLp1State[1] += postLp1Coeff * (lp12R - postLp1State[1]);

            const float warmSatL = sanitizeFloat (postLp1State[0]) * 0.78f;
            const float warmSatR = sanitizeFloat (postLp1State[1]) * 0.78f;

            const float wetL = warmSatL + resL[i] * 0.65f;
            const float wetR = warmSatR + resR[i] * 0.65f;

            maxExcess = std::max (maxExcess, std::max (std::abs (wetL), std::abs (wetR)) * blend);

            left[i] = sanitizeFloat (left[i] + blend * (wetL - left[i] * 0.25f));
            right[i] = sanitizeFloat (right[i] + blend * (wetR - right[i] * 0.25f));
        }

        lastAlpha = maxAlpha;
        lastExcess = maxExcess;
    }

    double sampleRate = 48000.0;
    OnePoleSmoother amountSmoother;
    OnePoleSmoother thresholdSmoother;
    OnePoleSmoother freqSmoother;
    OnePoleSmoother qSmoother;
    OnePoleSmoother driveGainSmoother;
    OnePoleSmoother wetBlendSmoother;

    ZdfSvf mode1[2];
    ZdfSvf mode2[2];
    ZdfSvf postLp2[2];

    std::unique_ptr<juce::dsp::Oversampling<float>> oversampling;
    juce::AudioBuffer<float> satScratch;
    juce::AudioBuffer<float> resScratch;
    std::vector<float> blendScratch;

    float rmsCoeff = 0.001f;
    float preHpCoeff = 0.018f;
    float postLp1Coeff = 0.45f;
    float dcBlockCoeff = 0.0004f;
    float rmsSqState[2] = { 0.0f, 0.0f };
    float preHpState[2] = { 0.0f, 0.0f };
    float postLp1State[2] = { 0.0f, 0.0f };
    float dcPrevIn[2] = { 0.0f, 0.0f };
    float dcPrevOut[2] = { 0.0f, 0.0f };
    float lastAlpha = 0.0f;
    float lastExcess = 0.0f;
};

} // namespace gravity::dsp
