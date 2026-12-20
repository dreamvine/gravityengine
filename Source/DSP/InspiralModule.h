#pragma once

#include "DspUtils.h"
#include "LigoTable.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace gravity::dsp
{

class InspiralModule
{
public:
    void prepare (double newSampleRate) noexcept
    {
        sampleRate = std::max (newSampleRate, 1000.0);

        mixSmoother.prepare (sampleRate, 15.0);
        freqSmoother.prepare (sampleRate, 20.0);
        ringdownSmoother.prepare (sampleRate, 20.0);
        lfoRateSmoother.prepare (sampleRate, 25.0);
        pitchModSmoother.prepare (sampleRate, 15.0);
        ampWeightSmoother.prepare (sampleRate, 15.0);

        for (int ch = 0; ch < 2; ++ch)
        {
            fundSvf[ch].prepare (sampleRate);
            quadSvf[ch].prepare (sampleRate);
            postLp[ch].prepare (sampleRate);
            postLp[ch].setParameters (4000.0f, 0.707f);
        }

        reset();
    }

    void reset() noexcept
    {
        lfoPhase = 0.0;
        lastPhase = 0.0f;
        lastPitchNorm = 0.0f;
        lastAmpNorm = 0.0f;
        lastStrain = 0.0f;
        pitchModSmoother.reset (0.0f);
        ampWeightSmoother.reset (0.35f);
        for (int ch = 0; ch < 2; ++ch)
        {
            fundSvf[ch].reset();
            quadSvf[ch].reset();
            postLp[ch].reset();
        }
    }

    void setPhaseFromSampleTime (int64_t samplePos, float lfoRateHz) noexcept
    {
        const double rate = static_cast<double> (clampf (lfoRateHz, 0.05f, 4.0f));
        const double cycles = (static_cast<double> (samplePos) * rate) / sampleRate;
        double frac = cycles - std::floor (cycles);
        if (frac < 0.0)
            frac += 1.0;
        lfoPhase = frac;
    }

    void snapParameters (float mix, float baseFreqHz, float ringdown, float lfoRateHz) noexcept
    {
        mixSmoother.reset (clampf (mix, 0.0f, 1.0f));
        freqSmoother.reset (clampf (baseFreqHz, 40.0f, 1200.0f));
        ringdownSmoother.reset (clampf (ringdown, 0.0f, 1.0f));
        lfoRateSmoother.reset (clampf (lfoRateHz, 0.05f, 4.0f));
    }

    void setTargets (float mix, float baseFreqHz, float ringdown, float lfoRateHz) noexcept
    {
        mixSmoother.setTarget (clampf (mix, 0.0f, 1.0f));
        freqSmoother.setTarget (clampf (baseFreqHz, 40.0f, 1200.0f));
        ringdownSmoother.setTarget (clampf (ringdown, 0.0f, 1.0f));
        lfoRateSmoother.setTarget (clampf (lfoRateHz, 0.05f, 4.0f));
    }

    void processSample (float& left,
                        float& right,
                        float modEnv,
                        float strainRate,
                        int sourceMode,
                        const LigoSlot* ligoSlot = nullptr) noexcept
    {
        const float mix = mixSmoother.next();
        const float baseFreq = freqSmoother.next();
        const float ringdown = ringdownSmoother.next();
        const float lfoRate = lfoRateSmoother.next();

        // Advance binary-merger LFO continuously so phase remains sample-accurate
        const float u = static_cast<float> (lfoPhase);
        lfoPhase += static_cast<double> (lfoRate) / sampleRate;
        if (lfoPhase >= 1.0)
            lfoPhase -= std::floor (lfoPhase);

        float chirpPitchNorm = 0.0f;
        float chirpAmpNorm = 0.0f;
        float activeStrain = 0.0f;

        if (ligoSlot != nullptr && ligoSlot->valid)
        {
            const float fIdx = clampf (u, 0.0f, 1.0f) * static_cast<float> (kLigoTableSize - 1U);
            const size_t i0 = static_cast<size_t> (fIdx);
            const size_t i1 = std::min (i0 + 1U, kLigoTableSize - 1U);
            const float frac = fIdx - static_cast<float> (i0);

            activeStrain = ligoSlot->strain[i0] + frac * (ligoSlot->strain[i1] - ligoSlot->strain[i0]);
            chirpAmpNorm = ligoSlot->envelope[i0] + frac * (ligoSlot->envelope[i1] - ligoSlot->envelope[i0]);
            chirpPitchNorm = ligoSlot->instFreqNorm[i0] + frac * (ligoSlot->instFreqNorm[i1] - ligoSlot->instFreqNorm[i0]);
        }
        else
        {
            // Chirp + quasinormal ringdown trajectory across u in [0, 1)
            constexpr float kMergerSplit = 0.72f;
            if (u < kMergerSplit)
            {
                const float tau = clampf (1.0f - (u / kMergerSplit), 0.008f, 1.0f);
                // Physical inspiral frequency growth ~ tau^(-3/8), normalized smoothly to [0, 1]
                const float rawChirp = std::pow (tau, -0.375f) - 1.0f;
                const float maxChirp = std::pow (0.008f, -0.375f) - 1.0f;
                chirpPitchNorm = clampf (rawChirp / maxChirp, 0.0f, 1.0f);
                chirpAmpNorm = 0.25f + 0.75f * chirpPitchNorm;
            }
            else
            {
                const float post = (u - kMergerSplit) / (1.0f - kMergerSplit);
                const float decayRate = 4.5f - 2.8f * ringdown;
                chirpPitchNorm = 1.0f - 0.12f * post;
                chirpAmpNorm = std::exp (-decayRate * post);
            }
            activeStrain = chirpAmpNorm * std::sin (kTwoPi * (3.0f * u + 14.0f * chirpPitchNorm * u));
        }

        const float envDrive = clampf (modEnv * 1.6f + 0.35f * strainRate, 0.0f, 1.0f);

        float pitchMod = 0.0f;
        float ampWeight = 1.0f;
        if (sourceMode == 0)
        {
            // Envelope (Main / Sidechain)
            pitchMod = envDrive;
            ampWeight = 0.35f + 0.65f * envDrive;
        }
        else if (sourceMode == 1)
        {
            // Binary Merger LFO (or LIGO .CSV strain lookup)
            pitchMod = chirpPitchNorm;
            ampWeight = 0.35f + 0.65f * chirpAmpNorm;
        }
        else
        {
            // Hybrid (Envelope + LFO / LIGO)
            pitchMod = clampf (0.55f * chirpPitchNorm + 0.45f * envDrive, 0.0f, 1.0f);
            ampWeight = 0.30f + 0.70f * std::max (chirpAmpNorm, envDrive);
        }

        pitchModSmoother.setTarget (pitchMod);
        ampWeightSmoother.setTarget (ampWeight);
        const float smoothPitchMod = pitchModSmoother.next();
        const float smoothAmpWeight = ampWeightSmoother.next();

        lastPhase = u;
        lastPitchNorm = smoothPitchMod;
        lastAmpNorm = smoothAmpWeight;
        lastStrain = (sourceMode == 0) ? (envDrive * activeStrain * 0.35f) : activeStrain;

        if (mix <= 1.0e-5f)
            return;

        // Sweep up to +3.7 octaves (~140 Hz to ~1.82 kHz) with quadrupole 2x overtone;
        // 15 ms smoothed modulation and moderate Q (<= 2.5) keep sweeps liquid and musical
        const float maxAllowedFreq = static_cast<float> (sampleRate) * 0.40f;
        const float targetFreq = baseFreq * std::pow (2.0f, 3.7f * smoothPitchMod);
        const float q = 0.9f + ringdown * 1.5f;

        // Subtle h+/hx polarization offset between L and R (+/- 2.5%)
        const float fL = clampf (targetFreq * 0.975f, 30.0f, maxAllowedFreq);
        const float fR = clampf (targetFreq * 1.025f, 30.0f, maxAllowedFreq);
        const float f2L = clampf (fL * 2.0f, 30.0f, maxAllowedFreq);
        const float f2R = clampf (fR * 2.0f, 30.0f, maxAllowedFreq);

        fundSvf[0].setParameters (fL, q);
        fundSvf[1].setParameters (fR, q);
        quadSvf[0].setParameters (f2L, clampf (q * 1.04f, 0.9f, 2.5f));
        quadSvf[1].setParameters (f2R, clampf (q * 1.04f, 0.9f, 2.5f));
        postLp[0].setParameters (4000.0f, 0.707f);
        postLp[1].setParameters (4000.0f, 0.707f);

        // Clean linear resonator blend with 4 kHz low-pass post-filter (no harsh tanh clipping)
        const float normScale = 0.75f / std::sqrt (q);
        const float resL = (fundSvf[0].processBandpass (left) + 0.58f * quadSvf[0].processBandpass (left)) * normScale;
        const float resR = (fundSvf[1].processBandpass (right) + 0.58f * quadSvf[1].processBandpass (right)) * normScale;

        const float effMix = std::pow (mix, 0.62f);
        const float wetMix = effMix * smoothAmpWeight;
        const float wetL = postLp[0].processLowpass (resL * 2.4f);
        const float wetR = postLp[1].processLowpass (resR * 2.4f);
        left = sanitizeFloat (left + wetMix * (wetL - 0.22f * left));
        right = sanitizeFloat (right + wetMix * (wetR - 0.22f * right));
    }

    float getLastPhase() const noexcept { return lastPhase; }
    float getLastPitchNorm() const noexcept { return lastPitchNorm; }
    float getLastAmpNorm() const noexcept { return lastAmpNorm; }
    float getLastStrain() const noexcept { return lastStrain; }

private:
    double sampleRate = 48000.0;
    double lfoPhase = 0.0;
    float lastPhase = 0.0f;
    float lastPitchNorm = 0.0f;
    float lastAmpNorm = 0.0f;
    float lastStrain = 0.0f;
    OnePoleSmoother mixSmoother;
    OnePoleSmoother freqSmoother;
    OnePoleSmoother ringdownSmoother;
    OnePoleSmoother lfoRateSmoother;
    OnePoleSmoother pitchModSmoother;
    OnePoleSmoother ampWeightSmoother;
    ZdfSvf fundSvf[2];
    ZdfSvf quadSvf[2];
    ZdfSvf postLp[2];
};

} // namespace gravity::dsp
