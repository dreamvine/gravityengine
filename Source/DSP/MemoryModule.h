#pragma once

#include "DspUtils.h"
#include <algorithm>
#include <cmath>

namespace gravity::dsp
{

class MemoryModule
{
public:
    void prepare (double newSampleRate)
    {
        sampleRate = std::max (newSampleRate, 1000.0);

        depthSmoother.prepare (sampleRate, 25.0);
        rateSmoother.prepare (sampleRate, 25.0);
        memSmoothL.prepare (sampleRate, 25.0);
        memSmoothR.prepare (sampleRate, 25.0);

        detuneDelayL.prepare (sampleRate, 0.08);
        detuneDelayR.prepare (sampleRate, 0.08);

        windowSamples = clampf (static_cast<float> (sampleRate) * 0.040f, 64.0f, 3840.0f);
        resetFadeCoeff = static_cast<float> (1.0 - std::exp (-1.0 / (0.015 * sampleRate)));
        dampCoeff = static_cast<float> (1.0 - std::exp (-kTwoPi * 8000.0 / sampleRate));

        reset();
    }

    void reset() noexcept
    {
        detuneDelayL.reset();
        detuneDelayR.reset();
        memL = 0.0f;
        memR = 0.0f;
        memSmoothL.reset (0.0f);
        memSmoothR.reset (0.0f);
        dampL = 0.0f;
        dampR = 0.0f;
        detunePhaseL = 0.0f;
        detunePhaseR = 0.5f;
        for (int ch = 0; ch < 2; ++ch)
        {
            for (int st = 0; st < 2; ++st)
            {
                apX[ch][st] = 0.0f;
                apY[ch][st] = 0.0f;
            }
        }
        resetActive = false;
        prevResetTrigger = false;
        resetEdgeFlag = false;
    }

    void snapParameters (float depth, float accumRate) noexcept
    {
        depthSmoother.reset (clampf (depth, 0.0f, 1.0f));
        rateSmoother.reset (clampf (accumRate, 0.0f, 1.0f));
    }

    void setTargets (float depth, float accumRate) noexcept
    {
        depthSmoother.setTarget (clampf (depth, 0.0f, 1.0f));
        rateSmoother.setTarget (clampf (accumRate, 0.0f, 1.0f));
    }

    void processSample (float& left,
                        float& right,
                        float modEnvL,
                        float modEnvR,
                        bool resetTrigger,
                        bool nonRealtime) noexcept
    {
        const float depth = depthSmoother.next();
        const float rate = rateSmoother.next();

        if (! prevResetTrigger && resetTrigger)
        {
            resetActive = true;
            resetEdgeFlag = true;
        }
        prevResetTrigger = resetTrigger;

        if (resetTrigger || resetActive)
        {
            memL += resetFadeCoeff * (0.0f - memL);
            memR += resetFadeCoeff * (0.0f - memR);
            memL = sanitizeFloat (memL);
            memR = sanitizeFloat (memR);
            if (memL < 1.0e-5f && memR < 1.0e-5f)
            {
                memL = 0.0f;
                memR = 0.0f;
                if (! resetTrigger)
                    resetActive = false;
            }
        }
        else if (rate > 1.0e-5f)
        {
            const float dt = 1.0f / static_cast<float> (sampleRate);
            const float rateScale = 0.14f + 2.4f * rate * rate;
            const float energyL = clampf (modEnvL * modEnvL * 9.0f, 0.0f, 1.0f);
            const float energyR = clampf (modEnvR * modEnvR * 9.0f, 0.0f, 1.0f);

            memL += dt * rateScale * energyL * (1.0f - memL);
            memR += dt * rateScale * energyR * (1.0f - memR);
            memL = clampf (sanitizeFloat (memL), 0.0f, 1.0f);
            memR = clampf (sanitizeFloat (memR), 0.0f, 1.0f);
        }

        // Feed micro-detune delay buffers continuously so phase remains clean
        detuneDelayL.push (left);
        detuneDelayR.push (right);

        memSmoothL.setTarget (memL);
        memSmoothR.setTarget (memR);
        const float smoothMemL = memSmoothL.next();
        const float smoothMemR = memSmoothR.next();

        const float effDepth = std::pow (depth, 0.62f);
        const float avgMem = 0.5f * (smoothMemL + smoothMemR);
        const float effectAmt = effDepth * avgMem;

        if (effectAmt <= 1.0e-5f)
            return;

        // 1) Stereo 2-stage allpass phase dispersion (opposite polarity L vs R)
        const float coeffL = clampf (0.18f + 0.66f * smoothMemL * effDepth, -0.86f, 0.86f);
        const float coeffR = clampf (-0.18f - 0.66f * smoothMemR * effDepth, -0.86f, 0.86f);

        const float dispL = processAllpassChain (0, left, coeffL);
        const float dispR = processAllpassChain (1, right, coeffR);

        // 2) Hann-windowed dual-tap micro-detune scaled up to +/- 18 cents (0.01045 ratio)
        constexpr float kMaxCentsRatio = 0.01045f;
        const float detuneRatioL = kMaxCentsRatio * smoothMemL * effDepth;
        const float detuneRatioR = -kMaxCentsRatio * smoothMemR * effDepth;

        const float detunedL = processMicroDetune (detuneDelayL, detunePhaseL, detuneRatioL, nonRealtime);
        const float detunedR = processMicroDetune (detuneDelayR, detunePhaseR, detuneRatioR, nonRealtime);

        // +6 to +8 dB wet dispersion & micro-detune makeup with soft saturation
        const float rawWetL = 1.45f * std::tanh ((0.55f * dispL + 0.45f * detunedL) * 1.15f);
        const float rawWetR = 1.45f * std::tanh ((0.55f * dispR + 0.45f * detunedR) * 1.15f);

        // Gentle ~8 kHz high-frequency damping on dispersion/detune path
        dampL += dampCoeff * (rawWetL - dampL);
        dampR += dampCoeff * (rawWetR - dampR);
        dampL = sanitizeFloat (dampL);
        dampR = sanitizeFloat (dampR);

        const float blend = clampf (effectAmt * 0.92f, 0.0f, 0.92f);
        left = sanitizeFloat (left + blend * (dampL - left));
        right = sanitizeFloat (right + blend * (dampR - right));
    }

    float getMemoryState() const noexcept { return 0.5f * (memL + memR); }
    float getMemoryL() const noexcept { return memL; }
    float getMemoryR() const noexcept { return memR; }

    bool consumeResetEdge() noexcept
    {
        const bool triggered = resetEdgeFlag;
        resetEdgeFlag = false;
        return triggered;
    }

private:
    float processAllpassChain (int ch, float x, float coeff) noexcept
    {
        float sig = x;
        for (int st = 0; st < 2; ++st)
        {
            const float y = coeff * (sig - apY[ch][st]) + apX[ch][st];
            apX[ch][st] = sig;
            apY[ch][st] = sanitizeFloat (y);
            sig = apY[ch][st];
        }
        return sig;
    }

    float processMicroDetune (const FractionalDelayLine& delayLine,
                              float& phase,
                              float detuneHz,
                              bool nonRealtime) const noexcept
    {
        const float phaseInc = (detuneHz * 1.0f) / (static_cast<float> (sampleRate) * 0.040f);
        phase += phaseInc;
        if (phase >= 1.0f)
            phase -= std::floor (phase);
        else if (phase < 0.0f)
            phase += 1.0f - std::floor (phase);

        const float p0 = phase;
        float p1 = phase + 0.5f;
        if (p1 >= 1.0f)
            p1 -= 1.0f;

        const float w0 = 0.5f * (1.0f - std::cos (kTwoPi * p0));
        const float w1 = 0.5f * (1.0f - std::cos (kTwoPi * p1));

        const float d0 = 4.0f + p0 * windowSamples;
        const float d1 = 4.0f + p1 * windowSamples;

        const float tap0 = nonRealtime ? delayLine.readLagrange6 (d0) : delayLine.readHermite4 (d0);
        const float tap1 = nonRealtime ? delayLine.readLagrange6 (d1) : delayLine.readHermite4 (d1);
        return w0 * tap0 + w1 * tap1;
    }

    double sampleRate = 48000.0;
    OnePoleSmoother depthSmoother;
    OnePoleSmoother rateSmoother;
    OnePoleSmoother memSmoothL;
    OnePoleSmoother memSmoothR;
    FractionalDelayLine detuneDelayL;
    FractionalDelayLine detuneDelayR;
    float windowSamples = 1920.0f;
    float resetFadeCoeff = 0.001f;
    float dampCoeff = 0.65f;
    float dampL = 0.0f;
    float dampR = 0.0f;
    float memL = 0.0f;
    float memR = 0.0f;
    float detunePhaseL = 0.0f;
    float detunePhaseR = 0.5f;
    float apX[2][2] = {};
    float apY[2][2] = {};
    bool resetActive = false;
    bool prevResetTrigger = false;
    bool resetEdgeFlag = false;
};

} // namespace gravity::dsp
