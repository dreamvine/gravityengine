#pragma once

#include "DspUtils.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace gravity::dsp
{

class DilationModule
{
public:
    void prepare (double newSampleRate)
    {
        sampleRate = std::max (newSampleRate, 1000.0);

        depthSmoother.prepare (sampleRate, 25.0);
        dragSmoother.prepare (sampleRate, 25.0);
        massSmoother.prepare (sampleRate, 25.0);
        stretchSmoother.prepare (sampleRate, 25.0);
        grainSizeSmoother.prepare (sampleRate, 25.0);
        stretchMixSmoother.prepare (sampleRate, 25.0);

        dampCoeff = static_cast<float> (1.0 - std::exp (-kTwoPi * 7000.0 / sampleRate));

        delayLineL.prepare (sampleRate, 0.25);
        delayLineR.prepare (sampleRate, 0.25);

        stretchLpL.prepare (sampleRate);
        stretchLpR.prepare (sampleRate);
        stretchLpL.setParameters (6500.0f, 0.707f);
        stretchLpR.setParameters (6500.0f, 0.707f);

        // Pre-allocate >= 4.0 seconds power-of-two stereo capture buffer
        const size_t minCap = static_cast<size_t> (std::ceil (sampleRate * 4.0)) + 4096U;
        size_t pow2Cap = 4096U;
        while (pow2Cap < minCap)
            pow2Cap <<= 1U;

        captureL.assign (pow2Cap, 0.0f);
        captureR.assign (pow2Cap, 0.0f);
        captureMask = pow2Cap - 1U;
        captureSize = pow2Cap;

        reset();
    }

    void reset() noexcept
    {
        delayLineL.reset();
        delayLineR.reset();
        stretchLpL.reset();
        stretchLpR.reset();
        std::fill (captureL.begin(), captureL.end(), 0.0f);
        std::fill (captureR.begin(), captureR.end(), 0.0f);

        wellDelayMs = 0.0f;
        dragDelayMs = 0.0f;
        crossL = 0.0f;
        crossR = 0.0f;
        dampL = 0.0f;
        dampR = 0.0f;

        captureWritePos = 0ULL;
        anchorPos = 0.0;
        rngState = 0x9E3779B9U;
        currentStretchNorm = 0.0f;
        freezeActive = false;

        const float defaultGrainSamples = clampf (250.0f * 0.001f * static_cast<float> (sampleRate), 1024.0f, 32768.0f);
        for (size_t v = 0U; v < grains.size(); ++v)
        {
            grains[v].phase = static_cast<double> (v) * 0.25;
            grains[v].readPosL = 0.0;
            grains[v].readPosR = 0.0;
            grains[v].readRate = 1.0;
            grains[v].panL = 1.0f;
            grains[v].panR = 1.0f;
            grains[v].grainLenSamples = defaultGrainSamples;
        }
    }

    void snapParameters (float depth,
                         float frameDrag,
                         float massInertia,
                         float stretch = 0.0f,
                         float grainSizeMs = 250.0f,
                         float stretchMix = 0.55f) noexcept
    {
        depthSmoother.reset (clampf (depth, 0.0f, 1.0f));
        dragSmoother.reset (clampf (frameDrag, -1.0f, 1.0f));
        massSmoother.reset (clampf (massInertia, 0.0f, 1.0f));
        stretchSmoother.reset (clampf (stretch, 0.0f, 1.0f));
        grainSizeSmoother.reset (clampf (grainSizeMs, 180.0f, 320.0f));
        stretchMixSmoother.reset (clampf (stretchMix, 0.0f, 1.0f));
    }

    void setTargets (float depth,
                     float frameDrag,
                     float massInertia,
                     float stretch = 0.0f,
                     float grainSizeMs = 250.0f,
                     float stretchMix = 0.55f) noexcept
    {
        depthSmoother.setTarget (clampf (depth, 0.0f, 1.0f));
        dragSmoother.setTarget (clampf (frameDrag, -1.0f, 1.0f));
        massSmoother.setTarget (clampf (massInertia, 0.0f, 1.0f));
        stretchSmoother.setTarget (clampf (stretch, 0.0f, 1.0f));
        grainSizeSmoother.setTarget (clampf (grainSizeMs, 180.0f, 320.0f));
        stretchMixSmoother.setTarget (clampf (stretchMix, 0.0f, 1.0f));
    }

    void processSample (float& left,
                        float& right,
                        float modEnv,
                        float envDiff,
                        bool nonRealtime) noexcept
    {
        const float inL = sanitizeFloat (left);
        const float inR = sanitizeFloat (right);

        const float depth = depthSmoother.next();
        const float drag = dragSmoother.next();
        const float mass = massSmoother.next();
        const float stretch = stretchSmoother.next();
        const float grainMs = grainSizeSmoother.next();
        const float stretchMix = stretchMixSmoother.next();

        const float srFloat = static_cast<float> (sampleRate);
        const float effDepth = std::pow (depth, 0.60f);
        const float effDrag = (drag >= 0.0f ? 1.0f : -1.0f) * std::pow (std::abs (drag), 0.60f);

        // 1) PaulStretch-style 4-voice Granular Time-Dilation & Event-Horizon Freeze
        currentStretchNorm = stretch;
        const bool isNowFrozen = (stretch >= 0.85f);
        freezeActive = isNowFrozen;

        float cloudL = 0.0f;
        float cloudR = 0.0f;
        const float stretchEngage = smoothstep (0.005f, 0.07f, stretch);

        if (! captureL.empty())
        {
            const float grainLenSamples = clampf (grainMs, 180.0f, 320.0f) * 0.001f * srFloat;
            const double maxHistory = static_cast<double> (captureSize) - static_cast<double> (grainLenSamples) - 1024.0;
            const double minLag = static_cast<double> (grainLenSamples) * 0.60;

            if (! isNowFrozen)
            {
                const size_t wIdx = static_cast<size_t> (captureWritePos) & captureMask;
                captureL[wIdx] = inL;
                captureR[wIdx] = inR;
                ++captureWritePos;

                const double writePosD = static_cast<double> (captureWritePos);
                if (stretch <= 0.005f)
                {
                    anchorPos = std::max (0.0, writePosD - minLag);
                }
                else
                {
                    const float normStretch = clampf (stretch / 0.85f, 0.0f, 1.0f);
                    const float stretchFactor = std::pow (8.0f, normStretch);
                    anchorPos += 1.0 / static_cast<double> (stretchFactor);

                    const double earliest = std::max (0.0, writePosD - maxHistory);
                    const double latest = std::max (0.0, writePosD - minLag);
                    if (anchorPos < earliest)
                        anchorPos = latest;
                    else if (anchorPos > latest)
                        anchorPos = latest;
                }
            }
            else
            {
                // Event-Horizon Freeze: hold captured cloud infinitely without overwriting buffer
                const double writePosD = static_cast<double> (captureWritePos);
                const double earliest = std::max (0.0, writePosD - maxHistory);
                const double latest = std::max (0.0, writePosD - minLag);
                anchorPos = std::clamp (anchorPos, earliest, latest);
            }

            if (stretchEngage > 1.0e-5f && stretchMix > 1.0e-5f)
            {
                float sumL = 0.0f;
                float sumR = 0.0f;

                for (size_t v = 0U; v < grains.size(); ++v)
                {
                    GrainVoice& g = grains[v];
                    const double phaseInc = 1.0 / static_cast<double> (std::max (g.grainLenSamples, 256.0f));
                    g.phase += phaseInc;

                    if (g.phase >= 1.0)
                    {
                        g.phase -= std::floor (g.phase);
                        g.grainLenSamples = grainLenSamples;

                        const float j1 = nextRandSigned();
                        const float j2 = nextRandSigned();
                        const float j3 = nextRandSigned();

                        const double baseOffset = static_cast<double> (j1) * 0.45 * static_cast<double> (grainLenSamples);
                        const double stereoDecorrelation = static_cast<double> (j2) * 0.016 * sampleRate;

                        const double writePosD = static_cast<double> (captureWritePos);
                        const double minSafe = std::max (0.0, writePosD - static_cast<double> (captureSize) + 512.0);
                        const double maxSafe = std::max (minSafe, writePosD - static_cast<double> (grainLenSamples) - 64.0);

                        g.readPosL = std::clamp (anchorPos + baseOffset, minSafe, maxSafe);
                        g.readPosR = std::clamp (anchorPos + baseOffset + stereoDecorrelation, minSafe, maxSafe);

                        // Subtle pitch-drift from gravitational redshift + micro-chorus detune
                        const float pitchDrop = 0.14f * effDepth * (0.30f + 0.70f * clampf (modEnv * 2.0f, 0.0f, 1.0f));
                        g.readRate = static_cast<double> (clampf (1.0f + j3 * 0.004f - pitchDrop, 0.72f, 1.05f));

                        // Swirling stereo pan modulated by frame-drag
                        const float swirl = clampf (effDrag * (0.55f + 0.35f * j2), -0.85f, 0.85f);
                        g.panL = clampf (1.0f - std::max (0.0f, swirl) * 0.55f, 0.35f, 1.15f);
                        g.panR = clampf (1.0f + std::min (0.0f, swirl) * 0.55f, 0.35f, 1.15f);
                    }

                    const float w = 0.5f * (1.0f - std::cos (kTwoPi * static_cast<float> (g.phase)));
                    const float sL = readCaptureLinear (captureL, g.readPosL);
                    const float sR = readCaptureLinear (captureR, g.readPosR);

                    sumL += sL * w * g.panL;
                    sumR += sR * w * g.panR;

                    g.readPosL += g.readRate;
                    g.readPosR += g.readRate;
                }

                // 4-voice Hann window sum is ~2.0 (RMS ~1.22); scale + 6.5 kHz warmth LP
                cloudL = stretchLpL.processLowpass (sumL * 0.56f);
                cloudR = stretchLpR.processLowpass (sumR * 0.56f);
            }
        }

        // 2) Real-time Gravitational Redshift Delay Line & Stereo Frame-Dragging
        const float activity = clampf (std::max (depth, std::abs (drag)), 0.0f, 1.0f);

        const float feedbackAmt = 0.42f * std::abs (effDrag);
        dampL += dampCoeff * (crossR - dampL);
        dampR += dampCoeff * (crossL - dampR);
        dampL = sanitizeFloat (dampL);
        dampR = sanitizeFloat (dampR);
        delayLineL.push (inL + feedbackAmt * dampL);
        delayLineR.push (inR + feedbackAmt * dampR);

        float realTimeL = inL;
        float realTimeR = inR;

        if (activity <= 1.0e-5f)
        {
            wellDelayMs *= 0.99f;
            dragDelayMs *= 0.99f;
            crossL = 0.0f;
            crossR = 0.0f;
            dampL = 0.0f;
            dampR = 0.0f;
        }
        else
        {
            const float envScaled = clampf (modEnv * 2.4f, 0.0f, 1.35f);
            const float targetWellMs = effDepth * 42.0f * envScaled;
            const float pullTauSec = 0.030f + 0.045f * mass;
            const float recoverTauSec = 0.140f + 0.650f * mass;
            const float tau = (targetWellMs > wellDelayMs) ? pullTauSec : recoverTauSec;
            const float wellCoeff = 1.0f - std::exp (-1.0f / (tau * srFloat));
            wellDelayMs += wellCoeff * (targetWellMs - wellDelayMs);
            wellDelayMs = sanitizeFloat (wellDelayMs);

            const float targetDragMs = effDrag * (11.0f + 16.0f * clampf (modEnv * 2.0f, 0.0f, 1.2f))
                                     + effDrag * 8.0f * envDiff;
            const float dragCoeff = 1.0f - std::exp (-1.0f / (0.030f * srFloat));
            dragDelayMs += dragCoeff * (targetDragMs - dragDelayMs);
            dragDelayMs = sanitizeFloat (dragDelayMs);

            const float baseMs = 22.0f;
            const float delayMsL = clampf (baseMs + wellDelayMs + dragDelayMs, 0.5f, 180.0f);
            const float delayMsR = clampf (baseMs + wellDelayMs - dragDelayMs, 0.5f, 180.0f);

            const float delaySamplesL = delayMsL * 0.001f * srFloat;
            const float delaySamplesR = delayMsR * 0.001f * srFloat;

            const float wetL = nonRealtime ? delayLineL.readLagrange6 (delaySamplesL)
                                           : delayLineL.readHermite4 (delaySamplesL);
            const float wetR = nonRealtime ? delayLineR.readLagrange6 (delaySamplesR)
                                           : delayLineR.readHermite4 (delaySamplesR);

            crossL = sanitizeFloat (wetL);
            crossR = sanitizeFloat (wetR);

            const float blend = smoothstep (0.0f, 0.08f, activity);
            realTimeL = sanitizeFloat (inL + blend * (wetL - inL));
            realTimeR = sanitizeFloat (inR + blend * (wetR - inR));
        }

        // 3) Smoothly crossfade/blend PaulStretch granular cloud with real-time path
        const float cloudBlend = stretchEngage * stretchMix;
        const float dryWeight = std::cos (cloudBlend * 1.5707963f * 0.65f);
        const float wetWeight = std::sin (cloudBlend * 1.5707963f);
        left = sanitizeFloat (realTimeL * dryWeight + cloudL * wetWeight);
        right = sanitizeFloat (realTimeR * dryWeight + cloudR * wetWeight);
    }

    float getWellNorm() const noexcept { return clampf (wellDelayMs / 45.0f, 0.0f, 1.0f); }
    float getDragNorm() const noexcept { return clampf (dragDelayMs / 27.0f, -1.0f, 1.0f); }
    float getStretchNorm() const noexcept { return currentStretchNorm; }
    bool isFrozen() const noexcept { return freezeActive; }

private:
    struct GrainVoice
    {
        double phase = 0.0;
        double readPosL = 0.0;
        double readPosR = 0.0;
        double readRate = 1.0;
        float panL = 1.0f;
        float panR = 1.0f;
        float grainLenSamples = 12000.0f;
    };

    float nextRandSigned() noexcept
    {
        uint32_t x = rngState;
        x ^= x << 13U;
        x ^= x >> 17U;
        x ^= x << 5U;
        rngState = x;
        const float norm = static_cast<float> (x & 0x00FFFFFFU) / static_cast<float> (0x00FFFFFFU);
        return norm * 2.0f - 1.0f;
    }

    float readCaptureLinear (const std::vector<float>& buf, double pos) const noexcept
    {
        const int64_t i0 = static_cast<int64_t> (std::floor (pos));
        const float frac = static_cast<float> (pos - static_cast<double> (i0));
        const float s0 = buf[static_cast<size_t> (i0) & captureMask];
        const float s1 = buf[static_cast<size_t> (i0 + 1) & captureMask];
        return s0 + frac * (s1 - s0);
    }

    double sampleRate = 48000.0;
    OnePoleSmoother depthSmoother;
    OnePoleSmoother dragSmoother;
    OnePoleSmoother massSmoother;
    OnePoleSmoother stretchSmoother;
    OnePoleSmoother grainSizeSmoother;
    OnePoleSmoother stretchMixSmoother;

    FractionalDelayLine delayLineL;
    FractionalDelayLine delayLineR;
    ZdfSvf stretchLpL;
    ZdfSvf stretchLpR;

    std::vector<float> captureL;
    std::vector<float> captureR;
    size_t captureMask = 0U;
    size_t captureSize = 0U;
    uint64_t captureWritePos = 0ULL;
    double anchorPos = 0.0;
    uint32_t rngState = 0x9E3779B9U;

    std::array<GrainVoice, 4> grains {};

    float wellDelayMs = 0.0f;
    float dragDelayMs = 0.0f;
    float crossL = 0.0f;
    float crossR = 0.0f;
    float dampCoeff = 0.65f;
    float dampL = 0.0f;
    float dampR = 0.0f;
    float currentStretchNorm = 0.0f;
    bool freezeActive = false;
};

} // namespace gravity::dsp
