#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace gravity::dsp
{

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 6.28318530717958647692f;

inline float sanitizeFloat (float x) noexcept
{
    if (! std::isfinite (x) || std::abs (x) < 1.0e-20f)
        return 0.0f;
    return x;
}

inline float clampf (float x, float lo, float hi) noexcept
{
    return std::max (lo, std::min (hi, x));
}

inline float dbToGain (float db) noexcept
{
    return std::pow (10.0f, db * 0.05f);
}

inline float smoothstep (float edge0, float edge1, float x) noexcept
{
    const float span = std::max (edge1 - edge0, 1.0e-7f);
    const float t = clampf ((x - edge0) / span, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

inline float softLimit (float x) noexcept
{
    const float ax = std::abs (x);
    if (ax <= 2.0f)
        return x;
    const float excess = ax - 2.0f;
    const float compressed = 2.0f + std::tanh (excess * 0.5f) * 0.5f;
    return (x >= 0.0f) ? compressed : -compressed;
}

class OnePoleSmoother
{
public:
    void prepare (double sampleRate, double timeMs) noexcept
    {
        const double safeSr = std::max (sampleRate, 1.0);
        const double tauSec = std::max (timeMs, 0.01) * 0.001;
        coeff = static_cast<float> (1.0 - std::exp (-1.0 / (tauSec * safeSr)));
    }

    void reset (float value) noexcept
    {
        current = value;
        target = value;
    }

    void setTarget (float newTarget) noexcept
    {
        target = newTarget;
    }

    float next() noexcept
    {
        current += coeff * (target - current);
        if (std::abs (target - current) < 1.0e-12f)
            current = target;
        return current;
    }

    float getCurrent() const noexcept { return current; }

private:
    float coeff = 0.01f;
    float current = 0.0f;
    float target = 0.0f;
};

class ZdfSvf
{
public:
    void prepare (double newSampleRate) noexcept
    {
        sampleRate = std::max (newSampleRate, 1000.0);
        reset();
        setParameters (1000.0f, 0.707f);
    }

    void reset() noexcept
    {
        ic1eq = 0.0f;
        ic2eq = 0.0f;
    }

    void setParameters (float freqHz, float q) noexcept
    {
        const float maxFreq = static_cast<float> (sampleRate) * 0.42f;
        const float safeFreq = clampf (freqHz, 20.0f, std::max (20.0f, maxFreq));
        const float safeQ = clampf (q, 0.5f, 40.0f);

        g = std::tan (kPi * safeFreq / static_cast<float> (sampleRate));
        k = 1.0f / safeQ;
        a1 = 1.0f / (1.0f + g * (g + k));
        a2 = g * a1;
        a3 = g * a2;
    }

    void process (float v0, float& low, float& band, float& high) noexcept
    {
        const float v3 = v0 - ic2eq;
        const float v1 = a1 * ic1eq + a2 * v3;
        const float v2 = ic2eq + a2 * ic1eq + a3 * v3;

        // Soft saturation inside integrator feedback prevents runaway resonance
        const float nextIc1 = 2.0f * v1 - ic1eq;
        const float nextIc2 = 2.0f * v2 - ic2eq;
        ic1eq = sanitizeFloat (4.0f * std::tanh (nextIc1 * 0.25f));
        ic2eq = sanitizeFloat (4.0f * std::tanh (nextIc2 * 0.25f));

        low = v2;
        band = v1;
        high = v0 - k * v1 - v2;
    }

    float processBandpass (float x) noexcept
    {
        float low = 0.0f;
        float band = 0.0f;
        float high = 0.0f;
        process (x, low, band, high);
        return band;
    }

    float processHighpass (float x) noexcept
    {
        float low = 0.0f;
        float band = 0.0f;
        float high = 0.0f;
        process (x, low, band, high);
        return high;
    }

    float processLowpass (float x) noexcept
    {
        float low = 0.0f;
        float band = 0.0f;
        float high = 0.0f;
        process (x, low, band, high);
        return low;
    }

private:
    double sampleRate = 48000.0;
    float g = 0.05f;
    float k = 1.0f;
    float a1 = 0.9f;
    float a2 = 0.05f;
    float a3 = 0.0025f;
    float ic1eq = 0.0f;
    float ic2eq = 0.0f;
};

class FractionalDelayLine
{
public:
    void prepare (double sampleRate, double maxDelaySeconds)
    {
        const size_t minSamples = static_cast<size_t> (std::ceil (std::max (sampleRate, 1000.0) * std::max (maxDelaySeconds, 0.01))) + 16U;
        size_t pow2Size = 64U;
        while (pow2Size < minSamples)
            pow2Size <<= 1U;

        buffer.assign (pow2Size, 0.0f);
        mask = pow2Size - 1U;
        maxDelaySamples = static_cast<float> (pow2Size - 8U);
        writeIndex = 0U;
    }

    void reset() noexcept
    {
        std::fill (buffer.begin(), buffer.end(), 0.0f);
        writeIndex = 0U;
    }

    void push (float sample) noexcept
    {
        if (buffer.empty())
            return;
        writeIndex = (writeIndex + 1U) & mask;
        buffer[writeIndex] = sanitizeFloat (sample);
    }

    float readHermite4 (float delaySamples) const noexcept
    {
        if (buffer.empty())
            return 0.0f;

        const float clamped = clampf (delaySamples, 3.0f, maxDelaySamples);
        const float readPos = static_cast<float> (writeIndex) - clamped;
        const int64_t iPos = static_cast<int64_t> (std::floor (readPos));
        const float frac = readPos - static_cast<float> (iPos);

        const float xm1 = sampleAt (iPos - 1);
        const float x0 = sampleAt (iPos);
        const float x1 = sampleAt (iPos + 1);
        const float x2 = sampleAt (iPos + 2);

        const float c0 = x0;
        const float c1 = 0.5f * (x1 - xm1);
        const float c2 = xm1 - 2.5f * x0 + 2.0f * x1 - 0.5f * x2;
        const float c3 = 0.5f * (x2 - xm1) + 1.5f * (x0 - x1);

        return ((c3 * frac + c2) * frac + c1) * frac + c0;
    }

    float readLagrange6 (float delaySamples) const noexcept
    {
        if (buffer.empty())
            return 0.0f;

        // 6-point 5th-order Lagrange centered over offsets [-2, -1, 0, 1, 2, 3]
        const float clamped = clampf (delaySamples, 3.0f, maxDelaySamples);
        const float readPos = static_cast<float> (writeIndex) - clamped;
        const int64_t iPos = static_cast<int64_t> (std::floor (readPos));
        const float d = readPos - static_cast<float> (iPos);

        const float dm2 = d + 2.0f;
        const float dm1 = d + 1.0f;
        const float d0 = d;
        const float dp1 = d - 1.0f;
        const float dp2 = d - 2.0f;
        const float dp3 = d - 3.0f;

        const float wM2 = -(dm1 * d0 * dp1 * dp2 * dp3) * (1.0f / 120.0f);
        const float wM1 = (dm2 * d0 * dp1 * dp2 * dp3) * (1.0f / 24.0f);
        const float w0 = -(dm2 * dm1 * dp1 * dp2 * dp3) * (1.0f / 12.0f);
        const float wP1 = (dm2 * dm1 * d0 * dp2 * dp3) * (1.0f / 12.0f);
        const float wP2 = -(dm2 * dm1 * d0 * dp1 * dp3) * (1.0f / 24.0f);
        const float wP3 = (dm2 * dm1 * d0 * dp1 * dp2) * (1.0f / 120.0f);

        return wM2 * sampleAt (iPos - 2)
             + wM1 * sampleAt (iPos - 1)
             + w0 * sampleAt (iPos)
             + wP1 * sampleAt (iPos + 1)
             + wP2 * sampleAt (iPos + 2)
             + wP3 * sampleAt (iPos + 3);
    }

    float getMaxDelaySamples() const noexcept { return maxDelaySamples; }

private:
    float sampleAt (int64_t idx) const noexcept
    {
        const size_t wrapped = static_cast<size_t> (idx) & mask;
        return buffer[wrapped];
    }

    std::vector<float> buffer;
    size_t mask = 0U;
    size_t writeIndex = 0U;
    float maxDelaySamples = 16.0f;
};

struct EnvelopeState
{
    float envL = 0.0f;
    float envR = 0.0f;
    float envLinked = 0.0f;
    float envDiff = 0.0f;
    float strainRate = 0.0f;
};

class EnvelopeDetector
{
public:
    void prepare (double sampleRate) noexcept
    {
        const double sr = std::max (sampleRate, 1000.0);
        attackCoeff = static_cast<float> (1.0 - std::exp (-1.0 / (0.004 * sr)));
        releaseCoeff = static_cast<float> (1.0 - std::exp (-1.0 / (0.140 * sr)));
        strainCoeff = static_cast<float> (1.0 - std::exp (-1.0 / (0.025 * sr)));
        reset();
    }

    void reset() noexcept
    {
        stateL = 0.0f;
        stateR = 0.0f;
        prevLinked = 0.0f;
        strainSmooth = 0.0f;
    }

    EnvelopeState process (float inL, float inR) noexcept
    {
        const float absL = std::abs (inL);
        const float absR = std::abs (inR);

        stateL += ((absL > stateL) ? attackCoeff : releaseCoeff) * (absL - stateL);
        stateR += ((absR > stateR) ? attackCoeff : releaseCoeff) * (absR - stateR);
        stateL = sanitizeFloat (stateL);
        stateR = sanitizeFloat (stateR);

        const float linked = 0.5f * (stateL + stateR);
        const float instantDelta = std::max (0.0f, linked - prevLinked) * 20.0f;
        prevLinked = linked;
        strainSmooth += strainCoeff * (instantDelta - strainSmooth);
        strainSmooth = sanitizeFloat (clampf (strainSmooth, 0.0f, 1.0f));

        EnvelopeState out;
        out.envL = stateL;
        out.envR = stateR;
        out.envLinked = linked;
        out.envDiff = stateL - stateR;
        out.strainRate = strainSmooth;
        return out;
    }

private:
    float attackCoeff = 0.01f;
    float releaseCoeff = 0.0005f;
    float strainCoeff = 0.002f;
    float stateL = 0.0f;
    float stateR = 0.0f;
    float prevLinked = 0.0f;
    float strainSmooth = 0.0f;
};

} // namespace gravity::dsp
