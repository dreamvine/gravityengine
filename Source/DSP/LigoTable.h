#pragma once

#include "DspUtils.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <string>
#include <vector>

namespace gravity::dsp
{

static constexpr size_t kLigoTableSize = 4096U;

struct LigoSlot
{
    std::array<float, kLigoTableSize> strain {};
    std::array<float, kLigoTableSize> envelope {};
    std::array<float, kLigoTableSize> instFreqNorm {};
    bool valid = false;
};

class LigoStrainBuffer
{
public:
    class ScopedAudioSlot
    {
    public:
        explicit ScopedAudioSlot (const LigoStrainBuffer& owner) noexcept
            : buffer (owner)
        {
            const int idx = buffer.publishedSlot.load (std::memory_order_acquire);
            if (idx >= 0 && idx < 3)
            {
                buffer.inFlightSlot.store (idx, std::memory_order_release);
                // Re-read after publishing inFlightSlot to guarantee slot stability
                const int verified = buffer.publishedSlot.load (std::memory_order_acquire);
                if (verified == idx && buffer.slots[static_cast<size_t> (idx)].valid)
                    slotPtr = &buffer.slots[static_cast<size_t> (idx)];
                else
                    buffer.inFlightSlot.store (-1, std::memory_order_release);
            }
        }

        ~ScopedAudioSlot()
        {
            if (slotPtr != nullptr)
                buffer.inFlightSlot.store (-1, std::memory_order_release);
        }

        ScopedAudioSlot (const ScopedAudioSlot&) = delete;
        ScopedAudioSlot& operator= (const ScopedAudioSlot&) = delete;

        const LigoSlot* get() const noexcept { return slotPtr; }

    private:
        const LigoStrainBuffer& buffer;
        const LigoSlot* slotPtr = nullptr;
    };

    bool loadFromCsvText (const std::string& csvText)
    {
        std::vector<double> rawSamples;
        rawSamples.reserve (4096U);

        size_t pos = 0U;
        const size_t len = csvText.size();

        while (pos < len)
        {
            size_t lineEnd = csvText.find ('\n', pos);
            if (lineEnd == std::string::npos)
                lineEnd = len;

            size_t lineLen = lineEnd - pos;
            if (lineLen > 0U && csvText[pos + lineLen - 1U] == '\r')
                --lineLen;

            parseCsvLine (csvText.data() + pos, lineLen, rawSamples);
            pos = lineEnd + 1U;
        }

        if (rawSamples.size() < 8U)
            return false;

        // Compute mean & peak in double precision so 1e-21 GWOSC strain values do not underflow
        double mean = 0.0;
        for (double v : rawSamples)
            mean += v;
        mean /= static_cast<double> (rawSamples.size());

        double maxAbs = 0.0;
        for (double& v : rawSamples)
        {
            v -= mean;
            const double av = std::abs (v);
            if (av > maxAbs)
                maxAbs = av;
        }

        if (maxAbs <= 1.0e-35 || ! std::isfinite (maxAbs))
            return false;

        const int pub = publishedSlot.load (std::memory_order_acquire);
        const int inf = inFlightSlot.load (std::memory_order_acquire);
        int freeIdx = -1;
        for (int i = 0; i < 3; ++i)
        {
            if (i != pub && i != inf)
            {
                freeIdx = i;
                break;
            }
        }
        if (freeIdx < 0)
            return false;

        LigoSlot& dst = slots[static_cast<size_t> (freeIdx)];
        dst.valid = false;

        const double srcMaxIdx = static_cast<double> (rawSamples.size() - 1U);
        const double dstMaxIdx = static_cast<double> (kLigoTableSize - 1U);

        for (size_t i = 0U; i < kLigoTableSize; ++i)
        {
            const double fIdx = (static_cast<double> (i) / dstMaxIdx) * srcMaxIdx;
            const size_t i0 = static_cast<size_t> (fIdx);
            const size_t i1 = std::min (i0 + 1U, rawSamples.size() - 1U);
            const double frac = fIdx - static_cast<double> (i0);
            const double interp = rawSamples[i0] + frac * (rawSamples[i1] - rawSamples[i0]);
            dst.strain[i] = clampf (static_cast<float> (interp / maxAbs), -1.0f, 1.0f);
        }

        // Compute forward/backward smoothed envelope & local slew-based chirp frequency proxy
        float env = 0.0f;
        float freqProxy = 0.0f;
        float maxFreqProxy = 1.0e-5f;
        for (size_t i = 0U; i < kLigoTableSize; ++i)
        {
            const float cur = dst.strain[i];
            const float prev = (i > 0U) ? dst.strain[i - 1U] : cur;
            const float absCur = std::abs (cur);
            env += ((absCur > env) ? 0.14f : 0.012f) * (absCur - env);
            dst.envelope[i] = clampf (env, 0.0f, 1.0f);

            const float slew = std::abs (cur - prev);
            freqProxy += 0.03f * (slew - freqProxy);
            dst.instFreqNorm[i] = freqProxy;
            if (freqProxy > maxFreqProxy)
                maxFreqProxy = freqProxy;
        }

        // Backward envelope pass to avoid phase lag on sharp merger peaks
        float backEnv = 0.0f;
        for (size_t idx = kLigoTableSize; idx > 0U; --idx)
        {
            const size_t i = idx - 1U;
            const float absCur = std::abs (dst.strain[i]);
            backEnv += ((absCur > backEnv) ? 0.14f : 0.015f) * (absCur - backEnv);
            dst.envelope[i] = clampf (std::max (dst.envelope[i], backEnv), 0.0f, 1.0f);
            dst.instFreqNorm[i] = clampf (dst.instFreqNorm[i] / maxFreqProxy, 0.0f, 1.0f);
        }

        dst.valid = true;
        publishedSlot.store (freeIdx, std::memory_order_release);
        return true;
    }

    void clear() noexcept
    {
        publishedSlot.store (-1, std::memory_order_release);
    }

    bool isLoaded() const noexcept
    {
        const int idx = publishedSlot.load (std::memory_order_acquire);
        return idx >= 0 && idx < 3 && slots[static_cast<size_t> (idx)].valid;
    }

    bool copyPreview (std::array<float, 256>& out) const noexcept
    {
        const int idx = publishedSlot.load (std::memory_order_acquire);
        if (idx < 0 || idx >= 3)
        {
            out.fill (0.0f);
            return false;
        }

        const LigoSlot& slot = slots[static_cast<size_t> (idx)];
        if (! slot.valid)
        {
            out.fill (0.0f);
            return false;
        }

        for (size_t i = 0U; i < out.size(); ++i)
        {
            const size_t srcIdx = (i * (kLigoTableSize - 1U)) / (out.size() - 1U);
            out[i] = slot.strain[srcIdx];
        }
        return true;
    }

private:
    static void parseCsvLine (const char* line, size_t len, std::vector<double>& outSamples)
    {
        size_t i = 0U;
        while (i < len && (line[i] == ' ' || line[i] == '\t'))
            ++i;

        if (i >= len || line[i] == '#')
            return;

        // Parse all numeric tokens on the line; take the last valid numeric column
        // (supports single-column strain or time,strain / index,time,strain CSVs)
        bool hasNumeric = false;
        double lastVal = 0.0;
        std::string token;
        token.reserve (48U);

        while (i < len)
        {
            while (i < len && (line[i] == ' ' || line[i] == '\t' || line[i] == ',' || line[i] == ';'))
                ++i;
            if (i >= len)
                break;

            const size_t start = i;
            while (i < len && line[i] != ',' && line[i] != ';' && line[i] != ' ' && line[i] != '\t')
                ++i;

            token.assign (line + start, i - start);
            char* endPtr = nullptr;
            const double val = std::strtod (token.c_str(), &endPtr);
            if (endPtr != token.c_str() && *endPtr == '\0' && std::isfinite (val))
            {
                hasNumeric = true;
                lastVal = val;
            }
        }

        if (hasNumeric)
            outSamples.push_back (lastVal);
    }

    std::array<LigoSlot, 3> slots {};
    std::atomic<int> publishedSlot { -1 };
    mutable std::atomic<int> inFlightSlot { -1 };
};

} // namespace gravity::dsp
