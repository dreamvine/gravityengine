#pragma once

#include <JuceHeader.h>
#include "DSP/GravityEngineDsp.h"

#include <array>
#include <atomic>
#include <cstdint>

class GravityEngineAudioProcessor : public juce::AudioProcessor
{
public:
    GravityEngineAudioProcessor();
    ~GravityEngineAudioProcessor() override = default;

    void prepareToPlay (double sampleRate, int samplesPerBlock) override;
    void releaseResources() override;
    void reset() override;
    void setNonRealtime (bool isProcessingNonRealtime) noexcept override;

    bool isBusesLayoutSupported (const BusesLayout& layouts) const override;
    void processBlock (juce::AudioBuffer<float>&, juce::MidiBuffer&) override;

    juce::AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override;

    const juce::String getName() const override;
    bool acceptsMidi() const override;
    bool producesMidi() const override;
    bool isMidiEffect() const override;
    double getTailLengthSeconds() const override;

    int getNumPrograms() override;
    int getCurrentProgram() override;
    void setCurrentProgram (int index) override;
    const juce::String getProgramName (int index) override;
    void changeProgramName (int index, const juce::String& newName) override;

    void getStateInformation (juce::MemoryBlock& destData) override;
    void setStateInformation (const void* data, int sizeInBytes) override;

    gravity::dsp::TelemetryBridge& getTelemetry() noexcept;
    bool loadLigoCsvFile (const juce::File& file);
    void clearLigoCsv();
    juce::String getLoadedLigoName() const;
    bool copyLigoPreview (std::array<float, 256>& out) const;
    bool isSidechainActive() const noexcept;

    juce::AudioProcessorValueTreeState apvts;

private:
    gravity::dsp::GravityParams readParameters() const noexcept;

    gravity::dsp::GravityEngineDsp dsp;

    std::atomic<bool> pendingNonRealtimeReset { false };
    std::atomic<bool> needsParameterSnap { true };
    bool wasNonRealtime { false };
    bool hasLastPlayHeadSample { false };
    int64_t expectedNextSample { 0 };

    std::atomic<float>* pScBlend { nullptr };
    std::atomic<float>* pScGain { nullptr };
    std::atomic<float>* pStiffAmount { nullptr };
    std::atomic<float>* pStiffThreshold { nullptr };
    std::atomic<float>* pStiffFreq { nullptr };
    std::atomic<float>* pStiffQ { nullptr };
    std::atomic<float>* pDilationDepth { nullptr };
    std::atomic<float>* pDilationDrag { nullptr };
    std::atomic<float>* pDilationMass { nullptr };
    std::atomic<float>* pDilationStretch { nullptr };
    std::atomic<float>* pDilationGrainSize { nullptr };
    std::atomic<float>* pDilationStretchMix { nullptr };
    std::atomic<float>* pInspiralMix { nullptr };
    std::atomic<float>* pInspiralSource { nullptr };
    std::atomic<float>* pInspiralFreq { nullptr };
    std::atomic<float>* pInspiralRingdown { nullptr };
    std::atomic<float>* pInspiralLfoRate { nullptr };
    std::atomic<float>* pMemoryDepth { nullptr };
    std::atomic<float>* pMemoryRate { nullptr };
    std::atomic<float>* pMemoryReset { nullptr };
    std::atomic<float>* pMix { nullptr };
    std::atomic<float>* pOutputGain { nullptr };

    mutable juce::SpinLock ligoMetaLock;
    juce::String loadedLigoName;
    juce::String loadedLigoPath;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (GravityEngineAudioProcessor)
};
