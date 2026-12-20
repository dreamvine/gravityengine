#pragma once

#include <JuceHeader.h>
#include "PluginProcessor.h"
#include "UI/GravityLookAndFeel.h"
#include "UI/SpacetimeVisualizer.h"

#include <array>
#include <memory>

class GravityEngineAudioProcessorEditor : public juce::AudioProcessorEditor,
                                        private juce::Timer
{
public:
    explicit GravityEngineAudioProcessorEditor (GravityEngineAudioProcessor& processor);
    ~GravityEngineAudioProcessorEditor() override;

    void paint (juce::Graphics& g) override;
    void resized() override;

private:
    struct KnobControl
    {
        juce::Slider slider;
        juce::Label label;
        std::unique_ptr<juce::AudioProcessorValueTreeState::SliderAttachment> attachment;

        void init (juce::Component& parent,
                   juce::AudioProcessorValueTreeState& apvts,
                   const juce::String& paramId,
                   const juce::String& displayName,
                   juce::Colour accent,
                   bool bipolar = false);

        void layout (juce::Rectangle<int> bounds);
    };

    void timerCallback() override;
    void drawModuleCard (juce::Graphics& g,
                         juce::Rectangle<int> bounds,
                         const juce::String& title,
                         juce::Colour accent) const;
    void refreshLigoUiState();
    void handleLoadLigoCsv();

    GravityEngineAudioProcessor& audioProcessor;
    gravity::ui::GravityLookAndFeel lookAndFeel;
    gravity::ui::SpacetimeVisualizer visualizer;

    // Top bar (4 params)
    KnobControl scBlendKnob;
    KnobControl scGainKnob;
    KnobControl masterMixKnob;
    KnobControl outputGainKnob;

    // Stiffness (4 params)
    KnobControl stiffAmountKnob;
    KnobControl stiffThresholdKnob;
    KnobControl stiffFreqKnob;
    KnobControl stiffQKnob;

    // Dilation (6 params)
    KnobControl dilationDepthKnob;
    KnobControl dilationDragKnob;
    KnobControl dilationMassKnob;
    KnobControl dilationStretchKnob;
    KnobControl dilationGrainKnob;
    KnobControl dilationStretchMixKnob;

    // Inspiral (5 params + LIGO loader)
    juce::ComboBox inspiralSourceBox;
    std::unique_ptr<juce::AudioProcessorValueTreeState::ComboBoxAttachment> inspiralSourceAttachment;
    KnobControl inspiralMixKnob;
    KnobControl inspiralFreqKnob;
    KnobControl inspiralRingdownKnob;
    KnobControl inspiralLfoRateKnob;
    juce::TextButton loadLigoButton { "LOAD LIGO .CSV" };
    juce::TextButton clearLigoButton { "X" };
    juce::Label ligoFileLabel;

    // Memory (3 params + meter)
    KnobControl memoryDepthKnob;
    KnobControl memoryRateKnob;
    juce::TextButton resetMetricButton { "RESET METRIC" };
    std::unique_ptr<juce::AudioProcessorValueTreeState::ButtonAttachment> resetMetricAttachment;

    // Card bounds cached for paint()
    juce::Rectangle<int> headerArea;
    juce::Rectangle<int> stiffnessCard;
    juce::Rectangle<int> dilationCard;
    juce::Rectangle<int> inspiralCard;
    juce::Rectangle<int> memoryCard;
    juce::Rectangle<int> memoryMeterArea;

    std::unique_ptr<juce::FileChooser> fileChooser;
    std::array<float, 256> ligoPreviewCache {};
    float smoothedMemoryBar = 0.0f;
    int resetReleaseTicks = 0;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (GravityEngineAudioProcessorEditor)
};
