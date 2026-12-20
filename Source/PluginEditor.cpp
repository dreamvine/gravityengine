#include "PluginEditor.h"

#include <cmath>

namespace
{
using namespace gravity::ui;

void setAccentProperty (juce::Component& comp, juce::Colour accent)
{
    comp.getProperties().set ("accent", static_cast<int64_t> (accent.getARGB()));
}
} // namespace

void GravityEngineAudioProcessorEditor::KnobControl::init (juce::Component& parent,
                                                            juce::AudioProcessorValueTreeState& apvts,
                                                            const juce::String& paramId,
                                                            const juce::String& displayName,
                                                            juce::Colour accent,
                                                            bool bipolar)
{
    slider.setSliderStyle (juce::Slider::RotaryHorizontalVerticalDrag);
    slider.setTextBoxStyle (juce::Slider::TextBoxBelow, false, 64, 15);
    slider.setColour (juce::Slider::textBoxTextColourId, ColoursPalette::textPrimary);
    slider.setColour (juce::Slider::textBoxOutlineColourId, juce::Colours::transparentBlack);
    slider.setColour (juce::Slider::textBoxBackgroundColourId, juce::Colours::transparentBlack);
    setAccentProperty (slider, accent);
    slider.getProperties().set ("bipolar", bipolar);
    parent.addAndMakeVisible (slider);

    label.setText (displayName, juce::dontSendNotification);
    label.setJustificationType (juce::Justification::centred);
    label.setFont (juce::Font (juce::FontOptions (10.5f, juce::Font::bold)));
    label.setColour (juce::Label::textColourId, ColoursPalette::textMuted);
    parent.addAndMakeVisible (label);

    attachment = std::make_unique<juce::AudioProcessorValueTreeState::SliderAttachment> (apvts, paramId, slider);
}

void GravityEngineAudioProcessorEditor::KnobControl::layout (juce::Rectangle<int> bounds)
{
    const int labelH = 14;
    label.setBounds (bounds.removeFromTop (labelH));
    slider.setBounds (bounds);
}

GravityEngineAudioProcessorEditor::GravityEngineAudioProcessorEditor (GravityEngineAudioProcessor& p)
    : AudioProcessorEditor (&p),
      audioProcessor (p)
{
    setLookAndFeel (&lookAndFeel);

    visualizer.bindParameters (audioProcessor.apvts);
    addAndMakeVisible (visualizer);

    // Master & Sidechain bar
    scBlendKnob.init (*this, audioProcessor.apvts, "scBlend", "SC BLEND", ColoursPalette::inspiralBlue);
    scGainKnob.init (*this, audioProcessor.apvts, "scGain", "SC GAIN", ColoursPalette::inspiralBlue);
    masterMixKnob.init (*this, audioProcessor.apvts, "mix", "MIX", ColoursPalette::masterSilver);
    outputGainKnob.init (*this, audioProcessor.apvts, "outputGain", "OUTPUT", ColoursPalette::masterSilver);

    // Stiffness
    stiffAmountKnob.init (*this, audioProcessor.apvts, "stiffAmount", "AMOUNT", ColoursPalette::stiffnessCyan);
    stiffThresholdKnob.init (*this, audioProcessor.apvts, "stiffThreshold", "THRESH", ColoursPalette::stiffnessCyan);
    stiffFreqKnob.init (*this, audioProcessor.apvts, "stiffFreq", "GLASS HZ", ColoursPalette::stiffnessGold);
    stiffQKnob.init (*this, audioProcessor.apvts, "stiffQ", "GLASS Q", ColoursPalette::stiffnessGold);

    // Dilation
    dilationDepthKnob.init (*this, audioProcessor.apvts, "dilationDepth", "REDSHIFT", ColoursPalette::dilationAmber);
    dilationDragKnob.init (*this, audioProcessor.apvts, "dilationDrag", "FRAME DRAG", ColoursPalette::dilationRed, true);
    dilationMassKnob.init (*this, audioProcessor.apvts, "dilationMass", "INERTIA", ColoursPalette::dilationAmber);
    dilationStretchKnob.init (*this, audioProcessor.apvts, "dilationStretch", "STRETCH", ColoursPalette::stiffnessGold);
    dilationGrainKnob.init (*this, audioProcessor.apvts, "dilationGrainSize", "GRAIN MS", ColoursPalette::dilationAmber);
    dilationStretchMixKnob.init (*this, audioProcessor.apvts, "dilationStretchMix", "CLOUD MIX", ColoursPalette::dilationRed);

    // Inspiral + LIGO .CSV
    inspiralSourceBox.addItem ("Envelope (Main/SC)", 1);
    inspiralSourceBox.addItem ("Binary Merger LFO", 2);
    inspiralSourceBox.addItem ("Hybrid (Env + LFO)", 3);
    setAccentProperty (inspiralSourceBox, ColoursPalette::inspiralViolet);
    addAndMakeVisible (inspiralSourceBox);
    inspiralSourceAttachment = std::make_unique<juce::AudioProcessorValueTreeState::ComboBoxAttachment> (
        audioProcessor.apvts, "inspiralSource", inspiralSourceBox);

    inspiralMixKnob.init (*this, audioProcessor.apvts, "inspiralMix", "MIX", ColoursPalette::inspiralViolet);
    inspiralFreqKnob.init (*this, audioProcessor.apvts, "inspiralFreq", "BASE HZ", ColoursPalette::inspiralViolet);
    inspiralRingdownKnob.init (*this, audioProcessor.apvts, "inspiralRingdown", "RINGDOWN", ColoursPalette::inspiralBlue);
    inspiralLfoRateKnob.init (*this, audioProcessor.apvts, "inspiralLfoRate", "MERGER HZ", ColoursPalette::inspiralBlue);

    setAccentProperty (loadLigoButton, ColoursPalette::inspiralBlue);
    loadLigoButton.onClick = [this] { handleLoadLigoCsv(); };
    addAndMakeVisible (loadLigoButton);

    setAccentProperty (clearLigoButton, ColoursPalette::dilationRed);
    clearLigoButton.onClick = [this]
    {
        audioProcessor.clearLigoCsv();
        refreshLigoUiState();
    };
    addAndMakeVisible (clearLigoButton);

    ligoFileLabel.setFont (juce::Font (juce::FontOptions (10.5f)));
    ligoFileLabel.setColour (juce::Label::textColourId, ColoursPalette::textMuted);
    ligoFileLabel.setJustificationType (juce::Justification::centredLeft);
    addAndMakeVisible (ligoFileLabel);

    // Memory
    memoryDepthKnob.init (*this, audioProcessor.apvts, "memoryDepth", "DEPTH", ColoursPalette::memoryEmerald);
    memoryRateKnob.init (*this, audioProcessor.apvts, "memoryRate", "ACCUM", ColoursPalette::memoryEmerald);

    resetMetricButton.setClickingTogglesState (true);
    setAccentProperty (resetMetricButton, ColoursPalette::memoryEmerald);
    resetMetricButton.onClick = [this]
    {
        if (resetMetricButton.getToggleState())
        {
            resetReleaseTicks = 8;
            visualizer.triggerVisualResetSnap();
        }
    };
    addAndMakeVisible (resetMetricButton);
    resetMetricAttachment = std::make_unique<juce::AudioProcessorValueTreeState::ButtonAttachment> (
        audioProcessor.apvts, "memoryReset", resetMetricButton);

    refreshLigoUiState();

    setResizable (true, true);
    setResizeLimits (760, 490, 1600, 1040);
    setSize (920, 580);

    startTimerHz (60);
}

GravityEngineAudioProcessorEditor::~GravityEngineAudioProcessorEditor()
{
    stopTimer();
    setLookAndFeel (nullptr);
}

void GravityEngineAudioProcessorEditor::drawModuleCard (juce::Graphics& g,
                                                        juce::Rectangle<int> bounds,
                                                        const juce::String& title,
                                                        juce::Colour accent) const
{
    const auto r = bounds.toFloat();
    g.setColour (ColoursPalette::panelBg);
    g.fillRoundedRectangle (r, 8.0f);

    g.setColour (ColoursPalette::panelBorder);
    g.drawRoundedRectangle (r.reduced (0.5f), 8.0f, 1.0f);

    // Subtle accent header rule
    const auto bar = juce::Rectangle<float> (r.getX() + 10.0f, r.getY() + 8.0f, 3.0f, 14.0f);
    g.setColour (accent);
    g.fillRoundedRectangle (bar, 1.5f);

    g.setFont (juce::Font (juce::FontOptions (11.5f, juce::Font::bold)));
    g.setColour (ColoursPalette::textPrimary);
    g.drawText (title,
                juce::Rectangle<float> (r.getX() + 19.0f, r.getY() + 6.0f, r.getWidth() - 28.0f, 18.0f),
                juce::Justification::centredLeft);
}

void GravityEngineAudioProcessorEditor::paint (juce::Graphics& g)
{
    g.fillAll (ColoursPalette::bgObsidian);

    // Header bar
    {
        const auto hRect = headerArea.toFloat();
        g.setColour (ColoursPalette::panelBg.darker (0.15f));
        g.fillRoundedRectangle (hRect, 8.0f);
        g.setColour (ColoursPalette::panelBorder);
        g.drawRoundedRectangle (hRect.reduced (0.5f), 8.0f, 1.0f);

        g.setFont (juce::Font (juce::FontOptions (16.0f, juce::Font::bold)));
        g.setColour (ColoursPalette::textPrimary);
        g.drawText ("GRAVITY ENGINE",
                    juce::Rectangle<float> (hRect.getX() + 14.0f, hRect.getY() + 8.0f, 210.0f, 20.0f),
                    juce::Justification::centredLeft);

        g.setFont (juce::Font (juce::FontOptions (10.0f, juce::Font::bold)));
        g.setColour (ColoursPalette::textMuted);
        g.drawText ("RELATIVISTIC SPACETIME METRIC PROCESSOR",
                    juce::Rectangle<float> (hRect.getX() + 14.0f, hRect.getY() + 28.0f, 290.0f, 14.0f),
                    juce::Justification::centredLeft);
    }

    drawModuleCard (g, stiffnessCard, "STIFFNESS  //  NON-NEWTONIAN", ColoursPalette::stiffnessCyan);
    drawModuleCard (g, dilationCard, "DILATION  //  STRETCH & FREEZE", ColoursPalette::dilationAmber);
    drawModuleCard (g, inspiralCard, "INSPIRAL  //  CHIRP & LIGO", ColoursPalette::inspiralViolet);
    drawModuleCard (g, memoryCard, "MEMORY  //  SPACETIME SCAR", ColoursPalette::memoryEmerald);

    // Memory scar accumulator progress meter
    if (! memoryMeterArea.isEmpty())
    {
        const auto meter = memoryMeterArea.toFloat();
        g.setColour (juce::Colour (0xff0b0e16));
        g.fillRoundedRectangle (meter, 4.0f);
        g.setColour (ColoursPalette::panelBorder);
        g.drawRoundedRectangle (meter.reduced (0.5f), 4.0f, 1.0f);

        const float fillW = std::clamp (smoothedMemoryBar, 0.0f, 1.0f) * std::max (0.0f, meter.getWidth() - 4.0f);
        if (fillW > 1.0f)
        {
            const auto fillRect = juce::Rectangle<float> (meter.getX() + 2.0f, meter.getY() + 2.0f, fillW, meter.getHeight() - 4.0f);
            juce::ColourGradient grad (ColoursPalette::memoryEmerald, fillRect.getX(), fillRect.getY(),
                                       ColoursPalette::stiffnessGold, fillRect.getRight(), fillRect.getY(), false);
            g.setGradientFill (grad);
            g.fillRoundedRectangle (fillRect, 3.0f);
        }

        g.setFont (juce::Font (juce::FontOptions (9.5f, juce::Font::bold)));
        g.setColour (ColoursPalette::textPrimary.withAlpha (0.85f));
        g.drawText ("SCAR ACCUM " + juce::String (static_cast<int> (std::round (smoothedMemoryBar * 100.0f))) + "%",
                    memoryMeterArea,
                    juce::Justification::centred);
    }
}

void GravityEngineAudioProcessorEditor::resized()
{
    auto area = getLocalBounds().reduced (10);

    // Top bar
    headerArea = area.removeFromTop (60);
    {
        auto topControls = headerArea.reduced (8, 4);
        topControls.removeFromLeft (240);
        const int knobW = std::min (68, std::max (52, topControls.getWidth() / 4));
        outputGainKnob.layout (topControls.removeFromRight (knobW));
        masterMixKnob.layout (topControls.removeFromRight (knobW));
        scGainKnob.layout (topControls.removeFromRight (knobW));
        scBlendKnob.layout (topControls.removeFromRight (knobW));
    }

    area.removeFromTop (8);

    const int sideW = std::clamp (static_cast<int> (static_cast<float> (getWidth()) * 0.255f), 210, 290);
    auto leftCol = area.removeFromLeft (sideW);
    area.removeFromLeft (8);
    auto rightCol = area.removeFromRight (sideW);
    area.removeFromRight (8);

    // Center visualizer
    visualizer.setBounds (area);

    // Left column: Stiffness (top 48%) & Dilation (bottom 52%)
    const int stiffH = static_cast<int> (static_cast<float> (leftCol.getHeight()) * 0.48f);
    stiffnessCard = leftCol.removeFromTop (stiffH);
    leftCol.removeFromTop (8);
    dilationCard = leftCol;

    {
        auto inner = stiffnessCard.reduced (10);
        inner.removeFromTop (24);
        auto topRow = inner.removeFromTop (inner.getHeight() / 2);
        stiffAmountKnob.layout (topRow.removeFromLeft (topRow.getWidth() / 2));
        stiffThresholdKnob.layout (topRow);
        stiffFreqKnob.layout (inner.removeFromLeft (inner.getWidth() / 2));
        stiffQKnob.layout (inner);
    }

    {
        auto inner = dilationCard.reduced (10);
        inner.removeFromTop (24);
        auto row1 = inner.removeFromTop (inner.getHeight() / 2);
        const int cellW1 = row1.getWidth() / 3;
        dilationDepthKnob.layout (row1.removeFromLeft (cellW1));
        dilationDragKnob.layout (row1.removeFromLeft (cellW1));
        dilationMassKnob.layout (row1);

        const int cellW2 = inner.getWidth() / 3;
        dilationStretchKnob.layout (inner.removeFromLeft (cellW2));
        dilationGrainKnob.layout (inner.removeFromLeft (cellW2));
        dilationStretchMixKnob.layout (inner);
    }

    // Right column: Inspiral + LIGO (top 60%) & Memory (bottom 40%)
    const int inspH = static_cast<int> (static_cast<float> (rightCol.getHeight()) * 0.60f);
    inspiralCard = rightCol.removeFromTop (inspH);
    rightCol.removeFromTop (8);
    memoryCard = rightCol;

    {
        auto inner = inspiralCard.reduced (10);
        inner.removeFromTop (24);
        inspiralSourceBox.setBounds (inner.removeFromTop (24));
        inner.removeFromTop (6);

        auto ligoRow = inner.removeFromTop (24);
        clearLigoButton.setBounds (ligoRow.removeFromRight (26));
        ligoRow.removeFromRight (4);
        loadLigoButton.setBounds (ligoRow);
        inner.removeFromTop (3);
        ligoFileLabel.setBounds (inner.removeFromTop (14));
        inner.removeFromTop (4);

        auto row1 = inner.removeFromTop (inner.getHeight() / 2);
        inspiralMixKnob.layout (row1.removeFromLeft (row1.getWidth() / 2));
        inspiralFreqKnob.layout (row1);
        inspiralRingdownKnob.layout (inner.removeFromLeft (inner.getWidth() / 2));
        inspiralLfoRateKnob.layout (inner);
    }

    {
        auto inner = memoryCard.reduced (10);
        inner.removeFromTop (24);
        resetMetricButton.setBounds (inner.removeFromBottom (26));
        inner.removeFromBottom (6);
        memoryMeterArea = inner.removeFromBottom (16);
        inner.removeFromBottom (6);

        memoryDepthKnob.layout (inner.removeFromLeft (inner.getWidth() / 2));
        memoryRateKnob.layout (inner);
    }
}

void GravityEngineAudioProcessorEditor::timerCallback()
{
    if (resetReleaseTicks > 0)
    {
        --resetReleaseTicks;
        if (resetReleaseTicks == 0)
        {
            if (auto* param = audioProcessor.apvts.getParameter ("memoryReset"))
            {
                param->beginChangeGesture();
                param->setValueNotifyingHost (0.0f);
                param->endChangeGesture();
            }
        }
    }

    auto& bridge = audioProcessor.getTelemetry();
    const float rawMem = bridge.metrics.memoryAvg.load (std::memory_order_relaxed);
    smoothedMemoryBar += 0.22f * (rawMem - smoothedMemoryBar);

    const bool hasLigo = audioProcessor.copyLigoPreview (ligoPreviewCache);
    visualizer.updateFromTelemetry (bridge,
                                    hasLigo,
                                    ligoPreviewCache,
                                    audioProcessor.isSidechainActive(),
                                    audioProcessor.isNonRealtime());

    repaint (memoryMeterArea);
}

void GravityEngineAudioProcessorEditor::refreshLigoUiState()
{
    const auto name = audioProcessor.getLoadedLigoName();
    const bool loaded = name.isNotEmpty();
    clearLigoButton.setEnabled (loaded);
    clearLigoButton.setAlpha (loaded ? 1.0f : 0.35f);
    ligoFileLabel.setText (loaded ? ("LIGO: " + name) : "LIGO: Analytical Chirp", juce::dontSendNotification);
    ligoFileLabel.setColour (juce::Label::textColourId, loaded ? ColoursPalette::inspiralBlue : ColoursPalette::textMuted);
}

void GravityEngineAudioProcessorEditor::handleLoadLigoCsv()
{
    fileChooser = std::make_unique<juce::FileChooser> ("Select LIGO Strain .CSV File",
                                                       juce::File {},
                                                       "*.csv;*.txt");

    juce::Component::SafePointer<GravityEngineAudioProcessorEditor> safeThis (this);
    fileChooser->launchAsync (juce::FileBrowserComponent::openMode | juce::FileBrowserComponent::canSelectFiles,
                              [safeThis] (const juce::FileChooser& chooser)
                              {
                                  if (safeThis == nullptr)
                                      return;

                                  const auto file = chooser.getResult();
                                  if (file.existsAsFile() && safeThis->audioProcessor.loadLigoCsvFile (file))
                                  {
                                      if (auto* srcParam = safeThis->audioProcessor.apvts.getParameter ("inspiralSource"))
                                      {
                                          const int currentIdx = static_cast<int> (std::lround (srcParam->convertFrom0to1 (srcParam->getValue())));
                                          if (currentIdx == 0)
                                          {
                                              srcParam->beginChangeGesture();
                                              srcParam->setValueNotifyingHost (srcParam->convertTo0to1 (1.0f));
                                              srcParam->endChangeGesture();
                                          }
                                      }
                                  }
                                  safeThis->refreshLigoUiState();
                              });
}
