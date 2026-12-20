#include "PluginProcessor.h"
#include "PluginEditor.h"
#include <cmath>

namespace
{
juce::AudioProcessorValueTreeState::ParameterLayout createParameterLayout()
{
    using namespace juce;
    std::vector<std::unique_ptr<RangedAudioParameter>> params;

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "scBlend", 1 },
        "Sidechain Blend",
        NormalisableRange<float> (0.0f, 1.0f, 0.001f),
        0.0f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "scGain", 1 },
        "Sidechain Gain",
        NormalisableRange<float> (-24.0f, 36.0f, 0.1f),
        0.0f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "stiffAmount", 1 },
        "Stiffness Amount",
        NormalisableRange<float> (0.0f, 1.0f, 0.001f),
        0.35f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "stiffThreshold", 1 },
        "Stiffness Threshold",
        NormalisableRange<float> (-48.0f, 0.0f, 0.1f),
        -18.0f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "stiffFreq", 1 },
        "Stiffness Glass Freq",
        NormalisableRange<float> (400.0f, 9000.0f, 1.0f, 0.35f),
        2600.0f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "stiffQ", 1 },
        "Stiffness Glass Q",
        NormalisableRange<float> (1.0f, 20.0f, 0.05f, 0.5f),
        10.0f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "dilationDepth", 1 },
        "Dilation Redshift",
        NormalisableRange<float> (0.0f, 1.0f, 0.001f),
        0.30f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "dilationDrag", 1 },
        "Dilation Frame Drag",
        NormalisableRange<float> (-1.0f, 1.0f, 0.001f),
        0.25f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "dilationMass", 1 },
        "Dilation Well Inertia",
        NormalisableRange<float> (0.0f, 1.0f, 0.001f),
        0.45f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "dilationStretch", 1 },
        "Dilation Stretch",
        NormalisableRange<float> (0.0f, 1.0f, 0.001f),
        0.0f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "dilationGrainSize", 1 },
        "Dilation Grain Size",
        NormalisableRange<float> (180.0f, 320.0f, 0.5f),
        250.0f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "dilationStretchMix", 1 },
        "Dilation Stretch Mix",
        NormalisableRange<float> (0.0f, 1.0f, 0.001f),
        0.55f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "inspiralMix", 1 },
        "Inspiral Mix",
        NormalisableRange<float> (0.0f, 1.0f, 0.001f),
        0.30f));

    params.push_back (std::make_unique<AudioParameterChoice> (
        ParameterID { "inspiralSource", 1 },
        "Inspiral Source",
        StringArray { "Envelope (Main/SC)", "Binary Merger LFO", "Hybrid (Env + LFO)" },
        0));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "inspiralFreq", 1 },
        "Inspiral Base Freq",
        NormalisableRange<float> (40.0f, 1200.0f, 0.5f, 0.35f),
        140.0f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "inspiralRingdown", 1 },
        "Inspiral Ringdown",
        NormalisableRange<float> (0.0f, 1.0f, 0.001f),
        0.55f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "inspiralLfoRate", 1 },
        "Inspiral Merger Rate",
        NormalisableRange<float> (0.05f, 4.0f, 0.001f, 0.4f),
        0.25f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "memoryDepth", 1 },
        "Memory Depth",
        NormalisableRange<float> (0.0f, 1.0f, 0.001f),
        0.35f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "memoryRate", 1 },
        "Memory Accumulation",
        NormalisableRange<float> (0.0f, 1.0f, 0.001f),
        0.40f));

    params.push_back (std::make_unique<AudioParameterBool> (
        ParameterID { "memoryReset", 1 },
        "Memory Reset",
        false));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "mix", 1 },
        "Master Mix",
        NormalisableRange<float> (0.0f, 1.0f, 0.001f),
        1.0f));

    params.push_back (std::make_unique<AudioParameterFloat> (
        ParameterID { "outputGain", 1 },
        "Output Gain",
        NormalisableRange<float> (-24.0f, 12.0f, 0.1f),
        0.0f));

    return { params.begin(), params.end() };
}
} // namespace

GravityEngineAudioProcessor::GravityEngineAudioProcessor()
    : AudioProcessor (BusesProperties()
                          .withInput ("Input", juce::AudioChannelSet::stereo(), true)
                          .withOutput ("Output", juce::AudioChannelSet::stereo(), true)
                          .withInput ("Sidechain", juce::AudioChannelSet::stereo(), false)),
      apvts (*this, nullptr, "GravityEngine", createParameterLayout())
{
    pScBlend = apvts.getRawParameterValue ("scBlend");
    pScGain = apvts.getRawParameterValue ("scGain");
    pStiffAmount = apvts.getRawParameterValue ("stiffAmount");
    pStiffThreshold = apvts.getRawParameterValue ("stiffThreshold");
    pStiffFreq = apvts.getRawParameterValue ("stiffFreq");
    pStiffQ = apvts.getRawParameterValue ("stiffQ");
    pDilationDepth = apvts.getRawParameterValue ("dilationDepth");
    pDilationDrag = apvts.getRawParameterValue ("dilationDrag");
    pDilationMass = apvts.getRawParameterValue ("dilationMass");
    pDilationStretch = apvts.getRawParameterValue ("dilationStretch");
    pDilationGrainSize = apvts.getRawParameterValue ("dilationGrainSize");
    pDilationStretchMix = apvts.getRawParameterValue ("dilationStretchMix");
    pInspiralMix = apvts.getRawParameterValue ("inspiralMix");
    pInspiralSource = apvts.getRawParameterValue ("inspiralSource");
    pInspiralFreq = apvts.getRawParameterValue ("inspiralFreq");
    pInspiralRingdown = apvts.getRawParameterValue ("inspiralRingdown");
    pInspiralLfoRate = apvts.getRawParameterValue ("inspiralLfoRate");
    pMemoryDepth = apvts.getRawParameterValue ("memoryDepth");
    pMemoryRate = apvts.getRawParameterValue ("memoryRate");
    pMemoryReset = apvts.getRawParameterValue ("memoryReset");
    pMix = apvts.getRawParameterValue ("mix");
    pOutputGain = apvts.getRawParameterValue ("outputGain");
}

void GravityEngineAudioProcessor::prepareToPlay (double sampleRate, int /*samplesPerBlock*/)
{
    setLatencySamples (0);
    dsp.prepare (sampleRate);
    hasLastPlayHeadSample = false;
    expectedNextSample = 0;
    needsParameterSnap.store (true, std::memory_order_release);
}

void GravityEngineAudioProcessor::releaseResources()
{
}

void GravityEngineAudioProcessor::reset()
{
    dsp.reset();
    hasLastPlayHeadSample = false;
    expectedNextSample = 0;
    needsParameterSnap.store (true, std::memory_order_release);
}

void GravityEngineAudioProcessor::setNonRealtime (bool isProcessingNonRealtime) noexcept
{
    AudioProcessor::setNonRealtime (isProcessingNonRealtime);
    if (isProcessingNonRealtime && ! wasNonRealtime)
        pendingNonRealtimeReset.store (true, std::memory_order_release);
    wasNonRealtime = isProcessingNonRealtime;
}

bool GravityEngineAudioProcessor::isBusesLayoutSupported (const BusesLayout& layouts) const
{
    const auto& mainOutput = layouts.getMainOutputChannelSet();
    const auto& mainInput = layouts.getMainInputChannelSet();

    if (mainOutput != juce::AudioChannelSet::stereo() || mainInput != juce::AudioChannelSet::stereo())
        return false;

    if (layouts.inputBuses.size() > 1)
    {
        const auto& sidechain = layouts.inputBuses.getReference (1);
        if (! sidechain.isDisabled()
            && sidechain != juce::AudioChannelSet::mono()
            && sidechain != juce::AudioChannelSet::stereo())
        {
            return false;
        }
    }

    return true;
}

gravity::dsp::GravityParams GravityEngineAudioProcessor::readParameters() const noexcept
{
    gravity::dsp::GravityParams p;
    p.scBlend = pScBlend->load (std::memory_order_relaxed);
    p.scGainDb = pScGain->load (std::memory_order_relaxed);
    p.stiffAmount = pStiffAmount->load (std::memory_order_relaxed);
    p.stiffThresholdDb = pStiffThreshold->load (std::memory_order_relaxed);
    p.stiffFreqHz = pStiffFreq->load (std::memory_order_relaxed);
    p.stiffQ = pStiffQ->load (std::memory_order_relaxed);
    p.dilationDepth = pDilationDepth->load (std::memory_order_relaxed);
    p.dilationDrag = pDilationDrag->load (std::memory_order_relaxed);
    p.dilationMass = pDilationMass->load (std::memory_order_relaxed);
    p.dilationStretch = pDilationStretch->load (std::memory_order_relaxed);
    p.dilationGrainSizeMs = pDilationGrainSize->load (std::memory_order_relaxed);
    p.dilationStretchMix = pDilationStretchMix->load (std::memory_order_relaxed);
    p.inspiralMix = pInspiralMix->load (std::memory_order_relaxed);
    p.inspiralSource = static_cast<int> (std::lround (pInspiralSource->load (std::memory_order_relaxed)));
    p.inspiralFreqHz = pInspiralFreq->load (std::memory_order_relaxed);
    p.inspiralRingdown = pInspiralRingdown->load (std::memory_order_relaxed);
    p.inspiralLfoRateHz = pInspiralLfoRate->load (std::memory_order_relaxed);
    p.memoryDepth = pMemoryDepth->load (std::memory_order_relaxed);
    p.memoryRate = pMemoryRate->load (std::memory_order_relaxed);
    p.memoryReset = pMemoryReset->load (std::memory_order_relaxed) >= 0.5f;
    p.masterMix = pMix->load (std::memory_order_relaxed);
    p.outputGainDb = pOutputGain->load (std::memory_order_relaxed);
    return p;
}

void GravityEngineAudioProcessor::processBlock (juce::AudioBuffer<float>& buffer, juce::MidiBuffer&)
{
    juce::ScopedNoDenormals noDenormals;

    const int numSamples = buffer.getNumSamples();
    if (numSamples <= 0)
        return;

    auto mainOut = getBusBuffer (buffer, false, 0);
    if (mainOut.getNumChannels() < 2)
    {
        mainOut.clear();
        return;
    }

    auto mainIn = getBusBuffer (buffer, true, 0);
    float* outL = mainOut.getWritePointer (0);
    float* outR = mainOut.getWritePointer (1);

    if (mainIn.getNumChannels() >= 2)
    {
        const float* inL = mainIn.getReadPointer (0);
        const float* inR = mainIn.getReadPointer (1);
        if (outL != inL)
            std::copy (inL, inL + numSamples, outL);
        if (outR != inR)
            std::copy (inR, inR + numSamples, outR);
    }
    else
    {
        mainOut.clear();
    }

    const float* scL = nullptr;
    const float* scR = nullptr;
    if (const auto* scBus = getBus (true, 1); scBus != nullptr && scBus->isEnabled())
    {
        const auto scBuffer = getBusBuffer (buffer, true, 1);
        const int scChannels = scBuffer.getNumChannels();
        if (scChannels >= 2)
        {
            scL = scBuffer.getReadPointer (0);
            scR = scBuffer.getReadPointer (1);
        }
        else if (scChannels == 1)
        {
            scL = scBuffer.getReadPointer (0);
            scR = scL;
        }
    }

    const bool nonRealtime = isNonRealtime();
    const auto params = readParameters();

    if (pendingNonRealtimeReset.exchange (false, std::memory_order_acq_rel))
    {
        dsp.reset();
        hasLastPlayHeadSample = false;
        needsParameterSnap.store (true, std::memory_order_release);
    }

    if (needsParameterSnap.exchange (false, std::memory_order_acq_rel))
        dsp.snapParameters (params);

    bool playHeadJumped = false;
    int64_t playHeadSample = expectedNextSample;
    if (const auto* playHead = getPlayHead())
    {
        if (const auto pos = playHead->getPosition())
        {
            if (const auto timeSamples = pos->getTimeInSamples())
            {
                const int64_t curSample = *timeSamples;
                playHeadSample = curSample;
                if (! hasLastPlayHeadSample || std::abs (curSample - expectedNextSample) > 1)
                    playHeadJumped = true;

                expectedNextSample = curSample + static_cast<int64_t> (numSamples);
                hasLastPlayHeadSample = true;
            }
        }
    }

    dsp.processBlock (outL, outR, scL, scR, numSamples, params, nonRealtime, playHeadJumped, playHeadSample);
}

juce::AudioProcessorEditor* GravityEngineAudioProcessor::createEditor()
{
    return new GravityEngineAudioProcessorEditor (*this);
}

bool GravityEngineAudioProcessor::hasEditor() const
{
    return true;
}

const juce::String GravityEngineAudioProcessor::getName() const
{
    return JucePlugin_Name;
}

bool GravityEngineAudioProcessor::acceptsMidi() const
{
    return false;
}

bool GravityEngineAudioProcessor::producesMidi() const
{
    return false;
}

bool GravityEngineAudioProcessor::isMidiEffect() const
{
    return false;
}

double GravityEngineAudioProcessor::getTailLengthSeconds() const
{
    return 2.5;
}

int GravityEngineAudioProcessor::getNumPrograms()
{
    return 1;
}

int GravityEngineAudioProcessor::getCurrentProgram()
{
    return 0;
}

void GravityEngineAudioProcessor::setCurrentProgram (int)
{
}

const juce::String GravityEngineAudioProcessor::getProgramName (int)
{
    return {};
}

void GravityEngineAudioProcessor::changeProgramName (int, const juce::String&)
{
}

void GravityEngineAudioProcessor::getStateInformation (juce::MemoryBlock& destData)
{
    const auto state = apvts.copyState();
    if (const auto xml = state.createXml())
    {
        juce::String pathCopy;
        {
            const juce::SpinLock::ScopedLockType lock (ligoMetaLock);
            pathCopy = loadedLigoPath;
        }
        if (pathCopy.isNotEmpty())
            xml->setAttribute ("ligoCsvPath", pathCopy);

        copyXmlToBinary (*xml, destData);
    }
}

void GravityEngineAudioProcessor::setStateInformation (const void* data, int sizeInBytes)
{
    const auto xmlState = getXmlFromBinary (data, sizeInBytes);
    if (xmlState != nullptr && xmlState->hasTagName (apvts.state.getType()))
    {
        const auto savedPath = xmlState->getStringAttribute ("ligoCsvPath");
        apvts.replaceState (juce::ValueTree::fromXml (*xmlState));
        needsParameterSnap.store (true, std::memory_order_release);

        if (savedPath.isNotEmpty())
        {
            const juce::File csvFile (savedPath);
            if (csvFile.existsAsFile())
                loadLigoCsvFile (csvFile);
        }
        else
        {
            clearLigoCsv();
        }
    }
}

gravity::dsp::TelemetryBridge& GravityEngineAudioProcessor::getTelemetry() noexcept
{
    return dsp.getTelemetry();
}

bool GravityEngineAudioProcessor::loadLigoCsvFile (const juce::File& file)
{
    if (! file.existsAsFile())
        return false;

    const auto text = file.loadFileAsString();
    if (text.isEmpty())
        return false;

    if (! dsp.getLigoBuffer().loadFromCsvText (text.toStdString()))
        return false;

    const juce::SpinLock::ScopedLockType lock (ligoMetaLock);
    loadedLigoName = file.getFileName();
    loadedLigoPath = file.getFullPathName();
    return true;
}

void GravityEngineAudioProcessor::clearLigoCsv()
{
    dsp.getLigoBuffer().clear();
    const juce::SpinLock::ScopedLockType lock (ligoMetaLock);
    loadedLigoName.clear();
    loadedLigoPath.clear();
}

juce::String GravityEngineAudioProcessor::getLoadedLigoName() const
{
    const juce::SpinLock::ScopedLockType lock (ligoMetaLock);
    return loadedLigoName;
}

bool GravityEngineAudioProcessor::copyLigoPreview (std::array<float, 256>& out) const
{
    return dsp.getLigoBuffer().copyPreview (out);
}

bool GravityEngineAudioProcessor::isSidechainActive() const noexcept
{
    if (const auto* scBus = getBus (true, 1))
        return scBus->isEnabled();
    return false;
}

juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter()
{
    return new GravityEngineAudioProcessor();
}
