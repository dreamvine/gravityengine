#pragma once

#include <JuceHeader.h>

namespace gravity::ui
{

namespace ColoursPalette
{
    inline const juce::Colour bgObsidian     { 0xff090a0f };
    inline const juce::Colour bgDeep         { 0xff06070b };
    inline const juce::Colour panelBg        { 0xff10141e };
    inline const juce::Colour panelBorder    { 0xff222a3d };
    inline const juce::Colour textPrimary    { 0xffe8eef9 };
    inline const juce::Colour textMuted      { 0xff818ca6 };
    inline const juce::Colour stiffnessCyan  { 0xff3ce8ff };
    inline const juce::Colour stiffnessGold  { 0xfff6c85f };
    inline const juce::Colour dilationAmber  { 0xffff8f3a };
    inline const juce::Colour dilationRed    { 0xffe83f5b };
    inline const juce::Colour inspiralViolet { 0xff9b6dff };
    inline const juce::Colour inspiralBlue   { 0xff59b8ff };
    inline const juce::Colour memoryEmerald  { 0xff46f0bd };
    inline const juce::Colour masterSilver   { 0xffc6d3e8 };
} // namespace ColoursPalette

class GravityLookAndFeel : public juce::LookAndFeel_V4
{
public:
    GravityLookAndFeel()
    {
        setColour (juce::ResizableWindow::backgroundColourId, ColoursPalette::bgObsidian);
        setColour (juce::PopupMenu::backgroundColourId, ColoursPalette::panelBg);
        setColour (juce::PopupMenu::textColourId, ColoursPalette::textPrimary);
        setColour (juce::PopupMenu::highlightedBackgroundColourId, juce::Colour (0xff1d2538));
        setColour (juce::PopupMenu::highlightedTextColourId, ColoursPalette::stiffnessCyan);
        setColour (juce::ComboBox::backgroundColourId, juce::Colour (0xff131824));
        setColour (juce::ComboBox::outlineColourId, ColoursPalette::panelBorder);
        setColour (juce::ComboBox::textColourId, ColoursPalette::textPrimary);
        setColour (juce::ComboBox::arrowColourId, ColoursPalette::textMuted);
    }

    static juce::Colour getAccentColour (const juce::Component& comp, juce::Colour fallback)
    {
        if (comp.getProperties().contains ("accent"))
            return juce::Colour (static_cast<uint32_t> (static_cast<int64_t> (comp.getProperties()["accent"])));
        return fallback;
    }

    void drawRotarySlider (juce::Graphics& g,
                           int x,
                           int y,
                           int width,
                           int height,
                           float sliderPosProportional,
                           float rotaryStartAngle,
                           float rotaryEndAngle,
                           juce::Slider& slider) override
    {
        const auto bounds = juce::Rectangle<float> (static_cast<float> (x),
                                                    static_cast<float> (y),
                                                    static_cast<float> (width),
                                                    static_cast<float> (height)).reduced (4.0f);

        const float radius = std::max (8.0f, std::min (bounds.getWidth(), bounds.getHeight()) * 0.5f);
        const auto centre = bounds.getCentre();
        const float angle = rotaryStartAngle + sliderPosProportional * (rotaryEndAngle - rotaryStartAngle);
        const auto accent = getAccentColour (slider, ColoursPalette::stiffnessCyan);

        // Outer track
        const float trackRadius = radius - 2.0f;
        juce::Path trackArc;
        trackArc.addCentredArc (centre.x, centre.y, trackRadius, trackRadius, 0.0f, rotaryStartAngle, rotaryEndAngle, true);
        g.setColour (juce::Colour (0xff1d2333));
        g.strokePath (trackArc, juce::PathStrokeType (2.6f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));

        // Active value arc (bipolar support if property "bipolar" is set)
        const bool bipolar = static_cast<bool> (slider.getProperties().getWithDefault ("bipolar", false));
        const float arcOrigin = bipolar ? 0.5f * (rotaryStartAngle + rotaryEndAngle) : rotaryStartAngle;
        if (std::abs (angle - arcOrigin) > 0.005f)
        {
            juce::Path glowArc;
            glowArc.addCentredArc (centre.x, centre.y, trackRadius, trackRadius, 0.0f,
                                   std::min (arcOrigin, angle), std::max (arcOrigin, angle), true);
            g.setColour (accent.withAlpha (0.24f));
            g.strokePath (glowArc, juce::PathStrokeType (6.0f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));

            g.setColour (accent);
            g.strokePath (glowArc, juce::PathStrokeType (2.6f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
        }

        // Obsidian metallic knob cap
        const float capRadius = std::max (4.0f, trackRadius - 6.0f);
        const auto capBounds = juce::Rectangle<float> (capRadius * 2.0f, capRadius * 2.0f).withCentre (centre);
        juce::ColourGradient capGrad (juce::Colour (0xff212838), centre.x, capBounds.getY(),
                                      juce::Colour (0xff0b0d14), centre.x, capBounds.getBottom(), false);
        g.setGradientFill (capGrad);
        g.fillEllipse (capBounds);

        g.setColour (slider.isMouseOverOrDragging() ? accent.withAlpha (0.55f) : juce::Colour (0xff2a3347));
        g.drawEllipse (capBounds, 1.0f);

        // Luminous pointer line
        const float innerR = capRadius * 0.28f;
        const float outerR = capRadius * 0.88f;
        const float sinA = std::sin (angle);
        const float cosA = -std::cos (angle);
        juce::Line<float> pointer (centre.x + sinA * innerR, centre.y + cosA * innerR,
                                   centre.x + sinA * outerR, centre.y + cosA * outerR);
        g.setColour (accent.brighter (0.25f));
        g.drawLine (pointer, 2.0f);
    }

    void drawComboBox (juce::Graphics& g,
                       int width,
                       int height,
                       bool isButtonDown,
                       int,
                       int,
                       int,
                       int,
                       juce::ComboBox& box) override
    {
        const auto bounds = juce::Rectangle<float> (0.0f, 0.0f, static_cast<float> (width), static_cast<float> (height)).reduced (0.5f);
        const auto accent = getAccentColour (box, ColoursPalette::inspiralViolet);

        g.setColour (isButtonDown ? juce::Colour (0xff1a2030) : juce::Colour (0xff121622));
        g.fillRoundedRectangle (bounds, 5.0f);

        g.setColour (box.isMouseOver() ? accent.withAlpha (0.7f) : ColoursPalette::panelBorder);
        g.drawRoundedRectangle (bounds, 5.0f, 1.0f);

        // Chevron arrow
        const float arrowX = static_cast<float> (width) - 14.0f;
        const float arrowY = static_cast<float> (height) * 0.5f;
        juce::Path chevron;
        chevron.startNewSubPath (arrowX - 4.0f, arrowY - 2.0f);
        chevron.lineTo (arrowX, arrowY + 2.5f);
        chevron.lineTo (arrowX + 4.0f, arrowY - 2.0f);
        g.setColour (accent.withAlpha (0.85f));
        g.strokePath (chevron, juce::PathStrokeType (1.5f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
    }

    void drawButtonBackground (juce::Graphics& g,
                               juce::Button& button,
                               const juce::Colour&,
                               bool shouldDrawButtonAsHighlighted,
                               bool shouldDrawButtonAsDown) override
    {
        const auto bounds = button.getLocalBounds().toFloat().reduced (0.5f);
        const auto accent = getAccentColour (button, ColoursPalette::inspiralViolet);
        const bool toggled = button.getToggleState();

        auto fill = juce::Colour (0xff141926);
        if (shouldDrawButtonAsDown || toggled)
            fill = accent.withAlpha (0.24f);
        else if (shouldDrawButtonAsHighlighted)
            fill = juce::Colour (0xff1b2233);

        g.setColour (fill);
        g.fillRoundedRectangle (bounds, 5.0f);

        g.setColour ((toggled || shouldDrawButtonAsDown || shouldDrawButtonAsHighlighted)
                         ? accent.withAlpha (0.9f)
                         : ColoursPalette::panelBorder);
        g.drawRoundedRectangle (bounds, 5.0f, 1.0f);
    }

    void drawButtonText (juce::Graphics& g,
                         juce::TextButton& button,
                         bool shouldDrawButtonAsHighlighted,
                         bool shouldDrawButtonAsDown) override
    {
        const auto accent = getAccentColour (button, ColoursPalette::textPrimary);
        const bool active = button.getToggleState() || shouldDrawButtonAsDown;
        g.setFont (juce::Font (juce::FontOptions (11.0f, juce::Font::bold)));
        g.setColour (active ? accent.brighter (0.4f)
                            : (shouldDrawButtonAsHighlighted ? ColoursPalette::textPrimary : ColoursPalette::textPrimary.withAlpha (0.88f)));
        g.drawFittedText (button.getButtonText(), button.getLocalBounds().reduced (6, 2), juce::Justification::centred, 1);
    }
};

} // namespace gravity::ui
