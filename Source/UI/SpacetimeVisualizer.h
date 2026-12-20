#pragma once

#include <JuceHeader.h>
#include "../DSP/TelemetryFifo.h"
#include "GravityLookAndFeel.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace gravity::ui
{

class SpacetimeVisualizer : public juce::Component
{
public:
    SpacetimeVisualizer()
    {
        setOpaque (true);
        waveL.fill (0.0f);
        waveR.fill (0.0f);
        chirpWave.fill (0.0f);
        ligoPreview.fill (0.0f);
    }

    ~SpacetimeVisualizer() override
    {
        endActiveGestures();
    }

    void bindParameters (juce::AudioProcessorValueTreeState& apvts)
    {
        paramStretch = apvts.getParameter ("dilationStretch");
        paramDrag = apvts.getParameter ("dilationDrag");
        paramDepth = apvts.getParameter ("dilationDepth");
    }

    void updateFromTelemetry (gravity::dsp::TelemetryBridge& bridge,
                              bool ligoAvailable,
                              const std::array<float, 256>& previewData,
                              bool sidechainEnabled,
                              bool nonRealtime)
    {
        // Step double-click spring-back animation cleanly while gestures are held
        if (springActive && paramStretch != nullptr && paramDrag != nullptr)
        {
            const float curS = paramStretch->getValue();
            const float curD = paramDrag->getValue();
            const float nextS = curS + 0.24f * (0.0f - curS);
            const float nextD = curD + 0.24f * (0.5f - curD);

            if (nextS < 0.003f && std::abs (nextD - 0.5f) < 0.003f)
            {
                paramStretch->setValueNotifyingHost (0.0f);
                paramDrag->setValueNotifyingHost (0.5f);
                endActiveGestures();
                springActive = false;
            }
            else
            {
                paramStretch->setValueNotifyingHost (nextS);
                paramDrag->setValueNotifyingHost (nextD);
            }
        }

        // Sync bidirectional sphere position from APVTS (reflects automation, knobs, and sphere drag)
        if (paramStretch != nullptr)
            visParamStretch = paramStretch->getValue();
        if (paramDrag != nullptr)
            visParamDrag = paramDrag->getValue() * 2.0f - 1.0f;
        if (paramDepth != nullptr)
            visParamDepth = paramDepth->getValue();

        std::array<gravity::dsp::WaveSample, 256> drained {};
        const size_t n = bridge.waveFifo.pop (drained.data(), drained.size());
        for (size_t i = 0U; i < n; ++i)
        {
            waveL[writeIdx] = drained[i].l;
            waveR[writeIdx] = drained[i].r;
            chirpWave[writeIdx] = drained[i].chirp;
            writeIdx = (writeIdx + 1U) & 255U;
        }

        const auto& m = bridge.metrics;
        const float targetRms = 0.5f * (m.inputRmsL.load (std::memory_order_relaxed)
                                      + m.inputRmsR.load (std::memory_order_relaxed));
        const float targetStereo = m.stereoDiff.load (std::memory_order_relaxed);
        const float targetWell = m.dilationWellNorm.load (std::memory_order_relaxed);
        const float targetDrag = m.dilationDragNorm.load (std::memory_order_relaxed);
        const float targetStretch = m.dilationStretchNorm.load (std::memory_order_relaxed);
        const float targetStiffA = m.stiffnessAlpha.load (std::memory_order_relaxed);
        const float targetStiffShock = m.stiffnessShock.load (std::memory_order_relaxed);
        const float targetInspPhase = m.inspiralPhase.load (std::memory_order_relaxed);
        const float targetInspPitch = m.inspiralPitchNorm.load (std::memory_order_relaxed);
        const float targetInspAmp = m.inspiralAmpNorm.load (std::memory_order_relaxed);
        const float targetInspStrain = m.inspiralStrain.load (std::memory_order_relaxed);
        const float targetMemL = m.memoryL.load (std::memory_order_relaxed);
        const float targetMemR = m.memoryR.load (std::memory_order_relaxed);
        const float targetMemAvg = m.memoryAvg.load (std::memory_order_relaxed);
        const uint32_t resetPulses = m.resetPulseCount.load (std::memory_order_relaxed);

        visRms += 0.28f * (targetRms - visRms);
        visStereoDiff += 0.25f * (targetStereo - visStereoDiff);
        visWell += 0.22f * (targetWell - visWell);
        visDrag += 0.22f * (targetDrag - visDrag);
        visStretchTelemetry += 0.22f * (targetStretch - visStretchTelemetry);
        visStiffAlpha += 0.35f * (targetStiffA - visStiffAlpha);
        visStiffShock = std::max (visStiffShock * 0.86f, targetStiffShock);
        visInspiralPhase = targetInspPhase;
        visInspiralPitch += 0.25f * (targetInspPitch - visInspiralPitch);
        visInspiralAmp += 0.25f * (targetInspAmp - visInspiralAmp);
        visInspiralStrain += 0.35f * (targetInspStrain - visInspiralStrain);
        visMemL += 0.20f * (targetMemL - visMemL);
        visMemR += 0.20f * (targetMemR - visMemR);
        visMemAvg += 0.20f * (targetMemAvg - visMemAvg);

        isFrozen = m.dilationFrozen.load (std::memory_order_relaxed) || (visParamStretch >= 0.85f);
        hasLigo = ligoAvailable || m.ligoActive.load (std::memory_order_relaxed);
        if (ligoAvailable)
            ligoPreview = previewData;

        hasSidechain = sidechainEnabled || m.sidechainActive.load (std::memory_order_relaxed);
        isOffline = nonRealtime || m.offlineActive.load (std::memory_order_relaxed);

        // Spawn crystalline shockwave rings on sharp Stiffness threshold crossings
        if (targetStiffA > 0.18f && targetStiffShock > 0.12f && shockCooldown == 0)
        {
            spawnShockRing (0.45f + 0.55f * std::min (1.0f, targetStiffShock));
            shockCooldown = 5;
        }
        if (shockCooldown > 0)
            --shockCooldown;

        for (auto& ring : shockRings)
        {
            if (ring.active)
            {
                ring.radius += 0.032f;
                ring.alpha *= 0.91f;
                if (ring.radius >= 1.15f || ring.alpha < 0.02f)
                    ring.active = false;
            }
        }

        if (resetPulses != lastResetPulseCount)
        {
            lastResetPulseCount = resetPulses;
            resetFlash = 1.0f;
        }
        resetFlash *= 0.86f;
        if (resetFlash < 0.01f)
            resetFlash = 0.0f;

        animTime += 1.0f / 60.0f;
        repaint();
    }

    void triggerVisualResetSnap() noexcept
    {
        resetFlash = 1.0f;
    }

    void mouseMove (const juce::MouseEvent& e) override
    {
        const bool overSphere = isPointNearSphere (e.position);
        if (overSphere != hoveringSphere)
        {
            hoveringSphere = overSphere;
            setMouseCursor (overSphere ? juce::MouseCursor::PointingHandCursor : juce::MouseCursor::NormalCursor);
            repaint();
        }
    }

    void mouseExit (const juce::MouseEvent&) override
    {
        if (hoveringSphere)
        {
            hoveringSphere = false;
            if (dragMode == DragMode::None)
                setMouseCursor (juce::MouseCursor::NormalCursor);
            repaint();
        }
    }

    void mouseDown (const juce::MouseEvent& e) override
    {
        if (e.position.y < 58.0f)
            return;

        endActiveGestures();
        springActive = false;
        dragStartPos = e.position;

        if (e.mods.isAltDown() && paramDepth != nullptr)
        {
            dragMode = DragMode::DepthOnly;
            dragStartNormDepth = paramDepth->getValue();
            beginGesture (paramDepth, gestureDepthOpen);
            setMouseCursor (juce::MouseCursor::UpDownResizeCursor);
        }
        else if (paramStretch != nullptr && paramDrag != nullptr)
        {
            dragMode = DragMode::XY;
            dragStartNormDrag = paramDrag->getValue();
            dragStartNormStretch = paramStretch->getValue();
            beginGesture (paramDrag, gestureDragOpen);
            beginGesture (paramStretch, gestureStretchOpen);
            setMouseCursor (juce::MouseCursor::DraggingHandCursor);
        }
        repaint();
    }

    void mouseDrag (const juce::MouseEvent& e) override
    {
        if (dragMode == DragMode::None)
            return;

        const float dx = e.position.x - dragStartPos.x;
        const float dy = e.position.y - dragStartPos.y;
        const float w = std::max (160.0f, static_cast<float> (getWidth()));
        const float h = std::max (160.0f, static_cast<float> (getHeight()));

        if (dragMode == DragMode::DepthOnly && paramDepth != nullptr)
        {
            const float nextDepth = std::clamp (dragStartNormDepth - dy / 170.0f, 0.0f, 1.0f);
            paramDepth->setValueNotifyingHost (nextDepth);
        }
        else if (dragMode == DragMode::XY && paramDrag != nullptr && paramStretch != nullptr)
        {
            const float nextDrag = std::clamp (dragStartNormDrag + dx / (w * 0.42f), 0.0f, 1.0f);
            const float nextStretch = std::clamp (dragStartNormStretch + dy / (h * 0.38f), 0.0f, 1.0f);
            paramDrag->setValueNotifyingHost (nextDrag);
            paramStretch->setValueNotifyingHost (nextStretch);
        }
    }

    void mouseUp (const juce::MouseEvent& e) override
    {
        if (dragMode != DragMode::None)
        {
            endActiveGestures();
            dragMode = DragMode::None;
            hoveringSphere = isPointNearSphere (e.position);
            setMouseCursor (hoveringSphere ? juce::MouseCursor::PointingHandCursor : juce::MouseCursor::NormalCursor);
            repaint();
        }
    }

    void mouseWheelMove (const juce::MouseEvent&, const juce::MouseWheelDetails& wheel) override
    {
        if (paramDepth == nullptr || std::abs (wheel.deltaY) < 1.0e-5f)
            return;

        const float cur = paramDepth->getValue();
        const float next = std::clamp (cur + wheel.deltaY * 0.25f, 0.0f, 1.0f);
        paramDepth->beginChangeGesture();
        paramDepth->setValueNotifyingHost (next);
        paramDepth->endChangeGesture();
    }

    void mouseDoubleClick (const juce::MouseEvent& e) override
    {
        if (e.position.y < 58.0f || paramStretch == nullptr || paramDrag == nullptr)
            return;

        endActiveGestures();
        dragMode = DragMode::None;
        beginGesture (paramStretch, gestureStretchOpen);
        beginGesture (paramDrag, gestureDragOpen);
        springActive = true;
    }

    void paint (juce::Graphics& g) override
    {
        const auto bounds = getLocalBounds().toFloat();
        const float w = bounds.getWidth();
        const float h = bounds.getHeight();
        const auto centre = bounds.getCentre();

        // Deep obsidian radial background
        {
            juce::ColourGradient bg (juce::Colour (0xff121725), centre.x, centre.y,
                                     ColoursPalette::bgDeep, bounds.getX(), bounds.getY(), true);
            g.setGradientFill (bg);
            g.fillRoundedRectangle (bounds, 8.0f);
        }

        // Subtle outer border
        g.setColour (ColoursPalette::panelBorder);
        g.drawRoundedRectangle (bounds.reduced (0.5f), 8.0f, 1.0f);

        if (w < 40.0f || h < 40.0f)
            return;

        // 1) Upper horizon: Inspiral chirp / LIGO .CSV strain ribbon
        drawHorizonChirpRibbon (g, bounds);

        // 2) 3D-projected perspective spacetime metric coordinate lattice (warped by sphere X/Y)
        drawSpacetimeLattice (g, bounds);

        // 3) Stiffness shockwave rings
        const float ringMaxR = std::min (w, h) * 0.42f;
        for (const auto& ring : shockRings)
        {
            if (! ring.active)
                continue;
            const float r = ring.radius * ringMaxR;
            g.setColour (ColoursPalette::stiffnessCyan.withAlpha (ring.alpha * 0.65f));
            g.drawEllipse (sphereScreenPos.x - r, sphereScreenPos.y - r * 0.72f, r * 2.0f, r * 1.44f, 1.6f);
            g.setColour (ColoursPalette::stiffnessGold.withAlpha (ring.alpha * 0.35f));
            g.drawEllipse (sphereScreenPos.x - r * 0.96f, sphereScreenPos.y - r * 0.69f, r * 1.92f, r * 1.38f, 1.0f);
        }

        // 4) Central quadrupole waveform ring & interactive 3D Gravity Sphere
        drawQuadrupoleAndGravitySphere (g, bounds);

        // 5) Memory reset snap flash
        if (resetFlash > 0.01f)
        {
            g.setColour (ColoursPalette::memoryEmerald.withAlpha (resetFlash * 0.22f));
            g.fillRoundedRectangle (bounds.reduced (2.0f), 7.0f);
        }

        // 6) Corner telemetry micro-HUD
        drawHudReadouts (g, bounds);
    }

private:
    enum class DragMode
    {
        None,
        XY,
        DepthOnly
    };

    struct ShockRing
    {
        float radius = 0.0f;
        float alpha = 0.0f;
        bool active = false;
    };

    static void beginGesture (juce::RangedAudioParameter* param, bool& flag)
    {
        if (param != nullptr && ! flag)
        {
            param->beginChangeGesture();
            flag = true;
        }
    }

    static void endGesture (juce::RangedAudioParameter* param, bool& flag)
    {
        if (param != nullptr && flag)
        {
            param->endChangeGesture();
            flag = false;
        }
    }

    void endActiveGestures() noexcept
    {
        endGesture (paramStretch, gestureStretchOpen);
        endGesture (paramDrag, gestureDragOpen);
        endGesture (paramDepth, gestureDepthOpen);
    }

    bool isPointNearSphere (juce::Point<float> pt) const noexcept
    {
        return pt.getDistanceFrom (sphereScreenPos) <= std::max (28.0f, sphereRadius * 1.75f);
    }

    void spawnShockRing (float strength) noexcept
    {
        for (auto& ring : shockRings)
        {
            if (! ring.active)
            {
                ring.radius = 0.14f;
                ring.alpha = std::min (1.0f, strength);
                ring.active = true;
                return;
            }
        }
    }

    void drawHorizonChirpRibbon (juce::Graphics& g, juce::Rectangle<float> bounds) const
    {
        const auto strip = juce::Rectangle<float> (bounds.getX() + 14.0f,
                                                   bounds.getY() + 12.0f,
                                                   bounds.getWidth() - 28.0f,
                                                   44.0f);

        g.setColour (juce::Colour (0x55090c14));
        g.fillRoundedRectangle (strip, 5.0f);
        g.setColour (juce::Colour (0xff1d2538));
        g.drawRoundedRectangle (strip, 5.0f, 1.0f);

        const float midY = strip.getCentreY();
        const float ampScale = strip.getHeight() * 0.40f;

        juce::Path trace;
        const size_t numPts = 128U;
        for (size_t i = 0U; i < numPts; ++i)
        {
            const float normX = static_cast<float> (i) / static_cast<float> (numPts - 1U);
            const float px = strip.getX() + 6.0f + normX * (strip.getWidth() - 12.0f);

            float sampleVal = 0.0f;
            if (hasLigo)
            {
                const size_t lIdx = (i * 255U) / (numPts - 1U);
                sampleVal = ligoPreview[lIdx];
            }
            else
            {
                const size_t wIdx = (writeIdx + i * 2U) & 255U;
                sampleVal = chirpWave[wIdx];
            }

            const float py = midY - sampleVal * ampScale;
            if (i == 0U)
                trace.startNewSubPath (px, py);
            else
                trace.lineTo (px, py);
        }

        const auto lineCol = hasLigo ? ColoursPalette::inspiralBlue : ColoursPalette::inspiralViolet;
        g.setColour (lineCol.withAlpha (0.28f));
        g.strokePath (trace, juce::PathStrokeType (3.5f));
        g.setColour (lineCol.withAlpha (0.90f));
        g.strokePath (trace, juce::PathStrokeType (1.4f));

        const float playX = strip.getX() + 6.0f + std::clamp (visInspiralPhase, 0.0f, 1.0f) * (strip.getWidth() - 12.0f);
        g.setColour (ColoursPalette::stiffnessGold.withAlpha (0.35f));
        g.drawVerticalLine (static_cast<int> (playX), strip.getY() + 3.0f, strip.getBottom() - 3.0f);
        g.setColour (ColoursPalette::stiffnessGold);
        g.fillEllipse (playX - 3.5f, midY - 3.5f, 7.0f, 7.0f);
    }

    void drawSpacetimeLattice (juce::Graphics& g, juce::Rectangle<float> bounds)
    {
        const float w = bounds.getWidth();
        const float h = bounds.getHeight();
        const float cx = bounds.getCentreX();
        const float cy = bounds.getCentreY() + 18.0f;

        const float scaleX = w * 0.44f;
        const float scaleY = h * 0.36f;
        const float tilt = 0.62f;
        const float camDist = 2.65f;

        const float focalU = visParamDrag * 0.42f;
        const float focalV = visParamStretch * 0.42f;
        const float activeStretch = std::max (visParamStretch, visStretchTelemetry);
        const float wellPull = 0.18f + visWell * 0.85f + activeStretch * 1.15f + visParamDepth * 0.35f;
        const float dragTwist = (visDrag * 0.65f + visParamDrag * 0.75f) * 1.15f;
        const float stiffLevel = std::clamp (visStiffAlpha, 0.0f, 1.0f);
        const float memScar = std::clamp (visMemAvg, 0.0f, 1.0f);
        const float memAsym = visMemL - visMemR;

        // Compute displaced 3D grid vertices projected to 2D
        for (int row = 0; row < kGridN; ++row)
        {
            const float v = (static_cast<float> (row) / static_cast<float> (kGridN - 1)) * 2.0f - 1.0f;
            for (int col = 0; col < kGridN; ++col)
            {
                const float u = (static_cast<float> (col) / static_cast<float> (kGridN - 1)) * 2.0f - 1.0f;
                const float du = u - focalU;
                const float dv = v - focalV;
                const float rFocal = std::sqrt (du * du + dv * dv);
                const float theta = std::atan2 (dv, du);

                // Dilation Kerr frame-dragging azimuthal twist around the Gravity Sphere
                const float twistAngle = dragTwist * std::exp (-rFocal * 1.65f);
                const float cosT = std::cos (twistAngle);
                const float sinT = std::sin (twistAngle);
                float gx = focalU + (du * cosT - dv * sinT);
                float gy = focalV + (du * sinT + dv * cosT);

                // Gravitational well depression centered on the sphere
                float gz = -wellPull * std::exp (-rFocal * rFocal * 2.2f);

                // Live audio waveform ripple propagating radially outward
                const size_t waveIdx = (writeIdx - static_cast<size_t> (rFocal * 90.0f) + 256U) & 255U;
                const float stereoPick = (du < 0.0f) ? waveL[waveIdx] : waveR[waveIdx];
                const float ripple = stereoPick * (0.14f + 0.18f * visRms) * std::exp (-rFocal * 0.45f);
                gz += ripple;

                // Inspiral quadrupole metric ripple (cos 2*theta)
                gz += 0.09f * visInspiralAmp * visInspiralStrain * std::cos (2.0f * theta - animTime * 2.4f) * std::exp (-rFocal * 0.7f);

                // Stiffness crystallization: faceted angular tension & high-frequency ridges on peaks
                if (stiffLevel > 0.01f)
                {
                    const float facet = std::abs (std::sin (gx * 6.0f) * std::cos (gy * 6.0f));
                    gz += stiffLevel * 0.18f * (facet - 0.35f) * (0.5f + 0.5f * visStiffShock);
                    gx += stiffLevel * 0.03f * std::sin (gy * 8.0f);
                }

                // Memory Scar: persistent geometric trough & asymmetry etched along diagonal horizon
                if (memScar > 0.005f)
                {
                    const float diagDist = std::abs (gx - 0.65f * gy);
                    const float scarRidge = std::exp (-diagDist * 5.2f) * std::sin (rFocal * 4.5f + memAsym * 6.0f);
                    gz -= memScar * 0.28f * std::exp (-diagDist * 4.0f) + memScar * 0.09f * scarRidge;
                    gy += memScar * 0.06f * memAsym * std::exp (-rFocal * 0.8f);
                }

                const float yRot = gy * tilt - gz * (1.0f - tilt);
                const float zRot = gy * (1.0f - tilt) + gz * tilt;
                const float persp = camDist / std::max (0.65f, camDist + zRot * 0.65f);

                const size_t idx = static_cast<size_t> (row * kGridN + col);
                projectedPts[idx] = { cx + gx * scaleX * persp, cy + yRot * scaleY * persp };
                vertexDepths[idx] = gz;
            }
        }

        // Compute 3D projected screen position of the Gravity Sphere at the focal throat
        {
            const float sphereZ = -wellPull * 0.55f;
            const float yRot = focalV * tilt - sphereZ * (1.0f - tilt);
            const float zRot = focalV * (1.0f - tilt) + sphereZ * tilt;
            const float persp = camDist / std::max (0.65f, camDist + zRot * 0.65f);
            sphereScreenPos = { cx + focalU * scaleX * persp, cy + yRot * scaleY * persp };
            sphereRadius = std::clamp (std::min (w, h) * (0.068f + 0.015f * visParamDepth) * persp, 18.0f, 44.0f);
        }

        // Base grid hue transitions toward warm amber/crimson as Dilation redshift/stretch engages
        const float dilationHueBlend = std::clamp (visWell * 0.9f + activeStretch * 0.95f + std::abs (visParamDrag) * 0.35f, 0.0f, 1.0f);
        const auto calmCol = juce::Colour (0xff2c3d5e);
        const auto dilationCol = ColoursPalette::dilationAmber.interpolatedWith (ColoursPalette::dilationRed,
                                                                                  std::clamp (visWell * 0.6f + activeStretch * 0.7f, 0.0f, 1.0f));
        auto gridBaseCol = calmCol.interpolatedWith (dilationCol, dilationHueBlend);

        if (stiffLevel > 0.02f)
        {
            const auto stiffCol = ColoursPalette::stiffnessCyan.interpolatedWith (ColoursPalette::stiffnessGold,
                                                                                   std::clamp (visStiffShock, 0.0f, 1.0f));
            gridBaseCol = gridBaseCol.interpolatedWith (stiffCol, stiffLevel * 0.75f);
        }

        // Draw perspective lattice lines
        for (int row = 0; row < kGridN; ++row)
        {
            const float edgeFadeRow = 1.0f - 0.55f * std::abs ((static_cast<float> (row) / static_cast<float> (kGridN - 1)) * 2.0f - 1.0f);
            for (int col = 0; col < kGridN; ++col)
            {
                const size_t i0 = static_cast<size_t> (row * kGridN + col);
                const float edgeFadeCol = 1.0f - 0.55f * std::abs ((static_cast<float> (col) / static_cast<float> (kGridN - 1)) * 2.0f - 1.0f);
                const float lineAlpha = std::clamp (0.28f + 0.45f * edgeFadeRow * edgeFadeCol, 0.12f, 0.88f);

                if (col + 1 < kGridN)
                {
                    const size_t iRight = static_cast<size_t> (row * kGridN + col + 1);
                    const float localStretch = std::abs (vertexDepths[i0] - vertexDepths[iRight]);
                    const auto segCol = gridBaseCol.brighter (std::min (0.9f, localStretch * 2.8f)).withAlpha (lineAlpha);
                    g.setColour (segCol);
                    g.drawLine (projectedPts[i0].x, projectedPts[i0].y, projectedPts[iRight].x, projectedPts[iRight].y,
                                1.0f + std::min (1.2f, localStretch * 3.0f));
                }

                if (row + 1 < kGridN)
                {
                    const size_t iDown = static_cast<size_t> ((row + 1) * kGridN + col);
                    const float localStretch = std::abs (vertexDepths[i0] - vertexDepths[iDown]);
                    const auto segCol = gridBaseCol.brighter (std::min (0.9f, localStretch * 2.8f)).withAlpha (lineAlpha);
                    g.setColour (segCol);
                    g.drawLine (projectedPts[i0].x, projectedPts[i0].y, projectedPts[iDown].x, projectedPts[iDown].y,
                                1.0f + std::min (1.2f, localStretch * 3.0f));
                }

                if (memScar > 0.015f && std::abs (row - col) <= 1)
                {
                    const float scarAlpha = std::clamp (memScar * 0.9f, 0.0f, 0.85f);
                    if (row + 1 < kGridN && col + 1 < kGridN)
                    {
                        const size_t iDiag = static_cast<size_t> ((row + 1) * kGridN + col + 1);
                        g.setColour (ColoursPalette::memoryEmerald.withAlpha (scarAlpha * 0.65f));
                        g.drawLine (projectedPts[i0].x, projectedPts[i0].y, projectedPts[iDiag].x, projectedPts[iDiag].y, 2.0f);
                    }
                    g.setColour (ColoursPalette::memoryEmerald.withAlpha (scarAlpha));
                    g.fillEllipse (projectedPts[i0].x - 2.0f, projectedPts[i0].y - 2.0f, 4.0f, 4.0f);
                }

                if (stiffLevel > 0.14f && ((row + col) % 2 == 0) && std::abs (vertexDepths[i0]) > 0.06f)
                {
                    const float facetSize = 2.0f + stiffLevel * 3.8f;
                    const auto& pt = projectedPts[i0];
                    juce::Path diamond;
                    diamond.startNewSubPath (pt.x, pt.y - facetSize);
                    diamond.lineTo (pt.x + facetSize, pt.y);
                    diamond.lineTo (pt.x, pt.y + facetSize);
                    diamond.lineTo (pt.x - facetSize, pt.y);
                    diamond.closeSubPath();
                    g.setColour (ColoursPalette::stiffnessCyan.withAlpha (stiffLevel * 0.7f));
                    g.fillPath (diamond);
                }
            }
        }
    }

    void drawQuadrupoleAndGravitySphere (juce::Graphics& g, juce::Rectangle<float> bounds) const
    {
        const float cx = sphereScreenPos.x;
        const float cy = sphereScreenPos.y;
        const float baseR = std::min (bounds.getWidth(), bounds.getHeight()) * 0.16f;

        // 1) Quadrupole audio-reactive waveform rings orbiting the sphere
        juce::Path ringL;
        juce::Path ringR;
        constexpr int kRingPts = 128;
        for (int i = 0; i <= kRingPts; ++i)
        {
            const float norm = static_cast<float> (i % kRingPts) / static_cast<float> (kRingPts);
            const float angle = norm * 6.283185307f;
            const size_t wIdx = (writeIdx + static_cast<size_t> (i * 2)) & 255U;

            const float quad = 0.22f * visInspiralAmp * visInspiralStrain * std::cos (2.0f * angle + visDrag * 1.8f);
            const float rL = baseR * (1.0f + 0.34f * waveL[wIdx] + quad);
            const float rR = baseR * (1.0f + 0.34f * waveR[wIdx] - quad);

            const float xL = cx + std::cos (angle) * rL;
            const float yL = cy + std::sin (angle) * rL * 0.76f;
            const float xR = cx + std::cos (angle) * rR;
            const float yR = cy + std::sin (angle) * rR * 0.76f;

            if (i == 0)
            {
                ringL.startNewSubPath (xL, yL);
                ringR.startNewSubPath (xR, yR);
            }
            else
            {
                ringL.lineTo (xL, yL);
                ringR.lineTo (xR, yR);
            }
        }
        ringL.closeSubPath();
        ringR.closeSubPath();

        const auto leftCol = ColoursPalette::stiffnessCyan.interpolatedWith (ColoursPalette::dilationAmber, visWell * 0.75f);
        const auto rightCol = ColoursPalette::inspiralViolet.interpolatedWith (ColoursPalette::dilationRed, visWell * 0.75f);

        g.setColour (leftCol.withAlpha (0.28f));
        g.strokePath (ringL, juce::PathStrokeType (5.0f));
        g.setColour (leftCol.withAlpha (0.90f));
        g.strokePath (ringL, juce::PathStrokeType (1.8f));

        g.setColour (rightCol.withAlpha (0.24f));
        g.strokePath (ringR, juce::PathStrokeType (4.5f));
        g.setColour (rightCol.withAlpha (0.82f));
        g.strokePath (ringR, juce::PathStrokeType (1.4f));

        // 2) Outer gravitational lensing corona around sphere
        const float haloR = sphereRadius * (2.15f + 0.45f * visParamDepth + (isFrozen ? 0.35f : 0.0f));
        const auto coronaCol = isFrozen ? ColoursPalette::stiffnessGold
                                        : ColoursPalette::dilationAmber.interpolatedWith (ColoursPalette::dilationRed, visParamDepth);
        juce::ColourGradient corona (coronaCol.withAlpha (isFrozen ? 0.42f : (0.18f + 0.22f * visParamDepth)),
                                     cx, cy,
                                     juce::Colour (0x00000000), cx + haloR, cy, true);
        g.setGradientFill (corona);
        g.fillEllipse (cx - haloR, cy - haloR, haloR * 2.0f, haloR * 2.0f);

        // 3) Event Horizon Freeze glowing accretion disk
        if (isFrozen || visParamStretch > 0.15f)
        {
            const float diskAlpha = isFrozen ? 0.92f : std::clamp (visParamStretch * 0.65f, 0.0f, 0.65f);
            const float diskRx = sphereRadius * (isFrozen ? 2.15f : (1.45f + 0.5f * visParamStretch));
            const float diskRy = sphereRadius * 0.52f;
            const float tiltAngle = visParamDrag * 0.45f + std::sin (animTime * 0.9f) * 0.04f;

            juce::Path accretion;
            accretion.addEllipse (-diskRx, -diskRy, diskRx * 2.0f, diskRy * 2.0f);
            accretion.applyTransform (juce::AffineTransform::rotation (tiltAngle).translated (cx, cy));

            g.setColour (ColoursPalette::stiffnessGold.withAlpha (diskAlpha * 0.30f));
            g.strokePath (accretion, juce::PathStrokeType (7.0f));
            g.setColour ((isFrozen ? juce::Colour (0xfffff2c6) : ColoursPalette::dilationAmber).withAlpha (diskAlpha));
            g.strokePath (accretion, juce::PathStrokeType (isFrozen ? 2.2f : 1.4f));
        }

        // 4) 3D Obsidian & Gold Gravity Sphere body
        const auto sphereBox = juce::Rectangle<float> (sphereRadius * 2.0f, sphereRadius * 2.0f).withCentre (sphereScreenPos);
        const float specX = cx - sphereRadius * 0.36f;
        const float specY = cy - sphereRadius * 0.36f;
        juce::ColourGradient orbGrad (juce::Colour (0xff3a4258), specX, specY,
                                      juce::Colour (0xff040509), cx + sphereRadius * 0.65f, cy + sphereRadius * 0.65f, true);
        g.setGradientFill (orbGrad);
        g.fillEllipse (sphereBox);

        // Specular glint + gold Fresnel rim
        const float rimAlpha = (dragMode != DragMode::None || hoveringSphere) ? 0.95f : (0.60f + 0.35f * visParamStretch);
        g.setColour (ColoursPalette::stiffnessGold.withAlpha (rimAlpha));
        g.drawEllipse (sphereBox, (dragMode != DragMode::None) ? 2.4f : 1.6f);

        g.setColour (juce::Colour (0x88ffffff));
        g.fillEllipse (specX - sphereRadius * 0.14f, specY - sphereRadius * 0.12f,
                       sphereRadius * 0.28f, sphereRadius * 0.18f);

        // Subtle interactive reticle ring when hovered or dragged
        if (hoveringSphere || dragMode != DragMode::None)
        {
            const float retR = sphereRadius + 6.0f;
            g.setColour (ColoursPalette::stiffnessGold.withAlpha (0.48f));
            g.drawEllipse (cx - retR, cy - retR, retR * 2.0f, retR * 2.0f, 1.0f);
        }
    }

    void drawHudReadouts (juce::Graphics& g, juce::Rectangle<float> bounds) const
    {
        g.setFont (juce::Font (juce::FontOptions (10.5f, juce::Font::bold)));

        const float padX = bounds.getX() + 14.0f;
        const float topLabelY = bounds.getY() + 62.0f;
        const float bottomLabelY = bounds.getBottom() - 22.0f;

        g.setColour (ColoursPalette::stiffnessCyan.withAlpha (0.75f));
        g.drawText ("STIFF " + juce::String (static_cast<int> (std::round (visStiffAlpha * 100.0f))) + "%",
                    juce::Rectangle<float> (padX, topLabelY, 120.0f, 16.0f),
                    juce::Justification::centredLeft);

        juce::String stretchReadout;
        if (isFrozen)
            stretchReadout = "EVENT HORIZON FREEZE";
        else if (visParamStretch > 0.01f)
        {
            const float factor = std::pow (8.0f, std::clamp (visParamStretch / 0.85f, 0.0f, 1.0f));
            stretchReadout = "STRETCH " + juce::String (factor, 1) + "x  DRAG " + juce::String (visParamDrag, 2);
        }
        else
        {
            stretchReadout = "REDSHIFT " + juce::String (visWell, 2) + "  DRAG " + juce::String (visParamDrag, 2);
        }

        g.setColour (isFrozen ? ColoursPalette::stiffnessGold : ColoursPalette::dilationAmber.withAlpha (0.85f));
        g.drawText (stretchReadout,
                    juce::Rectangle<float> (bounds.getRight() - 210.0f, topLabelY, 196.0f, 16.0f),
                    juce::Justification::centredRight);

        g.setColour (ColoursPalette::memoryEmerald.withAlpha (0.85f));
        g.drawText ("MEMORY SCAR " + juce::String (static_cast<int> (std::round (visMemAvg * 100.0f))) + "%",
                    juce::Rectangle<float> (padX, bottomLabelY, 145.0f, 16.0f),
                    juce::Justification::centredLeft);

        juce::String modeTag = hasLigo ? "LIGO" : "INSPIRAL";
        if (hasSidechain)
            modeTag += " | SC";
        if (isOffline)
            modeTag += " | OFFLINE";
        modeTag += "  [DRAG SPHERE / SCROLL DEPTH / 2x-CLICK RESET]";

        g.setColour (hasLigo ? ColoursPalette::inspiralBlue : ColoursPalette::textMuted.withAlpha (0.85f));
        g.drawText (modeTag,
                    juce::Rectangle<float> (padX + 140.0f, bottomLabelY, bounds.getWidth() - 168.0f, 16.0f),
                    juce::Justification::centredRight);
    }

    static constexpr int kGridN = 19;
    std::array<float, 256> waveL {};
    std::array<float, 256> waveR {};
    std::array<float, 256> chirpWave {};
    std::array<float, 256> ligoPreview {};
    size_t writeIdx = 0U;

    std::array<juce::Point<float>, kGridN * kGridN> projectedPts {};
    std::array<float, kGridN * kGridN> vertexDepths {};
    std::array<ShockRing, 6> shockRings {};
    int shockCooldown = 0;

    juce::RangedAudioParameter* paramStretch { nullptr };
    juce::RangedAudioParameter* paramDrag { nullptr };
    juce::RangedAudioParameter* paramDepth { nullptr };

    juce::Point<float> sphereScreenPos { 200.0f, 200.0f };
    float sphereRadius = 26.0f;
    DragMode dragMode = DragMode::None;
    juce::Point<float> dragStartPos {};
    float dragStartNormDrag = 0.5f;
    float dragStartNormStretch = 0.0f;
    float dragStartNormDepth = 0.3f;
    bool gestureStretchOpen = false;
    bool gestureDragOpen = false;
    bool gestureDepthOpen = false;
    bool hoveringSphere = false;
    bool springActive = false;

    float visParamStretch = 0.0f;
    float visParamDrag = 0.25f;
    float visParamDepth = 0.30f;

    float visRms = 0.0f;
    float visStereoDiff = 0.0f;
    float visWell = 0.0f;
    float visDrag = 0.0f;
    float visStretchTelemetry = 0.0f;
    float visStiffAlpha = 0.0f;
    float visStiffShock = 0.0f;
    float visInspiralPhase = 0.0f;
    float visInspiralPitch = 0.0f;
    float visInspiralAmp = 0.0f;
    float visInspiralStrain = 0.0f;
    float visMemL = 0.0f;
    float visMemR = 0.0f;
    float visMemAvg = 0.0f;
    float resetFlash = 0.0f;
    float animTime = 0.0f;
    uint32_t lastResetPulseCount = 0U;

    bool isFrozen = false;
    bool hasLigo = false;
    bool hasSidechain = false;
    bool isOffline = false;
};

} // namespace gravity::ui
