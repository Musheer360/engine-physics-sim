#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include "engine_physics.h"
#include "mat_modes.h"

namespace gt3 {

// ============================================================================
// Refined Low-Key Architectural Silhouette Engine Visualizer
// - Authentic End-On Sculpted Crankshaft Webs (CYL ZOOM)
// - True Orthographic Longitudinal Crankshaft Journals & Cheeks (FULL ENGINE)
// - Solid Sculpted Forged H-Beam Connecting Rods (Zero Chopstick Slits / Targets)
// - 100% Solid Straight Mitered Intake, Exhaust & Charge Pipes (Zero Curves)
// 100% Procedurally Computed — Zero static images, meshes, or textures!
// ============================================================================
template <typename R>
class EngineVisualizer {
public:
    static constexpr Color4 COL_BG         = { 0.055f, 0.063f, 0.071f, 1.0f }; // #0E1012 deep velvet charcoal
    static constexpr Color4 COL_CAVITY     = { 0.039f, 0.045f, 0.053f, 1.0f }; // deep recessed sump / cam box
    static constexpr Color4 COL_BLOCK      = { 0.145f, 0.165f, 0.196f, 1.0f }; // architectural matte block section
    static constexpr Color4 COL_HEAD       = { 0.175f, 0.198f, 0.235f, 1.0f }; // cylinder head matte silhouette
    static constexpr Color4 COL_OUTLINE    = { 0.270f, 0.305f, 0.360f, 1.0f }; // crisp drafting contour
    static constexpr Color4 COL_BORE       = { 0.086f, 0.098f, 0.116f, 1.0f }; // deep matte cylinder bore
    static constexpr Color4 COL_PISTON     = { 0.925f, 0.937f, 0.957f, 1.0f }; // crisp off-white piston silhouette
    static constexpr Color4 COL_ROD_A      = { 0.790f, 0.820f, 0.860f, 1.0f }; // bank 1 matte silver conrod
    static constexpr Color4 COL_ROD_B      = { 0.695f, 0.730f, 0.775f, 1.0f }; // bank 2 subtle darker step
    static constexpr Color4 COL_CRANK_CW   = { 0.440f, 0.478f, 0.532f, 1.0f }; // forged counterweight matte steel
    static constexpr Color4 COL_CRANK_MAIN = { 0.600f, 0.640f, 0.700f, 1.0f }; // main journal machined matte
    static constexpr Color4 COL_INTAKE     = { 0.467f, 0.808f, 0.878f, 1.0f }; // #77CEE0 intake ice-cyan
    static constexpr Color4 COL_EXHAUST    = { 0.992f, 0.741f, 0.180f, 1.0f }; // #FDBD2E exhaust amber-gold
    static constexpr Color4 COL_COOLANT    = { 0.220f, 0.540f, 0.640f, 0.52f };

    static inline Color4 thermalMetalTint(const TelemetrySnapshot& snap, Color4 base) noexcept {
        double thresh = snap.health.air ? 162.0 : 106.0;
        float heat = std::clamp(static_cast<float>((snap.health.headC - thresh) / 48.0), 0.0f, 1.0f);
        if (snap.health.failure == MechanicalHealth::Failure::Seized) heat = 1.0f;
        if (heat <= 0.001f) return base;
        float k = 0.58f * heat;
        return {
            std::min(1.0f, base.r + (0.96f - base.r) * k),
            base.g + (0.24f - base.g) * k,
            base.b + (0.10f - base.b) * k,
            base.a
        };
    }

    static void drawClutchThermalCue(R& r, float cx, float cy, float halfW, float halfH, const TelemetrySnapshot& snap) {
        const auto& h = snap.health;
        if (!h.burned && h.clutchC <= 215.0) return;
        float heat = h.burned ? 1.0f : std::clamp(static_cast<float>((h.clutchC - 215.0) / 180.0), 0.0f, 1.0f);
        r.addRect(cx - halfW - 14.0f, cy - halfH - 12.0f, (halfW + 14.0f) * 2.0f, (halfH + 12.0f) * 2.0f,
                  { 1.0f, 0.28f - 0.16f * heat, 0.08f, 0.35f + 0.42f * heat }, MatMode::SOFT_BLOOM);
        r.addRectOutline(cx - halfW - 2.0f, cy - halfH - 2.0f, (halfW + 2.0f) * 2.0f, (halfH + 2.0f) * 2.0f,
                         2.0f, { 1.0f, 0.32f, 0.14f, 0.95f });
        char cLbl[32];
        if (h.burned) std::snprintf(cLbl, sizeof(cLbl), "CLUTCH BURNED %.0fC", h.clutchC);
        else          std::snprintf(cLbl, sizeof(cLbl), "CLUTCH HOT %.0fC", h.clutchC);
        float bw = static_cast<float>(std::strlen(cLbl)) * 6.0f + 12.0f;
        r.addRect(cx - bw * 0.5f, cy - halfH - 18.0f, bw, 14.0f, { 0.18f, 0.05f, 0.04f, 0.92f });
        r.addRectOutline(cx - bw * 0.5f, cy - halfH - 18.0f, bw, 14.0f, 1.0f, { 1.0f, 0.34f, 0.16f, 0.95f });
        r.addTextCentered(cx, cy - halfH - 16.0f, cLbl, 0.72f, { 1.0f, 0.52f, 0.26f, 1.0f });
    }

    static void drawBrokenRodSegment(R& r, float x0, float y0, float x1, float y1, float thick) {
        float mx = 0.5f * (x0 + x1), my = 0.5f * (y0 + y1);
        float dx = x1 - x0, dy = y1 - y0;
        float len = std::max(1.0f, std::sqrt(dx * dx + dy * dy));
        float ux = dx / len, uy = dy / len;
        float gap = std::min(12.0f, len * 0.18f);
        float bx0 = mx - ux * gap, by0 = my - uy * gap;
        float bx1 = mx + ux * gap + (-uy) * 5.0f, by1 = my + uy * gap + ux * 5.0f;
        r.addLine(x0, y0, bx0, by0, thick * 1.4f, { 0.88f, 0.30f, 0.22f, 1.0f });
        r.addLine(bx1, by1, x1, y1, thick * 1.4f, { 0.88f, 0.30f, 0.22f, 1.0f });
        r.addLine(mx - 10.0f, my - 10.0f, mx + 10.0f, my + 10.0f, 2.8f, { 1.0f, 0.20f, 0.16f, 1.0f });
        r.addLine(mx + 10.0f, my - 10.0f, mx - 10.0f, my + 10.0f, 2.8f, { 1.0f, 0.20f, 0.16f, 1.0f });
    }

    static void drawCutawayFaultOverlay(R& r, UiRect stage, float fx, float fy, const TelemetrySnapshot& snap) {
        const auto& h = snap.health;
        using Failure = MechanicalHealth::Failure;
        if (!h.locked()) return;
        const char* title = "ENGINE LOCKED";
        if (h.failure == Failure::Rod)         title = "CONROD / VALVE IMPACT - LOCKED";
        else if (h.failure == Failure::Timing) title = "TIMING DRIVE FAILURE - LOCKED";
        else if (h.failure == Failure::Seized) title = "THERMAL PISTON SEIZURE - LOCKED";
        else if (h.failure == Failure::Piston) title = "PISTON DETONATION FAILURE - LOCKED";

        r.addRect(fx - 36.0f, fy - 36.0f, 72.0f, 72.0f, { 1.0f, 0.16f, 0.12f, 0.38f }, MatMode::SOFT_BLOOM);
        r.addLine(fx - 16.0f, fy - 16.0f, fx + 16.0f, fy + 16.0f, 3.6f, { 1.0f, 0.22f, 0.18f, 1.0f });
        r.addLine(fx + 16.0f, fy - 16.0f, fx - 16.0f, fy + 16.0f, 3.6f, { 1.0f, 0.22f, 0.18f, 1.0f });
        r.addCircle(fx, fy, 20.0f, { 1.0f, 0.22f, 0.18f, 0.20f }, 24);

        float bw = std::min(stage.w - 32.0f, static_cast<float>(std::strlen(title)) * 7.4f + 26.0f);
        float bx = stage.x + (stage.w - bw) * 0.5f;
        float by = stage.y + 24.0f;
        r.addRect(bx, by, bw, 24.0f, { 0.24f, 0.05f, 0.05f, 0.94f });
        r.addRectOutline(bx, by, bw, 24.0f, 1.8f, { 1.0f, 0.24f, 0.18f, 1.0f });
        r.addTextCentered(bx + bw * 0.5f, by + 6.0f, title, 0.92f, { 1.0f, 0.86f, 0.82f, 1.0f });
    }

    static inline Color4 tintDepth(Color4 c, float k) noexcept {
        k = std::clamp(k, 0.2f, 1.15f);
        if (k <= 1.0f) {
            return {
                c.r * k + COL_BG.r * (1.0f - k),
                c.g * k + COL_BG.g * (1.0f - k),
                c.b * k + COL_BG.b * (1.0f - k),
                c.a
            };
        }
        float b = k - 1.0f;
        return {
            std::min(1.0f, c.r + (1.0f - c.r) * b),
            std::min(1.0f, c.g + (1.0f - c.g) * b),
            std::min(1.0f, c.b + (1.0f - c.b) * b),
            c.a
        };
    }

    static void drawQuad4(R& r,
                          float x0, float y0, float u0, float v0,
                          float x1, float y1, float u1, float v1,
                          float x2, float y2, float u2, float v2,
                          float x3, float y3, float u3, float v3,
                          Color4 c, float mode = MatMode::UI_FLAT, float aux = 0.0f) {
        typename R::VertexGeom a{ x0, y0, u0, v0, c.r, c.g, c.b, c.a, mode, aux };
        typename R::VertexGeom b{ x1, y1, u1, v1, c.r, c.g, c.b, c.a, mode, aux };
        typename R::VertexGeom d{ x2, y2, u2, v2, c.r, c.g, c.b, c.a, mode, aux };
        typename R::VertexGeom e{ x3, y3, u3, v3, c.r, c.g, c.b, c.a, mode, aux };
        r.pushTri(a, b, d);
        r.pushTri(a, d, e);
    }

    static void drawTaperedBeam(R& r, float x0, float y0, float w0, float x1, float y1, float w1,
                                Color4 c, float mode = MatMode::UI_FLAT, float aux = 0.0f) {
        float dx = x1 - x0, dy = y1 - y0;
        float len = std::sqrt(dx * dx + dy * dy);
        if (len < 1e-3f) return;
        float nx = -dy / len, ny = dx / len;
        drawQuad4(r,
                  x0 + nx * w0, y0 + ny * w0, 0.0f, 0.0f,
                  x1 + nx * w1, y1 + ny * w1, 1.0f, 0.0f,
                  x1 - nx * w1, y1 - ny * w1, 1.0f, 1.0f,
                  x0 - nx * w0, y0 - ny * w0, 0.0f, 1.0f,
                  c, mode, aux);
    }

    // Solid Straight Architectural Pipe Segment (crisp matte walls + clean solid wave core — ZERO curves!)
    static void drawSolidStraightPipe(R& r, float x0, float y0, float x1, float y1,
                                      float thick, Color4 waveCol, float wallTempK = 300.0f) {
        r.addLine(x0, y0, x1, y1, thick, waveCol, MatMode::PIPE_TIG_GLOW, wallTempK);
    }

    // Solid 90-degree / Mitered Straight Pipe Joint Cap (fills corner cleanly with zero gap!)
    static void drawPipeJoint(R& r, float x, float y, float thick, Color4 waveCol, float wallTempK = 300.0f) {
        float heat = std::clamp((wallTempK - 700.0f) / 520.0f, 0.0f, 1.0f);
        Color4 wall{
            std::min(1.0f, 0.24f + heat * heat * 0.72f),
            std::min(1.0f, 0.28f + heat * heat * 0.24f),
            std::min(1.0f, 0.34f * (1.0f - heat * 0.5f)),
            1.0f
        };
        r.addCircle(x, y, thick * 0.50f, wall, 16);
        r.addCircle(x, y, thick * 0.34f, waveCol, 14);
    }

    static void drawBolt(R& r, float cx, float cy, float rad) {
        r.addCircle(cx, cy, rad * 1.35f, COL_BG, 10);
        r.addCircle(cx, cy, rad, { 0.44f, 0.48f, 0.55f, 1.0f }, 6);
        r.addCircle(cx, cy, rad * 0.42f, COL_BG, 6);
    }

    // Minimalist Low-Key Billet Cam Timing Sprocket Silhouette
    static void drawCamGear(R& r, float cx, float cy, float rad, float angRad, Color4 accentCol) {
        r.addCircle(cx, cy, rad * 1.15f, COL_BG, 28);
        constexpr int TEETH = 24;
        for (int t = 0; t < TEETH; ++t) {
            float a = angRad + t * static_cast<float>(TWO_PI / TEETH);
            r.addLine(cx + std::cos(a) * (rad * 0.90f), cy + std::sin(a) * (rad * 0.90f),
                      cx + std::cos(a) * (rad * 1.08f), cy + std::sin(a) * (rad * 1.08f),
                      std::max(1.8f, rad * 0.13f), { 0.56f, 0.60f, 0.67f, 1.0f });
        }
        r.addCircle(cx, cy, rad * 0.96f, { 0.46f, 0.50f, 0.57f, 1.0f }, 28);
        r.addCircle(cx, cy, rad * 0.78f, COL_BG, 24);
        for (int s = 0; s < 5; ++s) {
            float a = angRad + s * static_cast<float>(TWO_PI / 5.0);
            drawTaperedBeam(r, cx + std::cos(a) * rad * 0.24f, cy + std::sin(a) * rad * 0.24f, rad * 0.14f,
                            cx + std::cos(a) * rad * 0.80f, cy + std::sin(a) * rad * 0.80f, rad * 0.10f, accentCol);
        }
        r.addCircle(cx, cy, rad * 0.30f, accentCol, 16);
        r.addCircle(cx, cy, rad * 0.13f, COL_BG, 12);
    }

    static void drawFlywheelEdge(R& r, float cx, float cy, float halfW, float thick, float crankRad) {
        r.addRect(cx - halfW, cy - thick * 0.5f, halfW * 2.0f, thick, COL_CRANK_CW);
        int nTeeth = 14;
        float phase = std::fmod(std::abs(crankRad) * 6.0f, 1.0f);
        for (int i = 0; i < nTeeth; ++i) {
            float tx = (cx - halfW + 4.0f) + ((i + phase) / nTeeth) * (halfW * 2.0f - 8.0f);
            r.addLine(tx, cy - thick * 0.65f, tx, cy + thick * 0.65f, 2.0f, COL_CRANK_MAIN);
        }
    }

    // ========================================================================
    // 1. AUTHENTIC END-ON SCULPTED CRANKSHAFT WEB SILHOUETTE (For CYL ZOOM!)
    //    Single smooth rounded teardrop counterweight blending seamlessly into
    //    the rounded crankpin boss — ZERO sharp pie wedges or ugly seams!
    // ========================================================================
    static void drawEndOnCrankWeb(R& r, float cx, float cy, float crankR, float angRad, float depthTint = 1.0f) {
        Color4 webCol = tintDepth(COL_CRANK_CW, depthTint);
        Color4 webIn  = tintDepth({ 0.35f, 0.385f, 0.435f, 1.0f }, depthTint);

        float dirX = std::cos(angRad), dirY = std::sin(angRad);
        float perpX = -dirY, perpY = dirX;

        // 1. Counterweight circular lobe centered offset toward counterweight side (opposite crankpin!)
        float cwCx = cx - dirX * (crankR * 0.30f);
        float cwCy = cy - dirY * (crankR * 0.30f);
        float cwR  = crankR * 1.12f;

        // 2. Rounded crankpin boss centered at exact crankpin position
        float pinX = cx + dirX * crankR;
        float pinY = cy + dirY * crankR;
        float bossR = crankR * 0.44f;

        // Subtle #0E1012 knockout halo for clean layer separation when two Boxer throws overlap!
        r.addCircle(cwCx, cwCy, cwR + 2.0f, COL_BG, 36);
        r.addCircle(pinX, pinY, bossR + 2.0f, COL_BG, 24);
        drawTaperedBeam(r, cwCx, cwCy, cwR * 0.88f + 2.0f, pinX, pinY, bossR + 2.0f, COL_BG);

        // Unified solid matte sculpted crankshaft web body (counterweight lobe + smooth cheek taper + pin boss)
        r.addCircle(cwCx, cwCy, cwR, webCol, 36);
        drawTaperedBeam(r, cwCx, cwCy, cwR * 0.86f, pinX, pinY, bossR, webCol);
        r.addCircle(pinX, pinY, bossR, webCol, 24);

        // Subtle recessed forged web pocket on the counterweight cheek + 2 authentic balance-drilling holes
        r.addCircle(cwCx - dirX * (crankR * 0.14f), cwCy - dirY * (crankR * 0.14f), cwR * 0.72f, webIn, 28);
        r.addCircle(cwCx - dirX * (crankR * 0.46f) + perpX * (crankR * 0.42f),
                    cwCy - dirY * (crankR * 0.46f) + perpY * (crankR * 0.42f), crankR * 0.12f, COL_BG, 14);
        r.addCircle(cwCx - dirX * (crankR * 0.46f) - perpX * (crankR * 0.42f),
                    cwCy - dirY * (crankR * 0.46f) - perpY * (crankR * 0.42f), crankR * 0.12f, COL_BG, 14);
    }

    // ========================================================================
    // 2. TRUE ORTHOGRAPHIC LONGITUDINAL CRANKSHAFT THROW (For FULL ENGINE!)
    //    Paired billet counterweight cheeks flanking the crankpin journal,
    //    moving cleanly in exact 1:1 orthographic projection with true Z-depth!
    // ========================================================================
    // Helper: Draws ONE vertical inline crankshaft throw (crank shaft horizontal at y = crankY, cylinder at x = cx)
    static void drawInlineCrankThrow(R& r, float cx, float crankY, float crankR, double thRad,
                                     float bigEndHalfW, float& outPinY, float& outRodDepth) {
        float cosT = static_cast<float>(std::cos(thRad)); // +1 TDC (up), -1 BDC (down)
        float sinT = static_cast<float>(std::sin(thRad)); // +1 toward viewer, -1 behind shaft
        outPinY = crankY - crankR * cosT;
        float cwTipY = crankY + crankR * 1.32f * cosT;

        float pinR = std::max(5.5f, crankR * 0.28f);
        float mainR = std::max(6.5f, crankR * 0.34f);
        float cheekW = std::max(5.5f, crankR * 0.30f);
        float cheekOff = bigEndHalfW + cheekW * 0.55f;

        // Subtle 3D front/back tonal shading based on sin(th)
        float cwDepth  = 0.86f - 0.22f * sinT; // brighter when counterweight swings in front
        float pinDepth = 0.90f + 0.18f * sinT; // brighter when crankpin swings in front
        outRodDepth = pinDepth;

        Color4 cwCol  = tintDepth(COL_CRANK_CW, cwDepth);
        Color4 webCol = tintDepth(COL_CRANK_MAIN, 0.5f * (cwDepth + pinDepth));
        Color4 pinCol = tintDepth(COL_PISTON, pinDepth * 0.85f);

        auto drawCheeks = [&]() {
            for (float s : { -1.0f, 1.0f }) {
                float x = cx + s * cheekOff;
                // Counterweight side of cheek (thick forged billet flange opposite crankpin)
                float yTop = std::min(crankY, cwTipY) - (cosT < 0 ? mainR * 0.55f : 0.0f);
                float yBot = std::max(crankY, cwTipY) + (cosT > 0 ? mainR * 0.55f : 0.0f);
                r.addRect(x - cheekW * 0.56f - 1.2f, yTop - 1.2f, cheekW * 1.12f + 2.4f, (yBot - yTop) + 2.4f, COL_BG);
                r.addRect(x - cheekW * 0.56f, yTop, cheekW * 1.12f, yBot - yTop, cwCol);

                // Crankpin side of cheek (machined web connecting main journal -> crankpin journal!)
                float pTop = std::min(crankY, outPinY) - pinR * 0.95f;
                float pBot = std::max(crankY, outPinY) + pinR * 0.95f;
                r.addRect(x - cheekW * 0.48f, pTop, cheekW * 0.96f, pBot - pTop, webCol);
            }
        };

        auto drawCrankPin = [&]() {
            float pinSpan = cheekOff * 2.0f - cheekW * 0.8f;
            r.addRect(cx - pinSpan * 0.5f, outPinY - pinR - 1.2f, pinSpan, pinR * 2.0f + 2.4f, COL_BG);
            r.addRect(cx - pinSpan * 0.5f, outPinY - pinR, pinSpan, pinR * 2.0f, pinCol);
        };

        if (sinT >= 0.0f) {
            // Crankpin swinging IN FRONT of shaft -> draw cheeks then gleaming crankpin on top!
            drawCheeks();
            drawCrankPin();
        } else {
            // Counterweight swinging IN FRONT -> draw crankpin behind then cheeks sweeping in front!
            drawCrankPin();
            drawCheeks();
        }
    }

    // Helper: Draws ONE horizontal Boxer-6 crankshaft throw (crank shaft vertical at x = cx, cylinder at y = cy)
    static void drawBoxerCrankThrow(R& r, float cx, float cy, float dir, float crankR, double thRad,
                                    float bigEndHalfW, float& outPinX, float& outRodDepth) {
        float cosT = static_cast<float>(std::cos(thRad));
        float sinT = static_cast<float>(std::sin(thRad));
        outPinX = cx + dir * crankR * cosT;
        float cwTipX = cx - dir * crankR * 1.28f * cosT;

        float pinR = std::max(5.0f, crankR * 0.28f);
        float cheekH = std::max(4.8f, crankR * 0.28f);
        float cheekOff = bigEndHalfW + cheekH * 0.55f;

        float cwDepth  = 0.86f - 0.22f * sinT;
        float pinDepth = 0.90f + 0.18f * sinT;
        outRodDepth = pinDepth;

        Color4 cwCol  = tintDepth(COL_CRANK_CW, cwDepth);
        Color4 webCol = tintDepth(COL_CRANK_MAIN, 0.5f * (cwDepth + pinDepth));
        Color4 pinCol = tintDepth(COL_PISTON, pinDepth * 0.85f);

        auto drawCheeks = [&]() {
            for (float s : { -1.0f, 1.0f }) {
                float y = cy + s * cheekOff;
                float xL = std::min(cx, cwTipX) - (dir * cosT > 0 ? pinR * 0.45f : 0.0f);
                float xR = std::max(cx, cwTipX) + (dir * cosT < 0 ? pinR * 0.45f : 0.0f);
                r.addRect(xL - 1.2f, y - cheekH * 0.56f - 1.2f, (xR - xL) + 2.4f, cheekH * 1.12f + 2.4f, COL_BG);
                r.addRect(xL, y - cheekH * 0.56f, xR - xL, cheekH * 1.12f, cwCol);

                float pL = std::min(cx, outPinX) - pinR * 0.95f;
                float pR = std::max(cx, outPinX) + pinR * 0.95f;
                r.addRect(pL, y - cheekH * 0.48f, pR - pL, cheekH * 0.96f, webCol);
            }
        };

        auto drawCrankPin = [&]() {
            float pinSpan = cheekOff * 2.0f - cheekH * 0.8f;
            r.addRect(outPinX - pinR - 1.2f, cy - pinSpan * 0.5f, pinR * 2.0f + 2.4f, pinSpan, COL_BG);
            r.addRect(outPinX - pinR, cy - pinSpan * 0.5f, pinR * 2.0f, pinSpan, pinCol);
        };

        if (sinT >= 0.0f) {
            drawCheeks();
            drawCrankPin();
        } else {
            drawCrankPin();
            drawCheeks();
        }
    }

    // ========================================================================
    // 3. REDESIGNED SOLID SCULPTED FORGED H-BEAM CONNECTING ROD SILHOUETTE
    //    Clean, muscular forged silhouette — NO 4-ring bullseye target,
    //    NO black slit splitting the shank into chopsticks!
    // ========================================================================
    // End-on view (CYL ZOOM): big-end split cap with twin ARP bolt shoulders + solid H-beam shank + smooth journal!
    static void drawEndOnConrod(R& r, float pinX, float pinY, float wristX, float wristY,
                                float rodThick, bool altBank) {
        float dx = wristX - pinX, dy = wristY - pinY;
        float len = std::sqrt(dx * dx + dy * dy);
        if (len < 2.0f) return;
        float ux = dx / len, uy = dy / len;
        float nx = -uy, ny = ux;

        Color4 rodCol   = altBank ? COL_ROD_B : COL_ROD_A;
        Color4 webRecess = tintDepth(rodCol, 0.70f); // subtle darker recessed I-beam web (solid metal, NOT black hole!)
        float bigR = rodThick * 1.22f;

        // Clean thin #0E1012 knockout outline around entire rod silhouette
        r.addCircle(pinX, pinY, bigR + 1.8f, COL_BG, 24);
        drawTaperedBeam(r, pinX, pinY, bigR * 1.08f + 1.6f, pinX + ux * bigR * 0.2f, pinY + uy * bigR * 0.2f, bigR * 1.08f + 1.6f, COL_BG);
        drawTaperedBeam(r, pinX + ux * bigR * 0.35f, pinY + uy * bigR * 0.35f, rodThick * 0.72f + 1.8f,
                        wristX - ux * rodThick * 0.35f, wristY - uy * rodThick * 0.35f, rodThick * 0.48f + 1.8f, COL_BG);

        // 1. Sculpted Forged Big-End Split Cap + Subtle Bolt-Boss Shoulders
        r.addCircle(pinX, pinY, bigR, rodCol, 24);
        // Subtle twin ARP bolt ear shoulders perpendicular to rod axis
        drawTaperedBeam(r, pinX - ux * bigR * 0.36f + nx * bigR * 0.96f, pinY - uy * bigR * 0.36f + ny * bigR * 0.96f, rodThick * 0.24f,
                        pinX + ux * bigR * 0.40f + nx * bigR * 0.96f, pinY + uy * bigR * 0.40f + ny * bigR * 0.96f, rodThick * 0.22f, rodCol);
        drawTaperedBeam(r, pinX - ux * bigR * 0.36f - nx * bigR * 0.96f, pinY - uy * bigR * 0.36f - ny * bigR * 0.96f, rodThick * 0.24f,
                        pinX + ux * bigR * 0.40f - nx * bigR * 0.96f, pinY + uy * bigR * 0.40f - ny * bigR * 0.96f, rodThick * 0.22f, rodCol);

        // 2. Solid Muscular Forged Tapered I-Beam Shank + Subtle Matte Recessed Pocket
        drawTaperedBeam(r, pinX + ux * bigR * 0.45f, pinY + uy * bigR * 0.45f, rodThick * 0.70f,
                        wristX - ux * rodThick * 0.40f, wristY - uy * rodThick * 0.40f, rodThick * 0.46f, rodCol);
        drawTaperedBeam(r, pinX + ux * bigR * 1.05f, pinY + uy * bigR * 1.05f, rodThick * 0.34f,
                        wristX - ux * rodThick * 1.05f, wristY - uy * rodThick * 1.05f, rodThick * 0.20f, webRecess);

        // 3. Clean Single Crankpin Journal (thin dark bearing line + solid crankpin — ZERO bullseye!)
        r.addCircle(pinX, pinY, bigR * 0.64f, COL_BG, 20);
        r.addCircle(pinX, pinY, bigR * 0.56f, COL_PISTON, 20);
        r.addCircle(pinX, pinY, bigR * 0.14f, COL_BG, 10);

        // 4. Smooth Small-End Eye
        r.addCircle(wristX, wristY, rodThick * 0.62f, rodCol, 16);
    }

    // Orthographic Side View Conrod (FULL ENGINE): wide forged H-beam face + rectangular split bearing cap wrapping crankpin!
    static void drawSideConrod(R& r, float pinX, float pinY, float wristX, float wristY,
                               float rodThick, float depthTint, bool altBank) {
        float dx = wristX - pinX, dy = wristY - pinY;
        float len = std::sqrt(dx * dx + dy * dy);
        if (len < 2.0f) return;
        float ux = dx / len, uy = dy / len;

        Color4 rodCol    = tintDepth(altBank ? COL_ROD_B : COL_ROD_A, depthTint);
        Color4 capCol    = tintDepth(COL_CRANK_MAIN, depthTint);
        Color4 webRecess = tintDepth(rodCol, 0.74f);
        float capHalfW = rodThick * 1.08f;
        float capLen   = rodThick * 1.32f;

        // Clean thin dark outline behind rod
        drawTaperedBeam(r, pinX - ux * capLen * 0.58f, pinY - uy * capLen * 0.58f, capHalfW + 1.4f,
                        pinX + ux * capLen * 0.65f, pinY + uy * capLen * 0.65f, capHalfW + 1.4f, COL_BG);
        drawTaperedBeam(r, pinX + ux * capLen * 0.55f, pinY + uy * capLen * 0.55f, rodThick * 0.68f + 1.4f,
                        wristX, wristY, rodThick * 0.48f + 1.4f, COL_BG);

        // 1. Solid Big-End Bearing Cap wrapping cleanly around the crankpin between the two crank cheeks!
        drawTaperedBeam(r, pinX - ux * capLen * 0.55f, pinY - uy * capLen * 0.55f, capHalfW,
                        pinX + ux * capLen * 0.62f, pinY + uy * capLen * 0.62f, capHalfW, rodCol);
        // Subtle machined split-cap parting seam line
        float nx = -uy, ny = ux;
        r.addLine(pinX - nx * capHalfW, pinY - ny * capHalfW,
                  pinX + nx * capHalfW, pinY + ny * capHalfW, 1.4f, COL_BG);
        // Subtle darker lower rod cap bevel
        drawTaperedBeam(r, pinX - ux * capLen * 0.55f, pinY - uy * capLen * 0.55f, capHalfW * 0.92f,
                        pinX - ux * 1.0f, pinY - uy * 1.0f, capHalfW * 0.96f, capCol);

        // 2. Muscular Solid Tapered Forged Shank + Subtle Recessed I-Beam Rib
        drawTaperedBeam(r, pinX + ux * capLen * 0.58f, pinY + uy * capLen * 0.58f, rodThick * 0.66f,
                        wristX, wristY, rodThick * 0.46f, rodCol);
        if (len > capLen * 1.4f) {
            drawTaperedBeam(r, pinX + ux * capLen * 0.95f, pinY + uy * capLen * 0.95f, rodThick * 0.30f,
                            wristX - ux * rodThick * 0.85f, wristY - uy * rodThick * 0.85f, rodThick * 0.20f, webRecess);
        }
    }

    // Crisp Off-White Ange-Style Piston Silhouette
    static void drawSilhouettePiston(R& r, float crownCx, float crownCy, float ax, float ay,
                                     float borePx, float pistLen, bool isDishedTurbo, bool isHighCompDome,
                                     float flameGlowIntensity) {
        float nx = -ay, ny = ax;
        float halfB = borePx * 0.482f;
        float topCrownH = pistLen * 0.44f;

        Color4 crownCol{
            std::min(1.0f, COL_PISTON.r + 0.07f * flameGlowIntensity),
            COL_PISTON.g - 0.04f * flameGlowIntensity,
            COL_PISTON.b - 0.16f * flameGlowIntensity,
            1.0f
        };

        drawTaperedBeam(r, crownCx, crownCy, halfB,
                        crownCx + ax * topCrownH, crownCy + ay * topCrownH, halfB, crownCol);
        drawTaperedBeam(r, crownCx + ax * topCrownH, crownCy + ay * topCrownH, halfB * 0.98f,
                        crownCx + ax * pistLen, crownCy + ay * pistLen, halfB * 0.90f, COL_PISTON);

        if (isHighCompDome) {
            drawTaperedBeam(r, crownCx - ax * (pistLen * 0.09f), crownCy - ay * (pistLen * 0.09f), halfB * 0.54f,
                            crownCx, crownCy, halfB * 0.84f, crownCol);
        } else if (isDishedTurbo) {
            drawTaperedBeam(r, crownCx, crownCy, halfB * 0.60f,
                            crownCx + ax * (pistLen * 0.12f), crownCy + ay * (pistLen * 0.12f), halfB * 0.44f, COL_BG);
        }

        drawTaperedBeam(r, crownCx + ax * (topCrownH + pistLen * 0.06f), crownCy + ay * (topCrownH + pistLen * 0.06f), halfB * 0.56f,
                        crownCx + ax * (pistLen * 1.02f), crownCy + ay * (pistLen * 1.02f), halfB * 0.48f, COL_BG);

        float ringOff[3] = { pistLen * 0.13f, pistLen * 0.25f, pistLen * 0.37f };
        for (int ri = 0; ri < 3; ++ri) {
            float rx = crownCx + ax * ringOff[ri], ry = crownCy + ay * ringOff[ri];
            r.addLine(rx - nx * (halfB + 0.5f), ry - ny * (halfB + 0.5f),
                      rx + nx * (halfB + 0.5f), ry + ny * (halfB + 0.5f),
                      std::max(1.8f, pistLen * 0.055f), COL_BG);
        }

        float pinCx = crownCx + ax * (pistLen * 0.65f);
        float pinCy = crownCy + ay * (pistLen * 0.65f);
        float pinR = pistLen * 0.22f;
        r.addCircle(pinCx, pinCy, pinR * 1.24f, COL_PISTON, 16);
        r.addCircle(pinCx, pinCy, pinR * 0.86f, COL_BG, 14);
        r.addCircle(pinCx, pinCy, pinR * 0.44f, COL_ROD_A, 12);
    }

    static void drawValveSpring(R& r, float x0, float y0, float x1, float y1, float halfW, int coils = 5) {
        float dx = x1 - x0, dy = y1 - y0;
        float len = std::sqrt(dx * dx + dy * dy);
        if (len < 2.0f) return;
        float nx = -dy / len, ny = dx / len;
        Color4 col = { 0.54f, 0.59f, 0.66f, 0.85f };
        for (int c = 0; c < coils; ++c) {
            float t0 = c / static_cast<float>(coils);
            float t1 = (c + 0.5f) / static_cast<float>(coils);
            float t2 = (c + 1.0f) / static_cast<float>(coils);
            float ax = x0 + dx * t0 - nx * halfW, ay = y0 + dy * t0 - ny * halfW;
            float bx = x0 + dx * t1 + nx * halfW, by = y0 + dy * t1 + ny * halfW;
            float cx = x0 + dx * t2 - nx * halfW, cy = y0 + dy * t2 - ny * halfW;
            r.addLine(ax, ay, bx, by, 1.5f, { 0.30f, 0.34f, 0.40f, 0.80f });
            r.addLine(bx, by, cx, cy, 1.8f, col);
        }
        r.addLine(x1 - nx * (halfW * 1.12f), y1 - ny * (halfW * 1.12f),
                  x1 + nx * (halfW * 1.12f), y1 + ny * (halfW * 1.12f), 2.4f, COL_PISTON);
    }

    static void drawCamLobe(R& r, float cx, float cy, float baseR, float camAngRad, Color4 col) {
        constexpr int SEGS = 28;
        auto drawShape = [&](float pad, Color4 c) {
            typename R::VertexGeom ctr{ cx, cy, 0.5f, 0.5f, c.r, c.g, c.b, c.a, MatMode::UI_FLAT, 0.0f };
            auto lobeR = [&](float a) -> float {
                float d = std::cos(a - camAngRad);
                float nose = std::max(0.0f, d);
                return (baseR + pad) * (1.0f + 0.56f * nose * nose * nose);
            };
            for (int i = 0; i < SEGS; ++i) {
                float a0 = static_cast<float>(TWO_PI * i / SEGS);
                float a1 = static_cast<float>(TWO_PI * (i + 1) / SEGS);
                float r0 = lobeR(a0), r1 = lobeR(a1);
                typename R::VertexGeom p0{ cx + std::cos(a0) * r0, cy + std::sin(a0) * r0, 0.5f, 0.5f, c.r, c.g, c.b, c.a, MatMode::UI_FLAT, 0.0f };
                typename R::VertexGeom p1{ cx + std::cos(a1) * r1, cy + std::sin(a1) * r1, 0.5f, 0.5f, c.r, c.g, c.b, c.a, MatMode::UI_FLAT, 0.0f };
                r.pushTri(ctr, p0, p1);
            }
        };
        drawShape(2.6f, COL_BG);
        drawShape(0.0f, col);
        r.addCircle(cx, cy, baseR * 0.34f, COL_BG, 14);
    }

    static void drawSparkPlug(R& r, float tipX, float tipY, float outX, float outY, float scale, bool firing, float animTime) {
        float dx = outX - tipX, dy = outY - tipY;
        float len = std::sqrt(dx * dx + dy * dy);
        if (len < 2.0f) return;
        float ux = dx / len, uy = dy / len;

        drawTaperedBeam(r, tipX + ux * len * 0.05f, tipY + uy * len * 0.05f, 4.6f * scale, outX, outY, 4.6f * scale, COL_BG);
        drawTaperedBeam(r, tipX, tipY, 2.2f * scale, tipX + ux * len * 0.34f, tipY + uy * len * 0.34f, 2.2f * scale, COL_CRANK_MAIN);
        drawTaperedBeam(r, tipX + ux * len * 0.34f, tipY + uy * len * 0.34f, 3.4f * scale, tipX + ux * len * 0.46f, tipY + uy * len * 0.46f, 3.4f * scale, COL_ROD_A);
        drawTaperedBeam(r, tipX + ux * len * 0.46f, tipY + uy * len * 0.46f, 2.4f * scale, tipX + ux * len * 0.84f, tipY + uy * len * 0.84f, 2.1f * scale, COL_PISTON);
        drawTaperedBeam(r, tipX + ux * len * 0.84f, tipY + uy * len * 0.84f, 3.8f * scale, outX + ux * 3.0f * scale, outY + uy * 3.0f * scale, 3.8f * scale, { 0.30f, 0.34f, 0.40f, 1.0f });

        if (firing) {
            float sx = tipX - ux * 4.0f * scale, sy = tipY - uy * 4.0f * scale;
            float flick = 0.85f + 0.15f * std::sin(animTime * 90.0f);
            r.addRect(sx - 22.0f * scale, sy - 22.0f * scale, 44.0f * scale, 44.0f * scale,
                      { 0.55f, 0.88f, 1.00f, 0.68f * flick }, MatMode::SOFT_BLOOM);
            r.addCircle(sx, sy, 3.6f * scale, { 1.0f, 1.0f, 1.0f, 1.0f }, 10);
        }
    }

    static void drawSilhouetteValve(R& r, float stemEndX, float stemEndY, float faceX, float faceY,
                                    float headHalfW, float stemHalfW, bool isExhaust, bool withRoller = false) {
        float dx = faceX - stemEndX, dy = faceY - stemEndY;
        float len = std::sqrt(dx * dx + dy * dy);
        if (len < 2.0f) return;
        float ux = dx / len, uy = dy / len;
        Color4 col = isExhaust ? COL_EXHAUST : COL_INTAKE;

        drawTaperedBeam(r, stemEndX, stemEndY, stemHalfW + 2.2f, faceX - ux * 4.0f, faceY - uy * 4.0f, stemHalfW + 2.2f, COL_BG);
        drawTaperedBeam(r, faceX - ux * 7.0f, faceY - uy * 7.0f, stemHalfW + 2.4f, faceX + ux * 2.5f, faceY + uy * 2.5f, headHalfW + 2.2f, COL_BG);

        drawTaperedBeam(r, stemEndX, stemEndY, stemHalfW, faceX - ux * 4.5f, faceY - uy * 4.5f, stemHalfW, col);
        drawTaperedBeam(r, faceX - ux * 6.5f, faceY - uy * 6.5f, stemHalfW * 1.25f, faceX, faceY, headHalfW, col);
        drawTaperedBeam(r, faceX, faceY, headHalfW, faceX + ux * 2.2f, faceY + uy * 2.2f, headHalfW * 0.94f, col);

        if (withRoller) {
            float rr = headHalfW * 0.56f;
            r.addCircle(stemEndX, stemEndY, rr + 2.4f, COL_BG, 18);
            r.addCircle(stemEndX, stemEndY, rr, col, 18);
            r.addCircle(stemEndX, stemEndY, rr * 0.32f, COL_BG, 12);
        }
    }

    // Authentic Interlocking Twin-Screw Supercharger Rotor Silhouette (3-lobe male / 5-lobe female IHI Lysholm!)
    static void drawTwinScrewRotor(R& r, float cx, float cy, float Rmax, float angRad, int lobes, Color4 col) {
        constexpr int SEGS = 48;
        auto drawLobes = [&](float pad, Color4 c) {
            typename R::VertexGeom ctr{ cx, cy, 0.5f, 0.5f, c.r, c.g, c.b, c.a, MatMode::UI_FLAT, 0.0f };
            auto radAt = [&](float a) -> float {
                float w = 0.5f + 0.5f * std::cos(lobes * (a - angRad));
                float shaped = (lobes == 3) ? std::pow(w, 0.65f) : std::pow(w, 1.35f);
                return (Rmax * (0.58f + 0.42f * shaped)) + pad;
            };
            for (int i = 0; i < SEGS; ++i) {
                float a0 = static_cast<float>(TWO_PI * i / SEGS);
                float a1 = static_cast<float>(TWO_PI * (i + 1) / SEGS);
                float r0 = radAt(a0), r1 = radAt(a1);
                typename R::VertexGeom p0{ cx + std::cos(a0) * r0, cy + std::sin(a0) * r0, 0.5f, 0.5f, c.r, c.g, c.b, c.a, MatMode::UI_FLAT, 0.0f };
                typename R::VertexGeom p1{ cx + std::cos(a1) * r1, cy + std::sin(a1) * r1, 0.5f, 0.5f, c.r, c.g, c.b, c.a, MatMode::UI_FLAT, 0.0f };
                r.pushTri(ctr, p0, p1);
            }
        };
        drawLobes(2.0f, COL_BG);
        drawLobes(0.0f, col);
        r.addCircle(cx, cy, Rmax * 0.28f, COL_BG, 14);
        r.addCircle(cx, cy, Rmax * 0.16f, COL_PISTON, 12);
    }

    // ========================================================================
    // 1. LOW-KEY SILHOUETTE PORSCHE 992 GT3 FLAT-6 BOXER FULL ENGINE
    // ========================================================================
    static void drawFullBoxer6(R& r, UiRect stage, const TelemetrySnapshot& snap, const EngineConfig& cfg, float animTime) {
        r.addRect(stage.x, stage.y, stage.w, stage.h, COL_BG);

        float cx = stage.x + stage.w * 0.50f;
        float engTopY = stage.y + 34.0f;
        float engH = stage.h * 0.60f;
        float pairPitch = engH / 3.0f;
        float pxPerM = std::min((stage.w * 0.34f) / 0.32f, (pairPitch * 0.72f) / static_cast<float>(cfg.bore));

        float borePx = static_cast<float>(cfg.bore) * pxPerM;
        float rodPx = static_cast<float>(cfg.conrodLength) * pxPerM;
        float crankRadPx = static_cast<float>(cfg.crankRadius) * pxPerM;
        float crankCaseW = pxPerM * 0.145f;

        char topInfo[128];
        std::snprintf(topInfo, sizeof(topInfo), "FIRING ORDER %s   |   VARIOCAM IN %+4.1f~ / EX %+4.1f~   |   RESONANCE FLAPS: %s / %s",
                      cfg.firingOrderStr, snap.varioCamInDeg, snap.varioCamExDeg,
                      snap.resFlap1Open > 0.5f ? "OPEN" : "CLOSED",
                      snap.resFlap2Open > 0.5f ? "OPEN" : "CLOSED");
        r.addTextCentered(cx, stage.y + 4.0f, topInfo, 0.90f, { 0.66f, 0.74f, 0.84f, 1.0f });

        float tdcOff = crankRadPx + rodPx;
        float headOff = tdcOff + pxPerM * 0.036f;
        float sleeveInOff = rodPx - crankRadPx - pxPerM * 0.024f;
        float headThick = pxPerM * 0.056f;

        Color4 blkCol = thermalMetalTint(snap, COL_BLOCK);
        Color4 headCol = thermalMetalTint(snap, COL_HEAD);
        for (int side = 0; side < 2; ++side) {
            float dir = (side == 0) ? -1.0f : +1.0f;
            float bMinX = std::min(cx + dir * sleeveInOff, cx + dir * (headOff + headThick));
            float bW = std::abs((headOff + headThick) - sleeveInOff);
            r.addRect(bMinX, engTopY + 2.0f, bW, engH - 4.0f, blkCol, MatMode::CAST_ALUMINUM);
            r.addRectOutline(bMinX, engTopY + 2.0f, bW, engH - 4.0f, 1.0f, COL_OUTLINE);
        }

        // Front Harmonic Crank Pulley (Top) & Rear Flywheel Silhouette (Bottom)
        r.addRect(cx - 22.0f, engTopY - 12.0f, 44.0f, 6.0f, COL_CRANK_CW);
        drawFlywheelEdge(r, cx, engTopY + engH + 9.0f, 42.0f, 7.0f, static_cast<float>(snap.crankAngleRad));

        // Central Boxer Split Crankcase Silhouette
        float ccX = cx - crankCaseW * 0.58f, ccW = crankCaseW * 1.16f;
        r.addRect(ccX - 3.0f, engTopY - 5.0f, ccW + 6.0f, engH + 10.0f, headCol, MatMode::CAST_ALUMINUM);
        r.addRectOutline(ccX - 3.0f, engTopY - 5.0f, ccW + 6.0f, engH + 10.0f, 1.0f, COL_OUTLINE);
        r.addRect(ccX + 6.0f, engTopY, ccW - 12.0f, engH, COL_CAVITY);

        // Main Bearing Journals & Bulkhead Webs between cylinder rows
        for (int m = 0; m < 4; ++m) {
            float my = engTopY + m * pairPitch;
            r.addRect(ccX + 2.0f, my - 3.5f, ccW - 4.0f, 7.0f, COL_HEAD);
            r.addRect(cx - 9.0f, my - 6.0f, 18.0f, 12.0f, COL_CRANK_MAIN);
            drawBolt(r, ccX + 4.0f, my, 2.5f);
            drawBolt(r, ccX + ccW - 4.0f, my, 2.5f);
        }
        // Central Crankshaft Main Spine
        r.addRect(cx - 6.5f, engTopY - 6.0f, 13.0f, engH + 16.0f, COL_CRANK_MAIN);

        // Straight Matte Carbon Dual Resonance Intake Plenums on Left & Right Flanks
        float itbLen = std::min(stage.w * 0.125f, 112.0f);
        float plenumW = std::min(stage.w * 0.068f, 64.0f);
        for (int side = 0; side < 2; ++side) {
            float dir = (side == 0) ? -1.0f : +1.0f;
            float pOuterEdge = cx + dir * (headOff + headThick + 4.0f + itbLen);
            float px = (side == 0) ? (pOuterEdge - plenumW) : pOuterEdge;
            r.addRect(px, engTopY + 10.0f, plenumW, engH - 20.0f, { 0.11f, 0.125f, 0.145f, 1.0f }, MatMode::CARBON_FIBER);
            r.addRectOutline(px, engTopY + 10.0f, plenumW, engH - 20.0f, 1.0f, COL_OUTLINE);
            r.addTextCentered(px + plenumW * 0.5f, engTopY + engH * 0.5f - 14.0f, "PLENUM", 0.72f, { 0.68f, 0.74f, 0.82f, 0.9f });
            r.addTextCentered(px + plenumW * 0.5f, engTopY + engH * 0.5f + 2.0f,  side == 0 ? "BANK 1" : "BANK 2", 0.72f, { 0.96f, 0.78f, 0.20f, 0.9f });
        }

        for (int row = 0; row < 3; ++row) {
            float rowCy = engTopY + (row + 0.5f) * pairPitch;
            float bankY[2] = { rowCy - 11.0f, rowCy + 11.0f }; // real Boxer bank crankpin stagger!
            int cylIdx[2] = { row, row + 3 };

            for (int side = 0; side < 2; ++side) {
                int ci = cylIdx[side];
                const auto& cv = snap.cyl[ci];
                float dir = (side == 0) ? -1.0f : +1.0f;
                float cy = bankY[side];

                float tdcX = cx + dir * tdcOff;
                float headX = cx + dir * headOff;
                float sleeveInX = cx + dir * sleeveInOff;
                float cylMinX = std::min(sleeveInX, headX), cylLen = std::abs(headX - sleeveInX);

                r.addRect(cylMinX, cy - borePx * 0.62f, cylLen, borePx * 1.24f, COL_HEAD, MatMode::CAST_ALUMINUM);
                r.addRect(cylMinX + 6.0f, cy - borePx * 0.58f, cylLen - 12.0f, borePx * 0.08f, COL_COOLANT);
                r.addRect(cylMinX + 6.0f, cy + borePx * 0.50f, cylLen - 12.0f, borePx * 0.08f, COL_COOLANT);

                float headBoxX = (side == 0) ? (headX - headThick) : headX;
                r.addRect(headBoxX, cy - borePx * 0.64f, headThick, borePx * 1.28f, COL_HEAD, MatMode::CAST_ALUMINUM);
                r.addRect(headBoxX + (side == 0 ? 7.0f : 4.0f), cy - borePx * 0.50f, headThick - 11.0f, borePx * 1.00f, COL_BG);
                r.addLine(headX, cy - borePx * 0.62f, headX, cy + borePx * 0.62f, 1.5f, COL_OUTLINE);
                float covX = (side == 0) ? (headBoxX - 4.0f) : (headBoxX + headThick);
                r.addRect(covX, cy - borePx * 0.60f, 4.0f, borePx * 1.20f, { 0.85f, 0.70f, 0.24f, 0.85f });

                float flameInt = std::clamp(static_cast<float>((cv.tempK - 450.0) / 2100.0) * static_cast<float>(0.35 + 0.65 * cv.burnedFrac), 0.0f, 1.0f);
                r.addRect(cylMinX + (side == 0 ? 3.0f : 0.0f), cy - borePx * 0.48f, cylLen - 3.0f, borePx * 0.96f,
                          COL_BORE, MatMode::HONED_BORE, flameInt);

                float dispPx = static_cast<float>(cv.pistonDispM) * pxPerM;
                float crownX = tdcX - dir * dispPx;
                float chMinX = std::min(headX, crownX), chW = std::max(5.0f, std::abs(headX - crownX));
                float tempN = std::clamp(static_cast<float>((cv.tempK - 310.0) / 2300.0), 0.0f, 1.0f);
                float intakeMist = (cv.intakeLiftM > 0.001) ? static_cast<float>(std::clamp(cv.intakeLiftM / cfg.intakeMaxLift, 0.0, 1.0)) : 0.0f;
                float uHead = (side == 0) ? 0.0f : 1.0f, uCrown = 1.0f - uHead;
                r.addRect(chMinX, cy - borePx * 0.46f, chW, borePx * 0.92f,
                          { tempN, static_cast<float>(cv.burnedFrac), cv.sparkFiring ? 1.0f : 0.0f, intakeMist },
                          MatMode::COMBUSTION_FBM, static_cast<float>(ci) * 1.7f + animTime * 3.8f,
                          uHead, 0.0f, uCrown, 1.0f);

                // True Orthographic Boxer-6 Crankshaft Throw (Paired Cheeks + Offset Crankpin + Solid Side Conrod!)
                double th = cv.thetaCycleDeg * DEG2RAD;
                float rodThick = pxPerM * 0.0096f;
                float pinX = cx, rodDepth = 1.0f;
                drawBoxerCrankThrow(r, cx, cy, dir, crankRadPx, th, rodThick * 1.08f, pinX, rodDepth);

                float pistLen = pxPerM * 0.044f;
                float wristX = crownX - dir * (pistLen * 0.65f);
                if (ci == 0 && snap.health.failure == MechanicalHealth::Failure::Rod)
                    drawBrokenRodSegment(r, pinX, cy, wristX, cy, rodThick);
                else
                    drawSideConrod(r, pinX, cy, wristX, cy, rodThick, rodDepth, side == 1);
                drawSilhouettePiston(r, crownX, cy, -dir, 0.0f, borePx, pistLen, false, true, flameInt);

                // Spark Plug + Color-Coded Valves
                drawSparkPlug(r, headX - dir * 1.0f, cy, headX + dir * (headThick * 0.88f), cy, 0.76f, cv.sparkFiring, animTime);
                float inLiftPx = static_cast<float>(cv.intakeLiftM) * pxPerM * 1.45f;
                float exLiftPx = static_cast<float>(cv.exhaustLiftM) * pxPerM * 1.45f;
                float ivY = cy - borePx * 0.26f, evY = cy + borePx * 0.26f;

                drawValveSpring(r, headX + dir * 4.0f, ivY, headX + dir * (headThick * 0.72f - inLiftPx), ivY, 4.0f, 4);
                drawSilhouetteValve(r, headX + dir * (headThick * 0.76f - inLiftPx), ivY, headX - dir * inLiftPx, ivY, 7.0f, 1.7f, false);
                drawValveSpring(r, headX + dir * 4.0f, evY, headX + dir * (headThick * 0.72f - exLiftPx), evY, 3.8f, 4);
                drawSilhouetteValve(r, headX + dir * (headThick * 0.76f - exLiftPx), evY, headX - dir * exLiftPx, evY, 6.4f, 1.7f, true);

                // Solid Straight Uniform-Bore ITB Intake Runners (ZERO flare/curves!)
                float runStart = headX + dir * (headThick + 4.0f);
                float segW = itbLen / 16.0f;
                for (int k = 0; k < 16; ++k) {
                    float x0 = runStart + dir * (k * segW), x1 = runStart + dir * ((k + 1) * segW);
                    drawSolidStraightPipe(r, x0, ivY, x1, ivY, 13.0f,
                                          R::pressureWaveColor(snap.intakePress[ci][k], 28000.0f), 300.0f);
                }
                float tbX = runStart + dir * (4.0f * segW);
                float bAng = static_cast<float>(0.5 * PI * (1.0 - snap.throttleActual));
                r.addLine(tbX - std::cos(bAng) * 6.0f, ivY - std::sin(bAng) * 6.0f,
                          tbX + std::cos(bAng) * 6.0f, ivY + std::sin(bAng) * 6.0f, 2.6f, COL_EXHAUST);
                r.addCircle(tbX, ivY, 2.2f, COL_PISTON, 8);

                char lbl[24]; std::snprintf(lbl, sizeof(lbl), "C%d %.0fb", cfg.cylNumber[ci], cv.pressureBar);
                if (side == 0) r.addTextRight(headBoxX - 10.0f, evY + 6.0f, lbl, 0.82f, { 0.74f, 0.80f, 0.88f, 1.0f });
                else           r.addText(headBoxX + headThick + 10.0f, evY + 6.0f, lbl, 0.82f, { 0.74f, 0.80f, 0.88f, 1.0f });
            }
        }

        drawClutchThermalCue(r, cx, engTopY + engH + 9.0f, 42.0f, 7.0f, snap);
        drawCutawayFaultOverlay(r, stage, cx - tdcOff * 0.55f, engTopY + pairPitch * 0.5f - 11.0f, snap);
        drawExhaustHeaderNetwork(r, { stage.x, engTopY + engH + 16.0f, stage.w, (stage.y + stage.h) - (engTopY + engH + 16.0f) }, snap, cfg);
    }

    // ========================================================================
    // 1B. LOW-KEY SILHOUETTE 90-DEGREE SUPERCHARGED HEMI V8 (HELLCAT 6.2L!)
    //     4x Left Bank (#1,#3,#5,#7) + 4x Right Bank (#2,#4,#6,#8) +
    //     Live Belt-Driven IHI 2.38L 3-Lobe/5-Lobe Twin-Screw Supercharger!
    // ========================================================================
    static void drawFullV8Supercharged(R& r, UiRect stage, const TelemetrySnapshot& snap,
                                       const EngineConfig& cfg, Color4 accent, float animTime) {
        r.addRect(stage.x, stage.y, stage.w, stage.h, COL_BG);

        float exhH = std::clamp(stage.h * 0.255f, 128.0f, 175.0f);
        float topPad = 34.0f;
        float engTopY = stage.y + topPad;
        float engH = stage.h - topPad - exhH - 18.0f;
        float scZoneW = std::clamp(stage.w * 0.285f, 220.0f, 290.0f);
        float blockAreaW = stage.w - scZoneW - 10.0f;
        float cx = stage.x + blockAreaW * 0.50f;

        char topInfo[160];
        std::snprintf(topInfo, sizeof(topInfo),
                      "FIRING %s  |  %s  |  BOOST: %+.2f BAR (%+.1f PSI)  |  ROTOR: %.1fK RPM",
                      cfg.firingOrderStr, snap.highBoostMode ? "IHI 2.70L REDEYE" : "IHI 2.38L TWIN-SCREW",
                      snap.turboBoostBar, snap.turboBoostBar * 14.5038, snap.turboRpm * 0.001);
        r.addTextCentered(stage.x + stage.w * 0.5f, stage.y + 3.0f, topInfo, 0.88f, accent);

        float pairPitch = engH / 4.0f;
        float pxPerM = std::min((pairPitch * 0.72f) / static_cast<float>(cfg.bore),
                                (blockAreaW * 0.42f) / static_cast<float>(cfg.conrodLength + cfg.stroke * 1.45));
        float borePx = static_cast<float>(cfg.bore) * pxPerM;
        float rodPx = static_cast<float>(cfg.conrodLength) * pxPerM;
        float crankRadPx = static_cast<float>(cfg.crankRadius) * pxPerM;
        float crankCaseW = std::max(crankRadPx * 2.55f, 44.0f);
        float sleeveInOff = rodPx - crankRadPx - pxPerM * 0.016f;
        float tdcOff = crankRadPx + rodPx;
        float headOff = tdcOff + pxPerM * 0.022f;
        float headThick = pxPerM * 0.050f;

        // Twin Cast-Iron/Aluminum V8 Cylinder Banks
        Color4 blkCol = thermalMetalTint(snap, COL_BLOCK);
        Color4 headCol = thermalMetalTint(snap, COL_HEAD);
        for (int side = 0; side < 2; ++side) {
            float dir = (side == 0) ? -1.0f : +1.0f;
            float bMinX = std::min(cx + dir * sleeveInOff, cx + dir * (headOff + headThick));
            float bW = std::abs((headOff + headThick) - sleeveInOff);
            r.addRect(bMinX, engTopY + 2.0f, bW, engH - 4.0f, blkCol, MatMode::CAST_ALUMINUM);
            r.addRectOutline(bMinX, engTopY + 2.0f, bW, engH - 4.0f, 1.0f, COL_OUTLINE);
        }

        // Front 8.18" Supercharger Crank Pulley (Top) & Rear Twin-Disc Flywheel (Bottom)
        r.addRect(cx - 26.0f, engTopY - 12.0f, 52.0f, 7.0f, accent);
        drawFlywheelEdge(r, cx, engTopY + engH + 9.0f, 44.0f, 7.0f, static_cast<float>(snap.crankAngleRad));

        // Central Cross-Plane V8 Deep-Skirt Crankcase
        float ccX = cx - crankCaseW * 0.56f, ccW = crankCaseW * 1.12f;
        r.addRect(ccX - 3.0f, engTopY - 5.0f, ccW + 6.0f, engH + 10.0f, headCol, MatMode::CAST_ALUMINUM);
        r.addRectOutline(ccX - 3.0f, engTopY - 5.0f, ccW + 6.0f, engH + 10.0f, 1.0f, COL_OUTLINE);
        r.addRect(ccX + 6.0f, engTopY, ccW - 12.0f, engH, COL_CAVITY);

        // 5 Heavy-Duty 4-Bolt Cross-Plane Main Bearing Caps
        for (int m = 0; m < 5; ++m) {
            float my = engTopY + m * pairPitch;
            r.addRect(ccX + 2.0f, my - 3.0f, ccW - 4.0f, 6.0f, COL_HEAD);
            r.addRect(cx - 8.5f, my - 5.5f, 17.0f, 11.0f, COL_CRANK_MAIN);
            drawBolt(r, ccX + 4.0f, my, 2.2f);
            drawBolt(r, ccX + ccW - 4.0f, my, 2.2f);
        }
        r.addRect(cx - 6.0f, engTopY - 6.0f, 12.0f, engH + 16.0f, COL_CRANK_MAIN);

        // Dual Supercharger Charge Plenums flanking the HEMI Heads
        float runLen = std::min(blockAreaW * 0.085f, 64.0f);
        float plenumW = std::min(blockAreaW * 0.068f, 50.0f);
        for (int side = 0; side < 2; ++side) {
            float dir = (side == 0) ? -1.0f : +1.0f;
            float pOuterEdge = cx + dir * (headOff + headThick + 3.0f + runLen);
            float px = (side == 0) ? (pOuterEdge - plenumW) : pOuterEdge;
            r.addRect(px, engTopY + 8.0f, plenumW, engH - 16.0f, { 0.12f, 0.11f, 0.15f, 1.0f }, MatMode::UI_FLAT);
            float bf = std::clamp(static_cast<float>(snap.turboBoostBar / 1.1), 0.0f, 1.0f);
            r.addRect(px + 2.0f, engTopY + 10.0f + (engH - 20.0f) * (1.0f - bf), plenumW - 4.0f, (engH - 20.0f) * bf,
                      { accent.r, accent.g, accent.b, 0.30f });
            r.addRectOutline(px, engTopY + 8.0f, plenumW, engH - 16.0f, 1.1f, accent);
            r.addTextCentered(px + plenumW * 0.5f, engTopY + engH * 0.5f - 12.0f, "SC AIR", 0.68f, COL_PISTON);
            r.addTextCentered(px + plenumW * 0.5f, engTopY + engH * 0.5f + 2.0f, side == 0 ? "L BANK" : "R BANK", 0.68f, accent);
        }

        // 4 Shared Cross-Plane V8 Rows: Left Bank (0,1,2,3 -> #1,#3,#5,#7), Right Bank (4,5,6,7 -> #2,#4,#6,#8)
        for (int row = 0; row < 4; ++row) {
            float rowCy = engTopY + (row + 0.5f) * pairPitch;
            float bankY[2] = { rowCy - 8.5f, rowCy + 8.5f }; // real V8 side-by-side rod journal offset!
            int cylIdx[2] = { row, row + 4 };

            for (int side = 0; side < 2; ++side) {
                int ci = cylIdx[side];
                const auto& cv = snap.cyl[ci];
                float dir = (side == 0) ? -1.0f : +1.0f;
                float cy = bankY[side];

                float tdcX = cx + dir * tdcOff;
                float headX = cx + dir * headOff;
                float sleeveInX = cx + dir * sleeveInOff;
                float cylMinX = std::min(sleeveInX, headX), cylLen = std::abs(headX - sleeveInX);

                r.addRect(cylMinX, cy - borePx * 0.60f, cylLen, borePx * 1.20f, COL_HEAD, MatMode::CAST_ALUMINUM);
                r.addRect(cylMinX + 5.0f, cy - borePx * 0.56f, cylLen - 10.0f, borePx * 0.08f, COL_COOLANT);
                r.addRect(cylMinX + 5.0f, cy + borePx * 0.48f, cylLen - 10.0f, borePx * 0.08f, COL_COOLANT);

                float headBoxX = (side == 0) ? (headX - headThick) : headX;
                r.addRect(headBoxX, cy - borePx * 0.62f, headThick, borePx * 1.24f, COL_HEAD, MatMode::CAST_ALUMINUM);
                r.addRect(headBoxX + (side == 0 ? 6.0f : 3.5f), cy - borePx * 0.48f, headThick - 9.5f, borePx * 0.96f, COL_BG);
                float covX = (side == 0) ? (headBoxX - 4.0f) : (headBoxX + headThick);
                r.addRect(covX, cy - borePx * 0.58f, 4.0f, borePx * 1.16f, { 0.92f, 0.24f, 0.16f, 0.92f }); // Iconic HEMI Orange Valve Covers!

                float flameInt = std::clamp(static_cast<float>((cv.tempK - 450.0) / 2100.0) * static_cast<float>(0.35 + 0.65 * cv.burnedFrac), 0.0f, 1.0f);
                r.addRect(cylMinX + (side == 0 ? 2.5f : 0.0f), cy - borePx * 0.47f, cylLen - 2.5f, borePx * 0.94f,
                          COL_BORE, MatMode::HONED_BORE, flameInt);

                float dispPx = static_cast<float>(cv.pistonDispM) * pxPerM;
                float crownX = tdcX - dir * dispPx;
                float chMinX = std::min(headX, crownX), chW = std::max(4.0f, std::abs(headX - crownX));
                float tempN = std::clamp(static_cast<float>((cv.tempK - 310.0) / 2300.0), 0.0f, 1.0f);
                float intakeMist = (cv.intakeLiftM > 0.001) ? static_cast<float>(std::clamp(cv.intakeLiftM / cfg.intakeMaxLift, 0.0, 1.0)) : 0.0f;
                float uHead = (side == 0) ? 0.0f : 1.0f, uCrown = 1.0f - uHead;
                r.addRect(chMinX, cy - borePx * 0.45f, chW, borePx * 0.90f,
                          { tempN, static_cast<float>(cv.burnedFrac), cv.sparkFiring ? 1.0f : 0.0f, intakeMist },
                          MatMode::COMBUSTION_FBM, static_cast<float>(ci) * 1.7f + animTime * 3.8f,
                          uHead, 0.0f, uCrown, 1.0f);

                double th = cv.thetaCycleDeg * DEG2RAD;
                float rodThick = pxPerM * 0.0094f;
                float pinX = cx, rodDepth = 1.0f;
                drawBoxerCrankThrow(r, cx, cy, dir, crankRadPx, th, rodThick * 1.06f, pinX, rodDepth);

                float pistLen = pxPerM * 0.044f;
                float wristX = crownX - dir * (pistLen * 0.65f);
                if (ci == 0 && snap.health.failure == MechanicalHealth::Failure::Rod)
                    drawBrokenRodSegment(r, pinX, cy, wristX, cy, rodThick);
                else
                    drawSideConrod(r, pinX, cy, wristX, cy, rodThick, rodDepth, side == 1);
                drawSilhouettePiston(r, crownX, cy, -dir, 0.0f, borePx, pistLen, true, false, flameInt);

                drawSparkPlug(r, headX - dir * 1.0f, cy, headX + dir * (headThick * 0.86f), cy, 0.68f, cv.sparkFiring, animTime);
                float inLiftPx = static_cast<float>(cv.intakeLiftM) * pxPerM * 1.35f;
                float exLiftPx = static_cast<float>(cv.exhaustLiftM) * pxPerM * 1.35f;
                float ivY = cy - borePx * 0.25f, evY = cy + borePx * 0.25f;
                drawValveSpring(r, headX + dir * 3.5f, ivY, headX + dir * (headThick * 0.72f - inLiftPx), ivY, 3.4f, 4);
                drawSilhouetteValve(r, headX + dir * (headThick * 0.76f - inLiftPx), ivY, headX - dir * inLiftPx, ivY, 6.2f, 1.5f, false);
                drawValveSpring(r, headX + dir * 3.5f, evY, headX + dir * (headThick * 0.72f - exLiftPx), evY, 3.2f, 4);
                drawSilhouetteValve(r, headX + dir * (headThick * 0.76f - exLiftPx), evY, headX - dir * exLiftPx, evY, 5.6f, 1.5f, true);

                // Solid Straight Boosted Intake Runners
                float runStart = headX + dir * (headThick + 3.0f);
                float segW = runLen / 16.0f;
                for (int k = 0; k < 16; ++k) {
                    float x0 = runStart + dir * (k * segW), x1 = runStart + dir * ((k + 1) * segW);
                    drawSolidStraightPipe(r, x0, ivY, x1, ivY, 10.5f,
                                          R::pressureWaveColor(snap.intakePress[ci][k], 55000.0f), 315.0f);
                }

                char lbl[24]; std::snprintf(lbl, sizeof(lbl), "C%d %.0fb", cfg.cylNumber[ci], cv.pressureBar);
                if (side == 0) r.addTextRight(headBoxX - 8.0f, evY + 3.0f, lbl, 0.76f, { 0.74f, 0.80f, 0.88f, 1.0f });
                else           r.addText(headBoxX + headThick + 8.0f, evY + 3.0f, lbl, 0.76f, { 0.74f, 0.80f, 0.88f, 1.0f });
            }
        }

        // --- RIGHT MODULE: LIVE BELT-DRIVEN IHI 2.38L TWIN-SCREW SUPERCHARGER + BYPASS + INTERCOOLER ---
        UiRect scR{ stage.x + blockAreaW + 8.0f, engTopY - 2.0f, scZoneW - 8.0f, engH + 8.0f };
        r.addCard(scR, { 0.055f, 0.060f, 0.078f, 1.0f }, COL_OUTLINE);
        r.addRect(scR.x, scR.y, scR.w, 3.0f, accent);
        r.addTextCentered(scR.x + scR.w * 0.5f, scR.y + 8.0f, snap.highBoostMode ? "IHI 2.7L REDEYE SC" : "IHI 2.38L TWIN-SCREW", 0.90f, accent);

        // Straight belt drive link from crank snout -> upper supercharger pulley!
        // Responsive layout: side-by-side pulley + rotors at 720p, stacked at 1080p+ -> ZERO overlap!
        bool compactSc = (scR.h < 255.0f);
        float sCx = scR.x + scR.w * 0.50f;
        float pulR = compactSc ? (snap.highBoostMode ? 11.0f : 13.0f) : (snap.highBoostMode ? 18.0f : 21.0f);
        float pulX = compactSc ? (scR.x + scR.w * 0.22f) : sCx;
        float pulY = scR.y + (compactSc ? 46.0f : 52.0f);
        if (!snap.health.snapped) {
            r.addLine(cx + 22.0f, engTopY - 10.0f, pulX - pulR * 0.4f, pulY - pulR * 0.7f, 2.6f, { 0.32f, 0.36f, 0.44f, 0.95f });
            r.addLine(cx + 22.0f, engTopY - 4.0f,  pulX - pulR * 0.4f, pulY + pulR * 0.7f, 2.6f, { 0.32f, 0.36f, 0.44f, 0.95f });
        }
        drawCamGear(r, pulX, pulY, pulR, static_cast<float>(snap.turboAngleRad), accent);
        r.addTextCentered(pulX, pulY + pulR + 4.0f, snap.health.snapped ? "BELT BROKEN" : snap.highBoostMode ? "2.66:1" : "2.36:1", compactSc ? 0.64f : 0.72f, { 0.72f, 0.78f, 0.88f, 1.0f });

        // Twin Interlocking 3-Lobe Male & 5-Lobe Female Helical Screw Rotors inside Billet Case!
        float rotR = compactSc ? std::min(scR.w * 0.12f, 15.0f) : std::min(scR.w * 0.22f, scR.h * 0.145f);
        float rotX = compactSc ? (scR.x + scR.w * 0.68f) : sCx;
        float rotY = compactSc ? (scR.y + 52.0f) : (scR.y + scR.h * 0.47f);
        float sep  = rotR * 1.48f;
        float casePad = compactSc ? 5.0f : 10.0f;
        r.addRect(rotX - sep * 0.5f - rotR - casePad, rotY - rotR - casePad, sep + rotR * 2.0f + casePad * 2.0f, rotR * 2.0f + casePad * 2.0f, COL_HEAD, MatMode::CAST_ALUMINUM);
        r.addRectOutline(rotX - sep * 0.5f - rotR - casePad, rotY - rotR - casePad, sep + rotR * 2.0f + casePad * 2.0f, rotR * 2.0f + casePad * 2.0f, 1.2f, COL_OUTLINE);
        r.addCircle(rotX - sep * 0.5f, rotY, rotR + 2.5f, COL_CAVITY, 32);
        r.addCircle(rotX + sep * 0.5f, rotY, rotR + 2.5f, COL_CAVITY, 32);
        // Counter-rotating exact 3:5 gear mesh speed ratio (snout drives 5-lobe female, male stepped up 5:3)!
        float fAng = -static_cast<float>(snap.turboAngleRad) + 0.314f;
        float mAng = static_cast<float>(snap.turboAngleRad) * (5.0f / 3.0f);
        drawTwinScrewRotor(r, rotX - sep * 0.5f, rotY, rotR, mAng, 3, { 0.84f, 0.88f, 0.94f, 1.0f });
        drawTwinScrewRotor(r, rotX + sep * 0.5f, rotY, rotR, fAng, 5, accent);
        if (!compactSc) {
            r.addTextCentered(sCx, rotY + rotR + 14.0f, "3-LOBE MALE  /  5-LOBE FEMALE", 0.70f, { 0.68f, 0.76f, 0.86f, 1.0f });
        }

        // Live Electronic Bypass Valve Indicator + Dual Water-to-Air Intercooler Bricks + Boost Bar
        float bypH = compactSc ? 14.0f : 20.0f;
        float icH  = compactSc ? 13.0f : 18.0f;
        float barH = compactSc ? 10.0f : 13.0f;
        float bypY = scR.y + scR.h - (compactSc ? 62.0f : 94.0f);
        float bw = scR.w - 22.0f;
        bool bypClosed = (snap.scBypassOpen < 0.35f);
        r.addRect(scR.x + 11.0f, bypY, bw, bypH, COL_CAVITY);
        r.addRect(scR.x + 11.0f, bypY, bw * (1.0f - snap.scBypassOpen), bypH, bypClosed ? Color4{ 0.96f, 0.36f, 0.18f, 0.55f } : Color4{ 0.28f, 0.72f, 0.96f, 0.35f });
        r.addRectOutline(scR.x + 11.0f, bypY, bw, bypH, 1.0f, COL_OUTLINE);
        r.addTextCentered(sCx, bypY + (compactSc ? 2.5f : 5.0f), bypClosed ? "BYPASS: CLOSED (BOOST)" : "BYPASS: OPEN (IDLE)", compactSc ? 0.64f : 0.72f, COL_PISTON);

        float icY = bypY + bypH + (compactSc ? 3.0f : 6.0f);
        r.addRect(scR.x + 11.0f, icY, bw, icH, { 0.38f, 0.44f, 0.54f, 1.0f }, MatMode::COOLANT_JACKET);
        r.addRectOutline(scR.x + 11.0f, icY, bw, icH, 1.0f, COL_OUTLINE);
        r.addRect(sCx - 54.0f, icY + 2.0f, 108.0f, icH - 4.0f, { 0.055f, 0.063f, 0.071f, 0.86f });
        r.addTextCentered(sCx, icY + (compactSc ? 2.0f : 4.0f), "AIR-TO-WATER IC", compactSc ? 0.64f : 0.72f, COL_PISTON);

        float barY = icY + icH + (compactSc ? 3.0f : 6.0f);
        float boostFrac = std::clamp(static_cast<float>(snap.turboBoostBar / 1.15), 0.0f, 1.0f);
        r.addRect(scR.x + 11.0f, barY, bw, barH, COL_CAVITY);
        r.addRect(scR.x + 11.0f, barY, bw * boostFrac, barH, accent);
        r.addRectOutline(scR.x + 11.0f, barY, bw, barH, 1.0f, COL_OUTLINE);
        char bTxt[48];
        std::snprintf(bTxt, sizeof(bTxt), "BOOST: %+.2f BAR (+%.1f PSI)", snap.turboBoostBar, snap.turboBoostBar * 14.5038);
        r.addTextCentered(sCx, barY + barH + 3.0f, bTxt, compactSc ? 0.68f : 0.78f, COL_EXHAUST);

        drawClutchThermalCue(r, cx, engTopY + engH + 9.0f, 44.0f, 7.0f, snap);
        drawCutawayFaultOverlay(r, stage, cx - tdcOff * 0.55f, engTopY + pairPitch * 0.5f - 8.0f, snap);
        drawExhaustHeaderNetwork(r, { stage.x, engTopY + engH + 16.0f, stage.w, (stage.y + stage.h) - (engTopY + engH + 16.0f) }, snap, cfg);
    }

    // ========================================================================
    // 1C. LOW-KEY SILHOUETTE 60-DEGREE LAMBORGHINI AVENTADOR SVJ 6.5L V12
    //     6x Left Bank (#1..#6) + 6x Right Bank (#7..#12) + 7 Main Bearings +
    //     Dual Magnesium 3-Stage VIS Plenums + 4x 56mm DBW TBs + 6-2-1 Ti Exhaust!
    // ========================================================================
    static void drawFullV12_60Deg(R& r, UiRect stage, const TelemetrySnapshot& snap,
                                  const EngineConfig& cfg, Color4 accent, float animTime) {
        r.addRect(stage.x, stage.y, stage.w, stage.h, COL_BG);

        float exhH = std::clamp(stage.h * 0.275f, 96.0f, 165.0f);
        float topPad = 24.0f;
        float engTopY = stage.y + topPad;
        float engH = stage.h - topPad - exhH - 14.0f;
        float cx = stage.x + stage.w * 0.50f;

        char topInfo[168];
        std::snprintf(topInfo, sizeof(topInfo),
                      "FIRING %s  |  DUAL-VVT IN %+4.1f~ / EX %+4.1f~  |  3-STAGE VIS: %s / %s",
                      cfg.firingOrderStr, snap.varioCamInDeg, snap.varioCamExDeg,
                      snap.resFlap1Open > 0.5f ? "OPEN" : "CLOSED",
                      snap.resFlap2Open > 0.5f ? "OPEN" : "CLOSED");
        float topScale = std::clamp((stage.w - 16.0f) / (std::max(1.0f, static_cast<float>(std::strlen(topInfo))) * 7.0f), 0.66f, 0.88f);
        r.addTextCentered(cx, stage.y + 3.0f, topInfo, topScale, accent);

        float pairPitch = engH / 6.0f;
        float pxPerM = std::min((pairPitch * 0.68f) / static_cast<float>(cfg.bore),
                                (stage.w * 0.255f) / static_cast<float>(cfg.conrodLength + cfg.stroke * 1.48));
        float borePx = static_cast<float>(cfg.bore) * pxPerM;
        float rodPx = static_cast<float>(cfg.conrodLength) * pxPerM;
        float crankRadPx = static_cast<float>(cfg.crankRadius) * pxPerM;
        float crankCaseW = std::max(crankRadPx * 2.55f, 34.0f);
        float sleeveInOff = rodPx - crankRadPx - pxPerM * 0.015f;
        float tdcOff = crankRadPx + rodPx;
        float headOff = tdcOff + pxPerM * 0.022f;
        float headThick = pxPerM * 0.048f;

        // Twin Open-Deck Aluminum-Silicon V12 Cylinder Banks (with live thermal tint!)
        Color4 blkCol = thermalMetalTint(snap, COL_BLOCK);
        Color4 headCol = thermalMetalTint(snap, COL_HEAD);
        for (int side = 0; side < 2; ++side) {
            float dir = (side == 0) ? -1.0f : +1.0f;
            float bMinX = std::min(cx + dir * sleeveInOff, cx + dir * (headOff + headThick));
            float bW = std::abs((headOff + headThick) - sleeveInOff);
            r.addRect(bMinX, engTopY + 1.0f, bW, engH - 2.0f, blkCol, MatMode::CAST_ALUMINUM);
            r.addRectOutline(bMinX, engTopY + 1.0f, bW, engH - 2.0f, 1.0f, COL_OUTLINE);
        }

        // Front Harmonic Crank Damper (Top) & Rear SVJ Lightened Flywheel + ISR Clutch (Bottom)
        r.addRect(cx - 22.0f, engTopY - 9.0f, 44.0f, 5.5f, COL_CRANK_CW);
        drawFlywheelEdge(r, cx, engTopY + engH + 7.5f, 42.0f, 6.5f, static_cast<float>(snap.crankAngleRad));

        // Central 60-deg V12 Forged Crankcase
        float ccX = cx - crankCaseW * 0.56f, ccW = crankCaseW * 1.12f;
        r.addRect(ccX - 2.5f, engTopY - 4.0f, ccW + 5.0f, engH + 8.0f, headCol, MatMode::CAST_ALUMINUM);
        r.addRectOutline(ccX - 2.5f, engTopY - 4.0f, ccW + 5.0f, engH + 8.0f, 1.0f, COL_OUTLINE);
        r.addRect(ccX + 5.0f, engTopY, ccW - 10.0f, engH, COL_CAVITY);

        // 7 Forged V12 Main Bearing Caps & Bulkhead Webs (between 6 paired rows!)
        for (int m = 0; m <= 6; ++m) {
            float my = engTopY + m * pairPitch;
            r.addRect(ccX + 2.0f, my - 2.2f, ccW - 4.0f, 4.4f, COL_HEAD);
            r.addRect(cx - 7.0f, my - 4.0f, 14.0f, 8.0f, COL_CRANK_MAIN);
            drawBolt(r, ccX + 3.5f, my, 1.8f);
            drawBolt(r, ccX + ccW - 3.5f, my, 1.8f);
        }
        r.addRect(cx - 5.0f, engTopY - 5.0f, 10.0f, engH + 13.0f, COL_CRANK_MAIN);

        // Dual Carbon/Magnesium 3-Stage VIS Plenums + 4x 56mm Magneti Marelli DBW Throttle Bodies
        float runLen = std::clamp(stage.w * 0.115f, 46.0f, 102.0f);
        float plenumW = std::clamp(stage.w * 0.088f, 48.0f, 76.0f);
        float plenOuterX[2]{};
        for (int side = 0; side < 2; ++side) {
            float dir = (side == 0) ? -1.0f : +1.0f;
            float pInnerEdge = cx + dir * (headOff + headThick + 3.0f + runLen);
            float px = (side == 0) ? (pInnerEdge - plenumW) : pInnerEdge;
            plenOuterX[side] = px + plenumW * 0.5f;
            r.addRect(px, engTopY + 4.0f, plenumW, engH - 8.0f, { 0.105f, 0.122f, 0.145f, 1.0f }, MatMode::CARBON_FIBER);
            r.addRectOutline(px, engTopY + 4.0f, plenumW, engH - 8.0f, 1.2f, accent);
            // 2x 56 mm Magneti Marelli DBW Butterfly Valves per Bank Plenum (4 Total TBs!)
            for (int tb = 0; tb < 2; ++tb) {
                float tby = engTopY + engH * (tb == 0 ? 0.28f : 0.72f);
                float tbx = (side == 0) ? (px + 10.0f) : (px + plenumW - 10.0f);
                float bAng = static_cast<float>(0.5 * PI * (1.0 - snap.throttleActual));
                r.addCircle(tbx, tby, 5.2f, COL_CAVITY, 12);
                r.addLine(tbx - std::cos(bAng) * 4.8f, tby - std::sin(bAng) * 4.8f,
                          tbx + std::cos(bAng) * 4.8f, tby + std::sin(bAng) * 4.8f, 2.2f, COL_EXHAUST);
                r.addCircle(tbx, tby, 1.6f, COL_PISTON, 8);
            }
            r.addTextCentered(px + plenumW * 0.5f, engTopY + engH * 0.5f - 12.0f, "SVJ VIS", 0.66f, COL_PISTON);
            r.addTextCentered(px + plenumW * 0.5f, engTopY + engH * 0.5f + 2.0f,  side == 0 ? "BANK 1-6" : "BANK 7-12", 0.62f, accent);
        }
        // Subtle VIS Resonance Crossover Indicator Bar across top of engine
        float visOpen = std::max(snap.resFlap1Open, snap.resFlap2Open);
        Color4 visCol = (visOpen > 0.5f) ? accent : Color4{ 0.28f, 0.36f, 0.44f, 0.85f };
        r.addLine(plenOuterX[0], engTopY + 2.0f, plenOuterX[1], engTopY + 2.0f, 2.4f, visCol);

        // 6 Shared-Crankpin Rows: Left Bank (0..5 -> #1..#6), Right Bank (6..11 -> #7..#12)
        float bankStagger = std::clamp(pairPitch * 0.13f, 2.6f, 6.0f);
        for (int row = 0; row < 6; ++row) {
            float rowCy = engTopY + (row + 0.5f) * pairPitch;
            float bankY[2] = { rowCy - bankStagger, rowCy + bankStagger };
            int cylIdx[2] = { row, row + 6 };

            for (int side = 0; side < 2; ++side) {
                int ci = cylIdx[side];
                const auto& cv = snap.cyl[ci];
                float dir = (side == 0) ? -1.0f : +1.0f;
                float cy = bankY[side];

                float tdcX = cx + dir * tdcOff;
                float headX = cx + dir * headOff;
                float sleeveInX = cx + dir * sleeveInOff;
                float cylMinX = std::min(sleeveInX, headX), cylLen = std::abs(headX - sleeveInX);

                r.addRect(cylMinX, cy - borePx * 0.56f, cylLen, borePx * 1.12f, COL_HEAD, MatMode::CAST_ALUMINUM);
                r.addRect(cylMinX + 4.0f, cy - borePx * 0.52f, cylLen - 8.0f, borePx * 0.07f, COL_COOLANT);
                r.addRect(cylMinX + 4.0f, cy + borePx * 0.45f, cylLen - 8.0f, borePx * 0.07f, COL_COOLANT);

                float headBoxX = (side == 0) ? (headX - headThick) : headX;
                r.addRect(headBoxX, cy - borePx * 0.58f, headThick, borePx * 1.16f, COL_HEAD, MatMode::CAST_ALUMINUM);
                r.addRect(headBoxX + (side == 0 ? 5.0f : 3.0f), cy - borePx * 0.44f, headThick - 8.0f, borePx * 0.88f, COL_BG);
                float covX = (side == 0) ? (headBoxX - 3.5f) : (headBoxX + headThick);
                r.addRect(covX, cy - borePx * 0.54f, 3.5f, borePx * 1.08f, accent);

                float flameInt = std::clamp(static_cast<float>((cv.tempK - 450.0) / 2100.0) * static_cast<float>(0.35 + 0.65 * cv.burnedFrac), 0.0f, 1.0f);
                r.addRect(cylMinX + (side == 0 ? 2.0f : 0.0f), cy - borePx * 0.45f, cylLen - 2.0f, borePx * 0.90f,
                          COL_BORE, MatMode::HONED_BORE, flameInt);

                float dispPx = static_cast<float>(cv.pistonDispM) * pxPerM;
                float crownX = tdcX - dir * dispPx;
                float chMinX = std::min(headX, crownX), chW = std::max(3.5f, std::abs(headX - crownX));
                float tempN = std::clamp(static_cast<float>((cv.tempK - 310.0) / 2300.0), 0.0f, 1.0f);
                float intakeMist = (cv.intakeLiftM > 0.001) ? static_cast<float>(std::clamp(cv.intakeLiftM / cfg.intakeMaxLift, 0.0, 1.0)) : 0.0f;
                float uHead = (side == 0) ? 0.0f : 1.0f, uCrown = 1.0f - uHead;
                r.addRect(chMinX, cy - borePx * 0.43f, chW, borePx * 0.86f,
                          { tempN, static_cast<float>(cv.burnedFrac), cv.sparkFiring ? 1.0f : 0.0f, intakeMist },
                          MatMode::COMBUSTION_FBM, static_cast<float>(ci) * 1.37f + animTime * 3.8f,
                          uHead, 0.0f, uCrown, 1.0f);

                double th = cv.thetaCycleDeg * DEG2RAD;
                float rodThick = std::max(2.2f, pxPerM * 0.0092f);
                float pinX = cx, rodDepth = 1.0f;
                drawBoxerCrankThrow(r, cx, cy, dir, crankRadPx, th, rodThick * 1.04f, pinX, rodDepth);

                float pistLen = pxPerM * 0.042f;
                float wristX = crownX - dir * (pistLen * 0.65f);
                if (ci == 0 && snap.health.failure == MechanicalHealth::Failure::Rod)
                    drawBrokenRodSegment(r, pinX, cy, wristX, cy, rodThick);
                else
                    drawSideConrod(r, pinX, cy, wristX, cy, rodThick, rodDepth, side == 1);
                drawSilhouettePiston(r, crownX, cy, -dir, 0.0f, borePx * 0.96f, pistLen, false, true, flameInt);

                drawSparkPlug(r, headX - dir * 1.0f, cy, headX + dir * (headThick * 0.84f), cy, 0.56f, cv.sparkFiring, animTime);
                float inLiftPx = static_cast<float>(cv.intakeLiftM) * pxPerM * 1.35f;
                float exLiftPx = static_cast<float>(cv.exhaustLiftM) * pxPerM * 1.35f;
                float ivY = cy - borePx * 0.24f, evY = cy + borePx * 0.24f;
                drawValveSpring(r, headX + dir * 2.5f, ivY, headX + dir * (headThick * 0.72f - inLiftPx), ivY, 2.6f, 3);
                drawSilhouetteValve(r, headX + dir * (headThick * 0.76f - inLiftPx), ivY, headX - dir * inLiftPx, ivY, 4.8f, 1.25f, false);
                drawValveSpring(r, headX + dir * 2.5f, evY, headX + dir * (headThick * 0.72f - exLiftPx), evY, 2.5f, 3);
                drawSilhouetteValve(r, headX + dir * (headThick * 0.76f - exLiftPx), evY, headX - dir * exLiftPx, evY, 4.4f, 1.25f, true);

                // Solid Straight High-Velocity SVJ Intake Runners with Live Pressure Waves!
                float runStart = headX + dir * (headThick + 3.0f);
                float segW = runLen / 16.0f;
                float runThick = std::clamp(borePx * 0.34f, 6.0f, 10.5f);
                for (int k = 0; k < 16; ++k) {
                    float x0 = runStart + dir * (k * segW), x1 = runStart + dir * ((k + 1) * segW);
                    drawSolidStraightPipe(r, x0, ivY, x1, ivY, runThick,
                                          R::pressureWaveColor(snap.intakePress[ci][k], 32000.0f), 305.0f);
                }

                char lbl[20]; std::snprintf(lbl, sizeof(lbl), "C%d %.0fb", cfg.cylNumber[ci], cv.pressureBar);
                float lblScale = (pairPitch < 35.0f) ? 0.62f : 0.72f;
                if (side == 0) r.addTextRight(headBoxX - 6.0f, evY + 1.0f, lbl, lblScale, { 0.74f, 0.80f, 0.88f, 1.0f });
                else           r.addText(headBoxX + headThick + 6.0f, evY + 1.0f, lbl, lblScale, { 0.74f, 0.80f, 0.88f, 1.0f });
            }
        }

        drawClutchThermalCue(r, cx, engTopY + engH + 7.5f, 42.0f, 6.5f, snap);
        drawCutawayFaultOverlay(r, stage, cx - tdcOff * 0.55f, engTopY + pairPitch * 0.5f - bankStagger, snap);
        drawExhaustHeaderNetwork(r, { stage.x, engTopY + engH + 14.0f, stage.w, (stage.y + stage.h) - (engTopY + engH + 14.0f) }, snap, cfg);
    }

    // ========================================================================
    // 2. LOW-KEY SILHOUETTE INLINE-6 TWIN-TURBO (SUPRA 2JZ) & INLINE-4 (HAYABUSA)
    // ========================================================================
    static void drawFullInlineEngine(R& r, UiRect stage, const TelemetrySnapshot& snap,
                                     const EngineConfig& cfg, Color4 accent, float animTime) {
        r.addRect(stage.x, stage.y, stage.w, stage.h, COL_BG);

        const int nCyl = cfg.numCylinders;
        float topY = stage.y + 26.0f;
        float engH = stage.h * 0.60f;
        float turboZoneW = cfg.hasTurbo ? std::min(stage.w * 0.29f, 286.0f) : 0.0f;
        float blockAreaW = stage.w - turboZoneW - (cfg.hasTurbo ? 12.0f : 0.0f);

        char topInfo[144];
        if (cfg.hasTurbo) {
            std::snprintf(topInfo, sizeof(topInfo), "FIRING %s  |  TWIN CT12B TURBOS  |  BOOST: %+.2f BAR (%+.1f PSI)  |  SHAFT: %.0fK RPM",
                          cfg.firingOrderStr, snap.turboBoostBar, snap.turboBoostBar * 14.5038, snap.turboRpm * 0.001);
        } else if (cfg.id == EngineId::MarutiSwift_K12N) {
            std::snprintf(topInfo, sizeof(topInfo), "FIRING %s  |  DUAL-VVT IN %+4.1f~ / EX %+4.1f~  |  12.0:1 CR  |  K12N DUALJET I4",
                          cfg.firingOrderStr, snap.varioCamInDeg, snap.varioCamExDeg);
        } else if (cfg.id == EngineId::RoyalEnfield_650) {
            std::snprintf(topInfo, sizeof(topInfo), "FIRING %s  |  DUAL 34MM BOSCH TBs  |  9.5:1 CR  |  AIR/OIL-COOLED 648CC TWIN",
                          cfg.firingOrderStr);
        } else if (cfg.id == EngineId::HeroSplendor_100) {
            std::snprintf(topInfo, sizeof(topInfo), "1-CYL 4-STROKE (0.5X)  |  18.5MM KEIHIN FI  |  9.9:1 CR  |  97.2CC AIR-COOLED SINGLE");
        } else {
            std::snprintf(topInfo, sizeof(topInfo), "FIRING %s  |  4x 43MM RIDE-BY-WIRE ITBS  |  12.5:1 CR  |  11,000 RPM HYPERBIKE I4",
                          cfg.firingOrderStr);
        }
        r.addTextCentered(stage.x + stage.w * 0.5f, stage.y + 3.0f, topInfo, 0.90f, accent);

        float leftGearW = cfg.hasTurbo ? 62.0f : 82.0f;
        float rightSideW = cfg.hasTurbo ? 8.0f : 86.0f;
        float availW = blockAreaW - leftGearW - rightSideW - 12.0f;
        float pxPerM = std::min((availW / (nCyl * 1.38f)) / static_cast<float>(cfg.bore),
                                (engH * 0.62f) / static_cast<float>(cfg.conrodLength + cfg.stroke * 1.55));
        float borePx = static_cast<float>(cfg.bore) * pxPerM;
        float rodPx = static_cast<float>(cfg.conrodLength) * pxPerM;
        float crankRadPx = static_cast<float>(cfg.crankRadius) * pxPerM;
        float pitch = std::min(availW / static_cast<float>(nCyl), borePx * 1.44f);
        float totalCylSpan = pitch * nCyl;

        float blkStartX = stage.x + leftGearW + (availW - totalCylSpan) * 0.5f;
        float blkL = blkStartX - 10.0f;
        float blkW = totalCylSpan + 20.0f;

        float crankY = topY + engH - crankRadPx * 1.42f - 18.0f;
        float tdcY = crankY - (crankRadPx + rodPx);
        float headY = tdcY - pxPerM * 0.030f;
        float camCoverTopY = headY - pxPerM * 0.056f;
        float sleeveBot = crankY - (rodPx - crankRadPx - pxPerM * 0.022f);
        float sumpBot = crankY + crankRadPx * 1.56f;

        // 1. Clean Matte Crankcase, Sump, Block & DOHC Head Silhouettes (with live thermal tint!)
        Color4 blkCol = thermalMetalTint(snap, COL_BLOCK);
        Color4 headCol = thermalMetalTint(snap, COL_HEAD);
        r.addRect(blkL, sleeveBot - 2.0f, blkW, sumpBot - sleeveBot + 6.0f, blkCol, MatMode::CAST_ALUMINUM);
        r.addRectOutline(blkL, sleeveBot - 2.0f, blkW, sumpBot - sleeveBot + 6.0f, 1.0f, COL_OUTLINE);
        r.addRect(blkL + 7.0f, sleeveBot + 2.0f, blkW - 14.0f, sumpBot - sleeveBot - 6.0f, COL_CAVITY);

        r.addRect(blkL + 2.0f, headY - 1.0f, blkW - 4.0f, sleeveBot - headY + 2.0f, blkCol, MatMode::CAST_ALUMINUM);
        r.addRectOutline(blkL + 2.0f, headY - 1.0f, blkW - 4.0f, sleeveBot - headY + 2.0f, 1.0f, COL_OUTLINE);

        // Signature Air-Cooled Horizontal Fin Stack on Royal Enfield 650 & Hero Splendor 97.2cc Cylinder Barrels!
        bool isAirCooled = (cfg.layout == EngineLayout::ParallelTwin270 || cfg.layout == EngineLayout::SingleCyl);
        if (isAirCooled) {
            int nFins = (cfg.layout == EngineLayout::SingleCyl) ? 8 : 10;
            float finTop = headY + 6.0f, finBot = sleeveBot - 6.0f;
            for (int f = 0; f < nFins; ++f) {
                float fy = finTop + (f / static_cast<float>(nFins - 1)) * (finBot - finTop);
                float ext = (f < 2 || f > nFins - 3) ? 10.0f : 15.0f;
                r.addRect(blkL - ext, fy - 1.5f, ext + 2.0f, 3.0f, COL_CRANK_MAIN);
                r.addRect(blkL + blkW - 2.0f, fy - 1.5f, ext + 2.0f, 3.0f, COL_CRANK_MAIN);
            }
        }

        r.addRect(blkL, camCoverTopY, blkW, headY - camCoverTopY, headCol, MatMode::CAST_ALUMINUM);
        r.addRectOutline(blkL, camCoverTopY, blkW, headY - camCoverTopY, 1.0f, COL_OUTLINE);
        r.addRect(blkL + 8.0f, camCoverTopY + 9.0f, blkW - 16.0f, (headY - camCoverTopY) - 13.0f, COL_BG);
        r.addRect(blkL + 1.0f, camCoverTopY + 1.0f, blkW - 2.0f, 5.0f, accent);

        // 2. Left-Side Timing Sprockets & Belt Silhouette (broken cue on Timing failure!)
        float gearX = blkL - (isAirCooled ? 36.0f : 28.0f);
        float camGearY = camCoverTopY + (headY - camCoverTopY) * 0.45f;
        if (snap.health.failure != MechanicalHealth::Failure::Timing) {
            r.addLine(gearX - 15.0f, camGearY, gearX - 10.0f, crankY, 3.5f, { 0.28f, 0.32f, 0.38f, 1.0f });
            r.addLine(gearX + 15.0f, camGearY, gearX + 10.0f, crankY, 3.5f, { 0.28f, 0.32f, 0.38f, 1.0f });
        } else {
            r.addLine(gearX - 12.0f, (camGearY + crankY) * 0.5f - 10.0f, gearX + 12.0f, (camGearY + crankY) * 0.5f + 10.0f, 3.0f, { 1.0f, 0.22f, 0.16f, 1.0f });
            r.addLine(gearX + 12.0f, (camGearY + crankY) * 0.5f - 10.0f, gearX - 12.0f, (camGearY + crankY) * 0.5f + 10.0f, 3.0f, { 1.0f, 0.22f, 0.16f, 1.0f });
        }
        drawCamGear(r, gearX, crankY, 14.5f, static_cast<float>(snap.crankAngleRad), COL_CRANK_MAIN);
        drawCamGear(r, gearX, camGearY, 20.0f, static_cast<float>(snap.crankAngleRad * 0.5), accent);

        if (!cfg.hasTurbo) {
            float rx = blkL + blkW;
            float clCx = rx + 36.0f, clCy = crankY;
            r.addRect(rx - 1.0f, crankY - 24.0f, 38.0f, 48.0f, blkCol, MatMode::CAST_ALUMINUM);
            r.addCircle(clCx, clCy, 31.0f, headCol, 36);
            r.addCircle(clCx, clCy, 25.5f, COL_CAVITY, 32);
            r.addRect(blkL + blkW - 4.0f, crankY - 5.0f, 40.0f, 10.0f, COL_CRANK_MAIN);
            drawCamGear(r, clCx, clCy, 21.0f, -static_cast<float>(snap.crankAngleRad * 0.62), COL_ROD_A);
            drawClutchThermalCue(r, clCx, clCy, 28.0f, 28.0f, snap);
            const char* rightLbl = (cfg.id == EngineId::MarutiSwift_K12N) ? "5-SPD FLYWHEEL"
                                 : (cfg.id == EngineId::RoyalEnfield_650) ? "6-SPD WET CLUTCH"
                                 : (cfg.id == EngineId::HeroSplendor_100) ? "4-SPD WET CLUTCH" : "6-SPD CLUTCH";
            const char* leftLbl  = (cfg.id == EngineId::MarutiSwift_K12N) ? "TIMING CHAIN"
                                 : (cfg.id == EngineId::RoyalEnfield_650) ? "270~ STATOR"
                                 : (cfg.id == EngineId::HeroSplendor_100) ? "MAGNETO" : "STATOR";
            r.addTextCentered(clCx, clCy + 36.0f, rightLbl, 0.72f, { 0.66f, 0.76f, 0.86f, 0.9f });
            r.addTextCentered(gearX, crankY + 24.0f, leftLbl, 0.72f, { 0.66f, 0.76f, 0.86f, 0.9f });
        } else {
            r.addTextCentered(gearX, camGearY + 26.0f, "2JZ CAM", 0.72f, accent);
        }

        // 3. Solid Straight Intake Plenum / SRAD Airbox / DualJet Manifold / Twin TBs / Commuter Airbox
        float plenY = topY + 2.0f, plenH = 22.0f;
        float plenW = std::max(blkW, (cfg.layout == EngineLayout::SingleCyl) ? 268.0f : blkW);
        float plenL = blkL + (blkW - plenW) * 0.5f;
        r.addRect(plenL, plenY, plenW, plenH, { 0.11f, 0.13f, 0.155f, 1.0f }, cfg.hasTurbo ? MatMode::UI_FLAT : MatMode::CARBON_FIBER);
        if (cfg.hasTurbo) {
            float bf = std::clamp(static_cast<float>(snap.turboBoostBar / 1.5), 0.0f, 1.0f);
            r.addRect(plenL + 2.0f, plenY + 2.0f, (plenW - 4.0f) * bf, plenH - 4.0f, { 0.96f, 0.40f, 0.14f, 0.36f });
        }
        r.addRectOutline(plenL, plenY, plenW, plenH, 1.2f, cfg.hasTurbo ? accent : COL_INTAKE);
        const char* plenTitle = cfg.hasTurbo ? "2JZ-GTE INTERCOOLED BOOST PLENUM"
                              : (cfg.id == EngineId::MarutiSwift_K12N) ? "K12N DUALJET RESIN MANIFOLD + 48MM DBW"
                              : (cfg.id == EngineId::RoyalEnfield_650) ? "DUAL 34MM BOSCH TBs + TWIN AIRBOX"
                              : (cfg.id == EngineId::HeroSplendor_100) ? "AIR FILTER BOX + 18.5MM KEIHIN FI"
                              : "SRAD CARBON RAM-AIR BOX + 4x 43MM ITBS";
        r.addTextCentered(plenL + plenW * 0.5f, plenY + 5.0f, plenTitle, 0.80f, COL_PISTON);

        // 4. Forged Main Bearing Journals & Horizontal Crankshaft Spine!
        r.addRect(gearX, crankY - 6.0f, (blkL + blkW - 4.0f) - gearX, 12.0f, COL_CRANK_MAIN);
        for (int m = 0; m <= nCyl; ++m) {
            float mx = blkStartX + m * pitch;
            r.addRect(mx - 5.0f, crankY - 9.0f, 10.0f, 18.0f, COL_HEAD);
            r.addRect(mx - 3.5f, crankY - 7.5f, 7.0f, 15.0f, COL_CRANK_MAIN);
        }

        for (int i = 0; i < nCyl; ++i) {
            float cx = blkStartX + (i + 0.5f) * pitch;
            const auto& cv = snap.cyl[i];

            if (!isAirCooled) {
                r.addRect(cx - borePx * 0.58f, headY + 6.0f, borePx * 0.075f, sleeveBot - headY - 14.0f, COL_COOLANT);
                r.addRect(cx + borePx * 0.505f, headY + 6.0f, borePx * 0.075f, sleeveBot - headY - 14.0f, COL_COOLANT);
            }

            // Solid Straight Vertical Intake Runners (ZERO curved flare!)
            float runTop = plenY + plenH, runBot = camCoverTopY;
            if (runBot > runTop + 6.0f) {
                float segH = (runBot - runTop) / 8.0f;
                float pipeW = borePx * 0.36f;
                for (int k = 0; k < 8; ++k) {
                    float y0 = runBot - k * segH, y1 = runBot - (k + 1) * segH;
                    drawSolidStraightPipe(r, cx, y0, cx, y1, pipeW,
                                          R::pressureWaveColor(snap.intakePress[i][k * 2], 42000.0f), 300.0f);
                }
                float tbY = (runTop + runBot) * 0.52f;
                float bAng = static_cast<float>(0.5 * PI * snap.throttleActual);
                r.addLine(cx - std::cos(bAng) * borePx * 0.16f, tbY - std::sin(bAng) * borePx * 0.16f,
                          cx + std::cos(bAng) * borePx * 0.16f, tbY + std::sin(bAng) * borePx * 0.16f,
                          2.6f, COL_EXHAUST);
            }

            // Deep Matte Cylinder Bore + Smooth Translucent Combustion Glow
            float flameInt = std::clamp(static_cast<float>((cv.tempK - 450.0) / 2100.0) * static_cast<float>(0.35 + 0.65 * cv.burnedFrac), 0.0f, 1.0f);
            drawQuad4(r,
                      cx - borePx * 0.49f, headY + 3.0f, 0.0f, 0.0f,
                      cx + borePx * 0.49f, headY + 3.0f, 0.0f, 1.0f,
                      cx + borePx * 0.49f, sleeveBot,    1.0f, 1.0f,
                      cx - borePx * 0.49f, sleeveBot,    1.0f, 0.0f,
                      COL_BORE, MatMode::HONED_BORE, flameInt);

            float dispPx = static_cast<float>(cv.pistonDispM) * pxPerM;
            float crownY = tdcY + dispPx;
            float chH = std::max(5.0f, crownY - (headY + 3.0f));
            float tempN = std::clamp(static_cast<float>((cv.tempK - 310.0) / 2300.0), 0.0f, 1.0f);
            float intakeMist = (cv.intakeLiftM > 0.001) ? static_cast<float>(std::clamp(cv.intakeLiftM / cfg.intakeMaxLift, 0.0, 1.0)) : 0.0f;
            drawQuad4(r,
                      cx - borePx * 0.47f, headY + 3.0f,       0.0f, 0.0f,
                      cx + borePx * 0.47f, headY + 3.0f,       0.0f, 1.0f,
                      cx + borePx * 0.47f, headY + 3.0f + chH, 1.0f, 1.0f,
                      cx - borePx * 0.47f, headY + 3.0f + chH, 1.0f, 0.0f,
                      { tempN, static_cast<float>(cv.burnedFrac), cv.sparkFiring ? 1.0f : 0.0f, intakeMist },
                      MatMode::COMBUSTION_FBM, static_cast<float>(i) * 1.9f + animTime * 3.8f);

            drawSparkPlug(r, cx, headY + 3.0f, cx, camCoverTopY + 9.0f, 0.72f, cv.sparkFiring, animTime);
            float inL = static_cast<float>(cv.intakeLiftM) * pxPerM * 1.6f;
            float exL = static_cast<float>(cv.exhaustLiftM) * pxPerM * 1.6f;
            float ivX = cx - borePx * 0.25f, evX = cx + borePx * 0.25f;
            drawValveSpring(r, ivX, headY - 2.0f, ivX, camCoverTopY + 13.0f + inL, 3.5f, 4);
            drawSilhouetteValve(r, ivX, camCoverTopY + 11.0f + inL, ivX, headY + 3.0f + inL, borePx * 0.14f, 1.6f, false);
            drawValveSpring(r, evX, headY - 2.0f, evX, camCoverTopY + 13.0f + exL, 3.3f, 4);
            drawSilhouetteValve(r, evX, camCoverTopY + 11.0f + exL, evX, headY + 3.0f + exL, borePx * 0.12f, 1.6f, true);

            // True Orthographic Inline Crankshaft Throw (Paired Cheeks + Offset Crankpin + Solid Vertical Conrod!)
            double th = cv.thetaCycleDeg * DEG2RAD;
            float rodThick = std::min(pxPerM * 0.0096f, borePx * 0.120f);
            float pinY = crankY, rodDepth = 1.0f;
            drawInlineCrankThrow(r, cx, crankY, crankRadPx, th, rodThick * 1.08f, pinY, rodDepth);

            float pistLen = std::min(pxPerM * 0.044f, borePx * 0.54f);
            float wristY = crownY + pistLen * 0.65f;
            if (i == 0 && snap.health.failure == MechanicalHealth::Failure::Rod)
                drawBrokenRodSegment(r, cx, pinY, cx, wristY, rodThick);
            else
                drawSideConrod(r, cx, pinY, cx, wristY, rodThick, rodDepth, (i & 1) != 0);
            drawSilhouettePiston(r, cx, crownY, 0.0f, 1.0f, borePx, pistLen, cfg.hasTurbo, !cfg.hasTurbo, flameInt);

            char lbl[24]; std::snprintf(lbl, sizeof(lbl), "#%d %.0fb", cfg.cylNumber[i], cv.pressureBar);
            r.addTextCentered(cx, sumpBot + 6.0f, lbl, 0.82f, { 0.74f, 0.80f, 0.88f, 1.0f });
        }

        // --- CLEAN LOW-KEY SILHOUETTE TWIN CT12B TURBOCHARGERS + 100% SOLID STRAIGHT CHARGE PIPES! ---
        if (cfg.hasTurbo) {
            UiRect tr{ stage.x + blockAreaW + 8.0f, topY + 2.0f, turboZoneW - 8.0f, engH + 4.0f };
            r.addCard(tr, { 0.055f, 0.063f, 0.074f, 1.0f }, COL_OUTLINE);
            r.addTextCentered(tr.x + tr.w * 0.5f, tr.y + 8.0f, "TWIN CT12B TURBOS", 0.94f, accent);

            float tcx = tr.x + tr.w * 0.52f;
            float scrollSize = std::min(tr.w * 0.66f, tr.h * 0.31f);
            float tcy[2] = { tr.y + tr.h * 0.26f, tr.y + tr.h * 0.58f };
            float hotGlow = std::clamp(static_cast<float>((snap.maxHeaderWallTempC - 340.0) / 520.0), 0.0f, 1.0f);
            float speedBlur = std::clamp(static_cast<float>((snap.turboRpm - 18000.0) / 110000.0), 0.0f, 1.0f);
            float icY = tr.y + tr.h - 62.0f;

            // 100% Solid Straight 90-Degree Architectural Charge Piping (ZERO curves!)
            float pipeX = tr.x + 22.0f;
            float plenMidY = plenY + plenH * 0.5f;
            r.addRect(pipeX - 4.5f, plenMidY - 4.5f, 9.0f, icY - (plenMidY - 4.5f), COL_CRANK_MAIN);
            r.addRect(blkL + blkW, plenMidY - 4.5f, pipeX - (blkL + blkW) + 4.5f, 9.0f, COL_CRANK_MAIN);
            r.addRect(blkL + blkW - 2.0f, plenY + 5.0f, 8.0f, 12.0f, COL_INTAKE);

            for (int t = 0; t < 2; ++t) {
                // Solid straight horizontal compressor discharge snout into vertical charge pipe
                float snoutY = tcy[t] - scrollSize * 0.34f;
                r.addRect(pipeX, snoutY - 5.5f, (tcx - scrollSize * 0.04f) - pipeX, 11.0f, COL_CRANK_MAIN);
                r.addLine(tcx + scrollSize * 0.35f, tcy[t] - scrollSize * 0.24f,
                          tcx + scrollSize * 0.35f, tcy[t] + scrollSize * 0.18f, 1.8f, COL_OUTLINE);
                r.addRect(tcx + scrollSize * 0.30f, tcy[t] - scrollSize * 0.38f, 10.0f, 13.0f, COL_EXHAUST);

                float ang = static_cast<float>(t == 0 ? snap.turboAngleRad : -snap.secondShaftAngle);
                r.addRect(tcx - scrollSize * 0.5f, tcy[t] - scrollSize * 0.5f, scrollSize, scrollSize,
                          { hotGlow, speedBlur, static_cast<float>(t), 1.0f },
                          MatMode::TURBO_SNAIL, ang, -1.0f, -1.0f, 1.0f, 1.0f);
                r.addTextCentered(tcx, tcy[t] + scrollSize * 0.48f + 3.0f,
                                  t == 0 ? "CT12B #1 (CYL 1-3)" : "CT12B #2 (CYL 4-6)",
                                  0.76f, { 0.68f, 0.74f, 0.82f, 1.0f });
            }

            float bw = tr.w - 22.0f;
            r.addRect(tr.x + 11.0f, icY, 9.0f, 19.0f, COL_CRANK_CW);
            r.addRect(tr.x + 11.0f + bw - 9.0f, icY, 9.0f, 19.0f, COL_CRANK_CW);
            r.addRect(tr.x + 20.0f, icY, bw - 18.0f, 19.0f, { 0.40f, 0.46f, 0.54f, 1.0f }, MatMode::COOLANT_JACKET);
            r.addRectOutline(tr.x + 11.0f, icY, bw, 19.0f, 1.0f, COL_OUTLINE);
            r.addRect(tcx - 54.0f, icY + 3.0f, 108.0f, 13.0f, { 0.055f, 0.063f, 0.071f, 0.86f });
            r.addTextCentered(tcx, icY + 4.5f, "FMIC INTERCOOLER", 0.74f, COL_PISTON);

            float by = icY + 25.0f;
            float boostFrac = std::clamp(static_cast<float>(snap.turboBoostBar / 1.50), 0.0f, 1.0f);
            r.addRect(tr.x + 11.0f, by, bw, 13.0f, COL_CAVITY);
            r.addRect(tr.x + 11.0f, by, bw * boostFrac, 13.0f, accent);
            r.addRectOutline(tr.x + 11.0f, by, bw, 13.0f, 1.0f, COL_OUTLINE);
            char bTxt[48];
            std::snprintf(bTxt, sizeof(bTxt), "BOOST: %+.2f BAR (%.0f PSI)", snap.turboBoostBar, snap.turboBoostBar * 14.5038);
            r.addTextCentered(tcx, by + 17.0f, bTxt, 0.82f, COL_EXHAUST);

            if (snap.bovVentLevel > 0.05f) {
                float p = snap.bovVentLevel;
                r.addRect(tcx - 54.0f, tr.y + 18.0f, 108.0f, 38.0f, { 0.46f, 0.82f, 0.96f, p * 0.55f }, MatMode::SOFT_BLOOM);
                r.addTextCentered(tcx, tr.y + 28.0f, snap.highBoostMode ? "SURGE FLUTTER!" : "BOV VENT!", 0.92f, COL_PISTON);
            }
        }

        if (cfg.hasTurbo) {
            drawClutchThermalCue(r, blkL + blkW - 14.0f, crankY, 16.0f, 20.0f, snap);
        }
        drawCutawayFaultOverlay(r, stage, blkStartX + pitch * 0.5f, (headY + crankY) * 0.5f, snap);
        drawExhaustHeaderNetwork(r, { stage.x, topY + engH + 16.0f, stage.w, (stage.y + stage.h) - (topY + engH + 16.0f) }, snap, cfg);
    }

    // ========================================================================
    // 3. 100% SOLID STRAIGHT MITERED EXHAUST HEADER & ACOUSTIC WAVE NETWORK
    //    (ZERO curved pipes! Pure crisp straight vertical + angled runs!)
    // ========================================================================
    static void drawExhaustHeaderNetwork(R& r, UiRect rect, const TelemetrySnapshot& snap, const EngineConfig& cfg) {
        r.addRect(rect.x, rect.y, rect.w, rect.h, { 0.047f, 0.054f, 0.064f, 1.0f });
        r.addRectOutline(rect.x, rect.y, rect.w, rect.h, 1.0f, COL_OUTLINE);

        float cx = rect.x + rect.w * 0.5f;
        float kneeY = rect.y + rect.h * 0.26f;
        float collY = rect.y + rect.h * 0.44f;
        float mufY  = rect.y + rect.h * 0.63f;
        float tipY  = rect.y + rect.h * 0.83f;

        if (!cfg.dualBankExhaust) {
            // True Single-Pipe Straight Commuter Exhaust (Header -> Catalyst Midpipe -> Chrome Silencer -> Single Tip!)
            float startX = cx - rect.w * 0.24f;
            float startY = rect.y + 18.0f;
            float bendX  = cx - rect.w * 0.08f;
            r.addRect(startX - 8.0f, startY - 3.0f, 16.0f, 4.5f, COL_CRANK_CW);
            for (int k = 0; k < 24; ++k) {
                float x0, y0, x1, y1;
                if (k < 8) {
                    float t0 = k / 8.0f, t1 = (k + 1) / 8.0f;
                    x0 = x1 = startX;
                    y0 = startY + t0 * (kneeY - startY);
                    y1 = startY + t1 * (kneeY - startY);
                } else {
                    float t0 = (k - 8) / 16.0f, t1 = (k - 7) / 16.0f;
                    x0 = startX + t0 * (bendX - startX); y0 = kneeY + t0 * (collY - kneeY);
                    x1 = startX + t1 * (bendX - startX); y1 = kneeY + t1 * (collY - kneeY);
                }
                drawSolidStraightPipe(r, x0, y0, x1, y1, 9.0f,
                                      R::pressureWaveColor(snap.exhPrimPress[0][k], 38000.0f),
                                      snap.exhPrimWallTemp[0][k]);
            }
            drawPipeJoint(r, startX, kneeY, 9.0f, R::pressureWaveColor(snap.exhPrimPress[0][8], 38000.0f), snap.exhPrimWallTemp[0][8]);
            r.addTextCentered(startX, rect.y + 2.0f, "E1", 0.82f, COL_EXHAUST);

            float wallT = snap.exhPrimWallTemp[0][22] * 0.88f;
            for (int k = 0; k < 16; ++k) {
                float t0 = k / 16.0f, t1 = (k + 1) / 16.0f;
                float x0 = bendX + t0 * (cx - bendX), y0 = collY + t0 * (mufY - collY);
                float x1 = bendX + t1 * (cx - bendX), y1 = collY + t1 * (mufY - collY);
                float thick = (k >= 5 && k <= 11) ? 15.0f : 10.5f;
                drawSolidStraightPipe(r, x0, y0, x1, y1, thick,
                                      R::pressureWaveColor(snap.exhCollPress[0][k], 34000.0f), wallT);
            }
            drawPipeJoint(r, bendX, collY, 10.5f, R::pressureWaveColor(snap.exhCollPress[0][0], 34000.0f), wallT);

            Color4 vCol = (snap.exhaustValveOpen > 0.5f) ? Color4{ 0.98f, 0.52f, 0.18f, 1.0f } : COL_INTAKE;
            r.addRect(cx - 76.0f, mufY - 13.0f, 152.0f, 26.0f, COL_HEAD);
            r.addRectOutline(cx - 76.0f, mufY - 13.0f, 152.0f, 26.0f, 1.3f, vCol);
            char mTxt[32]; std::snprintf(mTxt, sizeof(mTxt), "SILENCER %s", snap.exhaustValveOpen > 0.5f ? "OPEN" : "MUFFLED");
            r.addTextCentered(cx, mufY - 5.0f, mTxt, 0.86f, vCol);

            for (int k = 0; k < 16; ++k) {
                float y0 = (mufY + 13.0f) + (k / 16.0f) * (tipY - (mufY + 13.0f));
                float y1 = (mufY + 13.0f) + ((k + 1) / 16.0f) * (tipY - (mufY + 13.0f));
                drawSolidStraightPipe(r, cx, y0, cx, y1, 11.0f,
                                      R::pressureWaveColor(snap.exhTailPress[0][k], 18000.0f), 460.0f);
            }
            float amp = std::clamp(std::abs(snap.exhTailPress[0][15]) / 9000.0f, 0.0f, 1.0f);
            if (amp > 0.04f) {
                float sz = 12.0f + amp * 26.0f;
                r.addRect(cx - sz * 0.5f, tipY - sz * 0.3f, sz, sz,
                          { 0.98f, 0.60f, 0.20f, amp * 0.45f }, MatMode::SOFT_BLOOM);
            }

            char thTxt[64];
            std::snprintf(thTxt, sizeof(thTxt), "EXHAUST GAS: %.0f C   |   HEADER METAL: %.0f C", snap.meanExhaustTempC, snap.maxHeaderWallTempC);
            r.addText(rect.x + 12.0f, rect.y + rect.h - 17.0f, thTxt, 0.86f, snap.maxHeaderWallTempC > 480.0 ? Color4{ 0.98f, 0.50f, 0.18f, 1.0f } : Color4{ 0.68f, 0.74f, 0.82f, 1.0f });
            r.addTextRight(rect.x + rect.w - 12.0f, rect.y + rect.h - 17.0f, "CYAN = SUCTION   |   AMBER = EXHAUST SHOCKWAVE", 0.82f, { 0.54f, 0.62f, 0.72f, 1.0f });
            return;
        }

        float collX[2] = { cx - rect.w * 0.22f, cx + rect.w * 0.22f };

        int nCyl = cfg.numCylinders, half = nCyl / 2;
        bool densePrimaries = (half >= 5);
        float primThick = densePrimaries ? 7.0f : 9.5f;
        float flangeW   = densePrimaries ? 11.0f : 16.0f;
        float lblScale  = densePrimaries ? 0.70f : 0.82f;
        int bankCount[2] = { 0, 0 };
        for (int i = 0; i < nCyl; ++i) {
            int bank = cfg.cylBank[i];
            int idxInBank = bankCount[bank]++;
            float dir = (bank == 0) ? -1.0f : +1.0f;
            float frac = densePrimaries
                ? (0.12f + (idxInBank / static_cast<float>(std::max(half - 1, 1))) * 0.34f)
                : (0.28f + idxInBank * (0.14f / std::max(half, 1)));
            float startX = cx + dir * (rect.w * frac);
            float startY = rect.y + 18.0f;
            float endX = collX[bank], endY = collY;

            // Machined straight exhaust port flange
            r.addRect(startX - flangeW * 0.5f, startY - 3.0f, flangeW, 4.5f, COL_CRANK_CW);

            // 100% Straight 2-segment mitered pipe: cells 0..7 vertical drop -> cells 8..23 straight diagonal into collector!
            for (int k = 0; k < 24; ++k) {
                float x0, y0, x1, y1;
                if (k < 8) {
                    float t0 = k / 8.0f, t1 = (k + 1) / 8.0f;
                    x0 = x1 = startX;
                    y0 = startY + t0 * (kneeY - startY);
                    y1 = startY + t1 * (kneeY - startY);
                } else {
                    float t0 = (k - 8) / 16.0f, t1 = (k - 7) / 16.0f;
                    x0 = startX + t0 * (endX - startX);
                    y0 = kneeY  + t0 * (endY - kneeY);
                    x1 = startX + t1 * (endX - startX);
                    y1 = kneeY  + t1 * (endY - kneeY);
                }
                drawSolidStraightPipe(r, x0, y0, x1, y1, primThick,
                                      R::pressureWaveColor(snap.exhPrimPress[i][k], 46000.0f),
                                      snap.exhPrimWallTemp[i][k]);
            }
            // Clean solid miter joint cap at knee
            drawPipeJoint(r, startX, kneeY, primThick, R::pressureWaveColor(snap.exhPrimPress[i][8], 46000.0f), snap.exhPrimWallTemp[i][8]);

            char hLbl[8]; std::snprintf(hLbl, sizeof(hLbl), "E%d", cfg.cylNumber[i]);
            r.addTextCentered(startX, rect.y + 2.0f, hLbl, lblScale, COL_EXHAUST);
        }

        // Solid Straight Collector Pipes -> Center Silencer (exact bank cylinder lookup!)
        int firstCylInBank[2] = { 0, std::min(1, nCyl - 1) };
        for (int b = 0; b < 2; ++b) {
            for (int i = 0; i < nCyl; ++i) {
                if (cfg.cylBank[i] == b) { firstCylInBank[b] = i; break; }
            }
        }
        float mufInX[2] = { cx - 72.0f, cx + 72.0f };
        for (int b = 0; b < 2; ++b) {
            float wallT = snap.exhPrimWallTemp[firstCylInBank[b]][22] * 0.90f;
            for (int k = 0; k < 16; ++k) {
                float t0 = k / 16.0f, t1 = (k + 1) / 16.0f;
                float x0 = collX[b] + t0 * (mufInX[b] - collX[b]), y0 = collY + t0 * (mufY - collY);
                float x1 = collX[b] + t1 * (mufInX[b] - collX[b]), y1 = collY + t1 * (mufY - collY);
                float thick = (k >= 5 && k <= 11) ? 16.5f : 11.5f;
                drawSolidStraightPipe(r, x0, y0, x1, y1, thick,
                                      R::pressureWaveColor(snap.exhCollPress[b][k], 42000.0f), wallT);
            }
            r.addCircle(collX[b], collY, 8.2f, COL_BG, 16);
            r.addCircle(collX[b], collY, 6.4f, COL_CRANK_CW, 16);
        }

        Color4 vCol = (snap.exhaustValveOpen > 0.5f) ? Color4{ 0.98f, 0.52f, 0.18f, 1.0f } : COL_INTAKE;
        r.addRect(cx - 72.0f, mufY - 13.0f, 144.0f, 26.0f, COL_HEAD);
        r.addRectOutline(cx - 72.0f, mufY - 13.0f, 144.0f, 26.0f, 1.3f, vCol);
        char mTxt[32]; std::snprintf(mTxt, sizeof(mTxt), "EXHAUST %s", snap.exhaustValveOpen > 0.5f ? "OPEN" : "MUFFLED");
        r.addTextCentered(cx, mufY - 5.0f, mTxt, 0.88f, vCol);

        // Solid Straight Vertical Dual Tailpipes
        float tipX[2] = { cx - 24.0f, cx + 24.0f };
        for (int b = 0; b < 2; ++b) {
            for (int k = 0; k < 16; ++k) {
                float y0 = (mufY + 13.0f) + (k / 16.0f) * (tipY - (mufY + 13.0f));
                float y1 = (mufY + 13.0f) + ((k + 1) / 16.0f) * (tipY - (mufY + 13.0f));
                drawSolidStraightPipe(r, tipX[b], y0, tipX[b], y1, 12.0f,
                                      R::pressureWaveColor(snap.exhTailPress[b][k], 24000.0f), 520.0f);
            }
            float amp = std::clamp(std::abs(snap.exhTailPress[b][15]) / 13000.0f, 0.0f, 1.0f);
            if (amp > 0.04f) {
                float sz = 14.0f + amp * 30.0f;
                r.addRect(tipX[b] - sz * 0.5f, tipY - sz * 0.3f, sz, sz,
                          { 0.98f, 0.60f, 0.20f, amp * 0.45f }, MatMode::SOFT_BLOOM);
            }
        }

        char thTxt[64];
        std::snprintf(thTxt, sizeof(thTxt), "EXHAUST GAS: %.0f C   |   HEADER METAL: %.0f C", snap.meanExhaustTempC, snap.maxHeaderWallTempC);
        r.addText(rect.x + 12.0f, rect.y + rect.h - 17.0f, thTxt, 0.86f, snap.maxHeaderWallTempC > 480.0 ? Color4{ 0.98f, 0.50f, 0.18f, 1.0f } : Color4{ 0.68f, 0.74f, 0.82f, 1.0f });
        r.addTextRight(rect.x + rect.w - 12.0f, rect.y + rect.h - 17.0f, "CYAN = SUCTION   |   AMBER = EXHAUST SHOCKWAVE", 0.82f, { 0.54f, 0.62f, 0.72f, 1.0f });
    }

    // ========================================================================
    // 4. ANGE-INSPIRED HEROIC ZOOMED BOXER PAIR (#1 & #4) SILHOUETTE CUTAWAY
    //    Sculpted End-On Crank Web + Solid H-Beam Rods + Solid Straight Ports!
    // ========================================================================
    static void drawZoomedBoxerPair(R& r, UiRect stage, const TelemetrySnapshot& snap,
                                    const EngineConfig& cfg, Color4 accent, float animTime) {
        r.addRect(stage.x, stage.y, stage.w, stage.h, COL_BG);
        float cx = stage.x + stage.w * 0.50f, cy = stage.y + stage.h * 0.48f;
        float pxPerM = std::min((stage.w * 0.44f) / 0.31f, (stage.h * 0.70f) / (static_cast<float>(cfg.bore) * 2.15f));
        float borePx = static_cast<float>(cfg.bore) * pxPerM;
        float rodPx = static_cast<float>(cfg.conrodLength) * pxPerM;
        float crankRadPx = static_cast<float>(cfg.crankRadius) * pxPerM;

        float bridgeHalfW = rodPx - crankRadPx + pxPerM * 0.010f;
        r.addRect(cx - bridgeHalfW, cy - borePx * 0.72f, bridgeHalfW * 2.0f, borePx * 1.44f, COL_BLOCK, MatMode::CAST_ALUMINUM);
        r.addRect(cx - bridgeHalfW, cy - borePx * 0.50f, bridgeHalfW * 2.0f, borePx * 1.00f, COL_CAVITY);
        r.addCircle(cx, cy, crankRadPx * 1.78f, COL_HEAD, 48);
        r.addCircle(cx, cy, crankRadPx * 1.48f, COL_CAVITY, 48);
        for (int b = 0; b < 6; ++b) {
            float a = static_cast<float>(b * TWO_PI / 6.0 + 0.52);
            drawBolt(r, cx + std::cos(a) * crankRadPx * 1.63f, cy + std::sin(a) * crankRadPx * 1.63f, 3.2f);
        }

        int pairIdx[2] = { 0, 3 };
        // Pass 1: Cylinder blocks, heads, solid straight vertical ports, bores, & combustion gas
        for (int side = 0; side < 2; ++side) {
            int ci = pairIdx[side];
            const auto& cv = snap.cyl[ci];
            float dir = (side == 0) ? -1.0f : +1.0f;
            float tdcX = cx + dir * (crankRadPx + rodPx), headX = tdcX + dir * (pxPerM * 0.036f);
            float sleeveInX = cx + dir * (rodPx - crankRadPx - pxPerM * 0.022f);
            float cylMinX = std::min(sleeveInX, headX), cylLen = std::abs(headX - sleeveInX);

            r.addRect(cylMinX, cy - borePx * 0.72f, cylLen, borePx * 1.44f, COL_BLOCK, MatMode::CAST_ALUMINUM);
            r.addRectOutline(cylMinX, cy - borePx * 0.72f, cylLen, borePx * 1.44f, 1.0f, COL_OUTLINE);
            r.addRect(cylMinX + 8.0f, cy - borePx * 0.65f, cylLen - 16.0f, borePx * 0.09f, COL_COOLANT);
            r.addRect(cylMinX + 8.0f, cy + borePx * 0.56f, cylLen - 16.0f, borePx * 0.09f, COL_COOLANT);

            float headW = pxPerM * 0.108f;
            float headBoxX = (side == 0) ? (headX - headW) : headX;
            r.addRect(headBoxX, cy - borePx * 0.80f, headW, borePx * 1.60f, COL_HEAD, MatMode::CAST_ALUMINUM);
            r.addRectOutline(headBoxX, cy - borePx * 0.80f, headW, borePx * 1.60f, 1.0f, COL_OUTLINE);
            r.addRect(headBoxX + (side == 0 ? 10.0f : 6.0f), cy - borePx * 0.66f, headW - 16.0f, borePx * 1.32f, COL_BG);
            float covX = (side == 0) ? (headBoxX - 5.0f) : (headBoxX + headW);
            r.addRect(covX, cy - borePx * 0.76f, 5.0f, borePx * 1.52f, accent);

            // 100% Solid Straight Vertical Intake (Top) & Exhaust (Bottom) Port Runners (ZERO curves!)
            float inCamY = cy - borePx * 0.34f, exCamY = cy + borePx * 0.34f;
            float portX = headX + dir * 12.0f;
            float inTopY = cy - borePx * 1.24f;
            float exBotY = cy + borePx * 1.24f;
            Color4 inPCol = R::pressureWaveColor(snap.intakePress[ci][1], 26000.0f);
            Color4 exPCol = R::pressureWaveColor(snap.exhPrimPress[ci][1], 42000.0f);

            drawSolidStraightPipe(r, portX, inCamY, portX, inTopY, borePx * 0.22f, inPCol, 300.0f);
            r.addRect(portX - borePx * 0.16f, inTopY - 6.0f, borePx * 0.32f, 7.0f, COL_CRANK_MAIN);
            float tbY = cy - borePx * 1.02f;
            float bAng = static_cast<float>(0.5 * PI * snap.throttleActual);
            r.addLine(portX - std::cos(bAng) * 11.0f, tbY - std::sin(bAng) * 11.0f,
                      portX + std::cos(bAng) * 11.0f, tbY + std::sin(bAng) * 11.0f, 3.2f, COL_EXHAUST);
            r.addCircle(portX, tbY, 2.8f, COL_PISTON, 10);

            drawSolidStraightPipe(r, portX, exCamY, portX, exBotY, borePx * 0.20f, exPCol, snap.exhPrimWallTemp[ci][1]);
            r.addRect(portX - borePx * 0.15f, exBotY - 1.0f, borePx * 0.30f, 7.0f, COL_CRANK_MAIN);

            float flameInt = std::clamp(static_cast<float>((cv.tempK - 450.0) / 2100.0) * static_cast<float>(0.35 + 0.65 * cv.burnedFrac), 0.0f, 1.0f);
            r.addRect(cylMinX + (side == 0 ? 5.0f : 0.0f), cy - borePx * 0.50f, cylLen - 5.0f, borePx, COL_BORE, MatMode::HONED_BORE, flameInt);

            float crownX = tdcX - dir * static_cast<float>(cv.pistonDispM) * pxPerM;
            float tempN = std::clamp(static_cast<float>((cv.tempK - 310.0) / 2300.0), 0.0f, 1.0f);
            float mist = (cv.intakeLiftM > 0.001) ? static_cast<float>(cv.intakeLiftM / cfg.intakeMaxLift) : 0.0f;
            float uHead = (side == 0) ? 0.0f : 1.0f, uCrown = 1.0f - uHead;
            r.addRect(std::min(headX, crownX), cy - borePx * 0.48f, std::max(5.0f, std::abs(headX - crownX)), borePx * 0.96f,
                      { tempN, static_cast<float>(cv.burnedFrac), cv.sparkFiring ? 1.0f : 0.0f, mist },
                      MatMode::COMBUSTION_FBM, static_cast<float>(ci) * 1.7f + animTime * 3.8f, uHead, 0.0f, uCrown, 1.0f);
        }

        // Pass 2: Draw Crankshaft Webs first (back throw #4 then front throw #1), then Conrods & Pistons cleanly on top!
        for (int s = 1; s >= 0; --s) {
            int ci = pairIdx[s];
            const auto& cv = snap.cyl[ci];
            double th = cv.thetaCycleDeg * DEG2RAD;
            float pinAng = (s == 0) ? static_cast<float>(PI - th) : static_cast<float>(th);
            drawEndOnCrankWeb(r, cx, cy, crankRadPx, pinAng, (s == 0) ? 1.0f : 0.72f);
        }

        for (int side = 0; side < 2; ++side) {
            int ci = pairIdx[side];
            const auto& cv = snap.cyl[ci];
            float dir = (side == 0) ? -1.0f : +1.0f;
            float tdcX = cx + dir * (crankRadPx + rodPx), headX = tdcX + dir * (pxPerM * 0.036f);
            float sleeveInX = cx + dir * (rodPx - crankRadPx - pxPerM * 0.022f);
            float cylMinX = std::min(sleeveInX, headX), cylLen = std::abs(headX - sleeveInX);
            float headW = pxPerM * 0.108f;
            float crownX = tdcX - dir * static_cast<float>(cv.pistonDispM) * pxPerM;
            float flameInt = std::clamp(static_cast<float>((cv.tempK - 450.0) / 2100.0) * static_cast<float>(0.35 + 0.65 * cv.burnedFrac), 0.0f, 1.0f);

            double th = cv.thetaCycleDeg * DEG2RAD;
            float pinX = cx + dir * crankRadPx * static_cast<float>(std::cos(th));
            float pinY = cy + crankRadPx * static_cast<float>(std::sin(th));
            float pistLen = pxPerM * 0.050f;
            float wristX = crownX - dir * (pistLen * 0.65f);
            if (ci == 0 && snap.health.failure == MechanicalHealth::Failure::Rod)
                drawBrokenRodSegment(r, pinX, pinY, wristX, cy, pxPerM * 0.0112f);
            else
                drawEndOnConrod(r, pinX, pinY, wristX, cy, pxPerM * 0.0112f, side == 1);
            drawSilhouettePiston(r, crownX, cy, -dir, 0.0f, borePx, pistLen, false, true, flameInt);

            drawSparkPlug(r, headX - dir * 2.0f, cy, headX + dir * (headW * 0.90f), cy, 1.15f, cv.sparkFiring, animTime);
            float inCamY = cy - borePx * 0.34f, exCamY = cy + borePx * 0.34f;
            float camX = headX + dir * (headW * 0.72f), camR = pxPerM * 0.014f;
            double camIn = (cv.thetaCycleDeg * 0.5 + snap.varioCamInDeg * 0.5) * DEG2RAD;
            double camEx = (cv.thetaCycleDeg * 0.5 + snap.varioCamExDeg * 0.5 + 1.9) * DEG2RAD;

            float inL = static_cast<float>(cv.intakeLiftM) * pxPerM * 1.45f;
            drawCamLobe(r, camX, inCamY, camR, static_cast<float>(camIn), COL_INTAKE);
            drawValveSpring(r, headX + dir * 6.0f, inCamY, headX + dir * (headW * 0.52f - inL), inCamY, 10.0f, 6);
            drawSilhouetteValve(r, headX + dir * (headW * 0.56f - inL), inCamY, headX - dir * inL, inCamY, 17.5f, 3.2f, false, true);

            float exL = static_cast<float>(cv.exhaustLiftM) * pxPerM * 1.45f;
            drawCamLobe(r, camX, exCamY, camR, static_cast<float>(camEx), COL_EXHAUST);
            drawValveSpring(r, headX + dir * 6.0f, exCamY, headX + dir * (headW * 0.52f - exL), exCamY, 9.5f, 6);
            drawSilhouetteValve(r, headX + dir * (headW * 0.56f - exL), exCamY, headX - dir * exL, exCamY, 15.5f, 3.2f, true, true);

            char i1[64], i2[64];
            std::snprintf(i1, sizeof(i1), "CYL #%d  |  %5.1f BAR  |  %.0f K", cfg.cylNumber[ci], cv.pressureBar, cv.tempK);
            std::snprintf(i2, sizeof(i2), "INTAKE: %.1f MM   EXHAUST: %.1f MM", cv.intakeLiftM * 1000.0, cv.exhaustLiftM * 1000.0);
            float lx = cylMinX + cylLen * 0.45f;
            r.addTextCentered(lx, stage.y + stage.h - 60.0f, i1, 0.94f, COL_PISTON);
            r.addTextCentered(lx, stage.y + stage.h - 42.0f, i2, 0.86f, COL_INTAKE);
        }

        // Main Crankshaft Snout & Center Bore
        r.addCircle(cx, cy, 16.0f, COL_BG, 24);
        r.addCircle(cx, cy, 13.5f, COL_CRANK_MAIN, 24);
        r.addCircle(cx, cy, 5.2f, COL_BG, 14);
        drawCutawayFaultOverlay(r, stage, cx - rodPx * 0.5f, cy, snap);
        r.addTextCentered(cx, stage.y + stage.h - 18.0f, "TRUE 180-DEGREE BOXER OPPOSITION: 0.000 N HORIZONTAL SHAKING FORCE", 0.92f, accent);
    }

    // ========================================================================
    // 5. ANGE-INSPIRED HEROIC ZOOMED VERTICAL DOHC CYLINDER #1 (2JZ / HAYABUSA)
    //    Sculpted End-On Crank Web + Solid H-Beam Rod + Solid Straight Ports!
    // ========================================================================
    static void drawZoomedInlineCylinder(R& r, UiRect stage, const TelemetrySnapshot& snap,
                                         const EngineConfig& cfg, Color4 accent, float animTime) {
        r.addRect(stage.x, stage.y, stage.w, stage.h, COL_BG);
        const auto& cv = snap.cyl[0];
        float cx = stage.x + stage.w * 0.44f;
        float pxPerM = (stage.h * 0.78f) / static_cast<float>(cfg.conrodLength + cfg.stroke * 2.20 + 0.085);
        float borePx = static_cast<float>(cfg.bore) * pxPerM;
        float rodPx = static_cast<float>(cfg.conrodLength) * pxPerM;
        float crankRadPx = static_cast<float>(cfg.crankRadius) * pxPerM;

        float crankY = stage.y + stage.h - crankRadPx * 1.80f - 18.0f;
        float tdcY = crankY - (crankRadPx + rodPx);
        float headY = tdcY - std::min(pxPerM * 0.030f, borePx * 0.36f);
        float sleeveBot = crankY - (rodPx - crankRadPx - std::min(pxPerM * 0.022f, borePx * 0.28f));
        float headH = std::min(pxPerM * 0.106f, borePx * 1.25f);
        bool isAirCooled = (cfg.layout == EngineLayout::ParallelTwin270 || cfg.layout == EngineLayout::SingleCyl);

        Color4 blkCol = thermalMetalTint(snap, COL_BLOCK);
        Color4 headCol = thermalMetalTint(snap, COL_HEAD);
        r.addRect(cx - borePx * 0.74f, headY, borePx * 1.48f, crankY - headY, blkCol, MatMode::CAST_ALUMINUM);
        r.addRectOutline(cx - borePx * 0.74f, headY, borePx * 1.48f, crankY - headY, 1.0f, COL_OUTLINE);
        r.addRect(cx - borePx * 0.50f, sleeveBot - 4.0f, borePx * 1.00f, crankY - sleeveBot + 4.0f, COL_CAVITY);
        r.addCircle(cx, crankY, crankRadPx * 1.72f, headCol, 48);
        r.addCircle(cx, crankY, crankRadPx * 1.44f, COL_CAVITY, 48);

        if (!isAirCooled) {
            r.addRect(cx - borePx * 0.66f, headY + 10.0f, borePx * 0.10f, sleeveBot - headY - 22.0f, COL_COOLANT);
            r.addRect(cx + borePx * 0.56f, headY + 10.0f, borePx * 0.10f, sleeveBot - headY - 22.0f, COL_COOLANT);
        } else {
            for (int f = 0; f < 9; ++f) {
                float fy = headY + 12.0f + (f / 8.0f) * (sleeveBot - headY - 24.0f);
                r.addRect(cx - borePx * 0.96f, fy - 2.0f, borePx * 0.22f, 4.0f, COL_CRANK_MAIN);
                r.addRect(cx + borePx * 0.74f, fy - 2.0f, borePx * 0.22f, 4.0f, COL_CRANK_MAIN);
            }
        }
        r.addRect(cx - borePx * 0.86f, headY - headH, borePx * 1.72f, headH, headCol, MatMode::CAST_ALUMINUM);
        r.addRectOutline(cx - borePx * 0.86f, headY - headH, borePx * 1.72f, headH, 1.0f, COL_OUTLINE);
        r.addRect(cx - borePx * 0.72f, headY - headH + 10.0f, borePx * 1.44f, headH - 18.0f, COL_BG);
        r.addRect(cx - borePx * 0.86f, headY - headH, borePx * 1.72f, 6.0f, accent);

        // Left: 100% Solid Straight Horizontal Intake Port + Brass Butterfly + Straight Injector! (ZERO curves!)
        float portY = headY - headH * 0.18f;
        float inEndX = cx - borePx * 2.15f;
        drawSolidStraightPipe(r, cx - borePx * 0.30f, portY, inEndX, portY, borePx * 0.30f,
                              R::pressureWaveColor(snap.intakePress[0][1], 36000.0f), 300.0f);
        r.addRect(inEndX - 8.0f, portY - borePx * 0.22f, 9.0f, borePx * 0.44f, COL_CRANK_MAIN);
        float tbX = cx - borePx * 1.68f;
        float bAng = static_cast<float>(0.5 * PI * (1.0 - snap.throttleActual));
        r.addLine(tbX - std::cos(bAng) * 14.0f, portY - std::sin(bAng) * 14.0f,
                  tbX + std::cos(bAng) * 14.0f, portY + std::sin(bAng) * 14.0f, 3.6f, COL_EXHAUST);
        r.addCircle(tbX, portY, 3.4f, COL_PISTON, 10);

        float injX = cx - borePx * 1.15f, injY = portY - borePx * 0.15f;
        drawTaperedBeam(r, injX - 14.0f, injY - 26.0f, 4.6f, injX, injY, 3.4f, COL_INTAKE);
        if (cv.intakeLiftM > 0.001) {
            float spray = static_cast<float>(std::clamp(cv.intakeLiftM / cfg.intakeMaxLift, 0.0, 1.0));
            drawTaperedBeam(r, injX + 2.0f, injY + 2.0f, 2.2f,
                            cx - borePx * 0.52f, portY + 4.0f, 13.0f,
                            { 0.46f, 0.84f, 0.96f, spray * 0.48f }, MatMode::SOFT_BLOOM);
        }
        const char* inPortLbl = cfg.hasTurbo ? "BOOST INTAKE PORT"
                              : (cfg.id == EngineId::MarutiSwift_K12N) ? "48MM DUALJET PORT"
                              : (cfg.id == EngineId::RoyalEnfield_650) ? "34MM BOSCH TB"
                              : (cfg.id == EngineId::HeroSplendor_100) ? "18.5MM KEIHIN FI" : "43MM ITB INTAKE";
        const char* exPortLbl = cfg.hasTurbo ? "TO CT12B TURBINE"
                              : (cfg.id == EngineId::MarutiSwift_K12N) ? "4-2-1 HEADER"
                              : (cfg.id == EngineId::RoyalEnfield_650) ? "CHROME TWIN HEADER"
                              : (cfg.id == EngineId::HeroSplendor_100) ? "CHROME SINGLE PIPE" : "TITANIUM HEADER";
        r.addTextCentered(inEndX + 16.0f, portY - borePx * 0.64f, inPortLbl, 0.80f, COL_INTAKE);

        // Right: 100% Solid Straight Horizontal Exhaust Port! (ZERO curves!)
        float exEndX = cx + borePx * 2.05f;
        drawSolidStraightPipe(r, cx + borePx * 0.30f, portY, exEndX, portY, borePx * 0.28f,
                              R::pressureWaveColor(snap.exhPrimPress[0][1], 44000.0f), snap.exhPrimWallTemp[0][1]);
        r.addRect(exEndX - 4.0f, portY - borePx * 0.20f, 8.0f, borePx * 0.40f, COL_CRANK_MAIN);
        r.addTextCentered(cx + borePx * 1.50f, portY - borePx * 0.34f, exPortLbl, 0.82f, COL_EXHAUST);

        // Deep Matte Cylinder Bore + Smooth Translucent Combustion Glow
        float flameInt = std::clamp(static_cast<float>((cv.tempK - 450.0) / 2100.0) * static_cast<float>(0.35 + 0.65 * cv.burnedFrac), 0.0f, 1.0f);
        drawQuad4(r,
                  cx - borePx * 0.50f, headY + 4.0f, 0.0f, 0.0f,
                  cx + borePx * 0.50f, headY + 4.0f, 0.0f, 1.0f,
                  cx + borePx * 0.50f, sleeveBot,    1.0f, 1.0f,
                  cx - borePx * 0.50f, sleeveBot,    1.0f, 0.0f,
                  COL_BORE, MatMode::HONED_BORE, flameInt);

        float crownY = tdcY + static_cast<float>(cv.pistonDispM) * pxPerM;
        float chH = std::max(5.0f, crownY - headY - 4.0f);
        float tempN = std::clamp(static_cast<float>((cv.tempK - 310.0) / 2300.0), 0.0f, 1.0f);
        float mist = (cv.intakeLiftM > 0.001) ? static_cast<float>(cv.intakeLiftM / cfg.intakeMaxLift) : 0.0f;
        drawQuad4(r,
                  cx - borePx * 0.48f, headY + 4.0f,       0.0f, 0.0f,
                  cx + borePx * 0.48f, headY + 4.0f,       0.0f, 1.0f,
                  cx + borePx * 0.48f, headY + 4.0f + chH, 1.0f, 1.0f,
                  cx - borePx * 0.48f, headY + 4.0f + chH, 1.0f, 0.0f,
                  { tempN, static_cast<float>(cv.burnedFrac), cv.sparkFiring ? 1.0f : 0.0f, mist },
                  MatMode::COMBUSTION_FBM, animTime * 3.8f);

        // Authentic Sculpted End-On Crank Web + Solid Forged H-Beam Rod + Crisp Piston!
        double th = cv.thetaCycleDeg * DEG2RAD;
        drawEndOnCrankWeb(r, cx, crankY, crankRadPx, static_cast<float>(th - PI * 0.5), 1.0f);
        float pinX = cx + crankRadPx * static_cast<float>(std::sin(th));
        float pinY = crankY - crankRadPx * static_cast<float>(std::cos(th));
        float pistLen = std::min(pxPerM * 0.050f, borePx * 0.58f);
        float wristY = crownY + pistLen * 0.65f;
        if (snap.health.failure == MechanicalHealth::Failure::Rod)
            drawBrokenRodSegment(r, pinX, pinY, cx, wristY, std::min(pxPerM * 0.0112f, borePx * 0.135f));
        else
            drawEndOnConrod(r, pinX, pinY, cx, wristY, std::min(pxPerM * 0.0112f, borePx * 0.135f), false);
        drawSilhouettePiston(r, cx, crownY, 0.0f, 1.0f, borePx, pistLen, cfg.hasTurbo, !cfg.hasTurbo, flameInt);
        r.addCircle(cx, crankY, 16.0f, COL_BG, 24);
        r.addCircle(cx, crankY, 13.5f, COL_CRANK_MAIN, 24);
        r.addCircle(cx, crankY, 5.2f, COL_BG, 14);
        drawCutawayFaultOverlay(r, stage, cx, (headY + crankY) * 0.5f, snap);

        // Overhead Spark Plug + Rotating Egg Cams + Circular Roller Followers + Tulip Valves!
        drawSparkPlug(r, cx, headY + 4.0f, cx, headY - headH * 0.90f, 1.15f, cv.sparkFiring, animTime);
        float camY = headY - headH * 0.72f, camR = std::min(pxPerM * 0.014f, borePx * 0.16f);
        float inX = cx - borePx * 0.30f, exX = cx + borePx * 0.30f;
        double camIn = (cv.thetaCycleDeg * 0.5) * DEG2RAD, camEx = (cv.thetaCycleDeg * 0.5 + 1.9) * DEG2RAD;

        float inL = static_cast<float>(cv.intakeLiftM) * pxPerM * 1.6f;
        drawCamLobe(r, inX, camY, camR, static_cast<float>(camIn), COL_INTAKE);
        drawValveSpring(r, inX, headY - 4.0f, inX, headY - headH * 0.50f + inL, 9.5f, 6);
        drawSilhouetteValve(r, inX, headY - headH * 0.54f + inL, inX, headY + 4.0f + inL, 17.5f, 3.0f, false, true);

        float exL = static_cast<float>(cv.exhaustLiftM) * pxPerM * 1.6f;
        drawCamLobe(r, exX, camY, camR, static_cast<float>(camEx), COL_EXHAUST);
        drawValveSpring(r, exX, headY - 4.0f, exX, headY - headH * 0.50f + exL, 9.0f, 6);
        drawSilhouetteValve(r, exX, headY - headH * 0.54f + exL, exX, headY + 4.0f + exL, 15.5f, 3.0f, true, true);

        UiRect infoR{ cx + borePx * 1.02f, headY + 42.0f, std::max(210.0f, (stage.x + stage.w) - (cx + borePx * 1.02f) - 12.0f), 192.0f };
        r.addCard(infoR, { 0.055f, 0.063f, 0.074f, 0.96f }, COL_OUTLINE);
        float tx = infoR.x + 14.0f, ty = infoR.y + 14.0f;
        char buf[64];
        r.addText(tx, ty, "CYLINDER #1 LIVE", 1.12f, accent); ty += 28.0f;
        std::snprintf(buf, sizeof(buf), "PRESSURE : %6.1f BAR", cv.pressureBar); r.addText(tx, ty, buf, 1.00f, COL_PISTON); ty += 24.0f;
        std::snprintf(buf, sizeof(buf), "GAS TEMP : %6.0f K", cv.tempK);         r.addText(tx, ty, buf, 1.00f, COL_EXHAUST); ty += 24.0f;
        std::snprintf(buf, sizeof(buf), "INTAKE   : %6.1f MM", cv.intakeLiftM * 1000.0);  r.addText(tx, ty, buf, 1.00f, COL_INTAKE); ty += 24.0f;
        std::snprintf(buf, sizeof(buf), "EXHAUST  : %6.1f MM", cv.exhaustLiftM * 1000.0); r.addText(tx, ty, buf, 1.00f, { 0.98f, 0.52f, 0.24f, 1.0f }); ty += 24.0f;
        std::snprintf(buf, sizeof(buf), "CRANK CA : %6.1f~", cv.thetaCycleDeg);  r.addText(tx, ty, buf, 1.00f, { 0.72f, 0.78f, 0.86f, 1.0f });
    }

    // ========================================================================
    // 6. TRUE 90-DEGREE V8 CROSS-SECTION CUTAWAY (#1 LEFT -45~ & #2 RIGHT +45~)
    //    Both HEMI Cylinders Sharing 1 Cross-Plane Crankpin + Valley Twin-Screw!
    // ========================================================================
    static void drawZoomedV8Pair(R& r, UiRect stage, const TelemetrySnapshot& snap,
                                 const EngineConfig& cfg, Color4 accent, float animTime) {
        r.addRect(stage.x, stage.y, stage.w, stage.h, COL_BG);
        float cx = stage.x + stage.w * 0.50f;
        float cy = stage.y + stage.h * 0.74f;
        float pxPerM = std::min((stage.w * 0.44f) / 0.34f, (stage.h * 0.68f) / static_cast<float>(cfg.conrodLength + cfg.stroke * 2.1f));
        float borePx = static_cast<float>(cfg.bore) * pxPerM;
        float rodPx = static_cast<float>(cfg.conrodLength) * pxPerM;
        float crankRadPx = static_cast<float>(cfg.crankRadius) * pxPerM;

        // Deep V8 Cast-Iron Crankcase Saddle (with live thermal tint!)
        Color4 blkCol = thermalMetalTint(snap, COL_BLOCK);
        Color4 headCol = thermalMetalTint(snap, COL_HEAD);
        r.addCircle(cx, cy, crankRadPx * 1.92f, headCol, 48);
        r.addCircle(cx, cy, crankRadPx * 1.56f, COL_CAVITY, 48);

        // Two Banks at EXACT 90-Degree V-Angle: Left (-45 deg) = Cyl #1 (idx 0), Right (+45 deg) = Cyl #2 (idx 4)
        constexpr float INV_SQRT2 = 0.70710678f;
        const int pairIdx[2] = { 0, 4 };
        const float ax[2] = { -INV_SQRT2, +INV_SQRT2 };
        const float ay[2] = { -INV_SQRT2, -INV_SQRT2 };

        // Pass 1: Twin Angled 90-deg Cylinder Barrels, HEMI Heads, Straight Exhaust Ports, Bores & Combustion Gas
        for (int side = 0; side < 2; ++side) {
            int ci = pairIdx[side];
            const auto& cv = snap.cyl[ci];
            float ux = ax[side], uy = ay[side];
            float nx = -uy, ny = ux;

            float sleeveIn = rodPx - crankRadPx - pxPerM * 0.018f;
            float tdcD = crankRadPx + rodPx;
            float headD = tdcD + pxPerM * 0.032f;
            float headH = pxPerM * 0.088f;

            drawTaperedBeam(r, cx + ux * sleeveIn, cy + uy * sleeveIn, borePx * 0.72f,
                            cx + ux * headD, cy + uy * headD, borePx * 0.72f, blkCol);
            drawTaperedBeam(r, cx + ux * headD, cy + uy * headD, borePx * 0.78f,
                            cx + ux * (headD + headH), cy + uy * (headD + headH), borePx * 0.78f, headCol);
            drawTaperedBeam(r, cx + ux * (headD + headH), cy + uy * (headD + headH), borePx * 0.76f,
                            cx + ux * (headD + headH + 7.0f), cy + uy * (headD + headH + 7.0f), borePx * 0.76f, { 0.92f, 0.24f, 0.16f, 1.0f });

            float crownD = tdcD - static_cast<float>(cv.pistonDispM) * pxPerM;
            drawTaperedBeam(r, cx + ux * sleeveIn, cy + uy * sleeveIn, borePx * 0.50f,
                            cx + ux * headD, cy + uy * headD, borePx * 0.50f, COL_BORE);

            float tempN = std::clamp(static_cast<float>((cv.tempK - 310.0) / 2300.0), 0.0f, 1.0f);
            float mist = (cv.intakeLiftM > 0.001) ? static_cast<float>(cv.intakeLiftM / cfg.intakeMaxLift) : 0.0f;
            float hx0 = cx + ux * headD, hy0 = cy + uy * headD;
            float px0 = cx + ux * std::min(crownD, headD - 5.0f), py0 = cy + uy * std::min(crownD, headD - 5.0f);
            drawQuad4(r,
                      hx0 - nx * borePx * 0.48f, hy0 - ny * borePx * 0.48f, 0.0f, 0.0f,
                      hx0 + nx * borePx * 0.48f, hy0 + ny * borePx * 0.48f, 0.0f, 1.0f,
                      px0 + nx * borePx * 0.48f, py0 + ny * borePx * 0.48f, 1.0f, 1.0f,
                      px0 - nx * borePx * 0.48f, py0 - ny * borePx * 0.48f, 1.0f, 0.0f,
                      { tempN, static_cast<float>(cv.burnedFrac), cv.sparkFiring ? 1.0f : 0.0f, mist },
                      MatMode::COMBUSTION_FBM, static_cast<float>(ci) * 1.7f + animTime * 3.8f);

            float outSign = (side == 0) ? -1.0f : +1.0f;
            float exPortX = cx + ux * (headD + headH * 0.25f) + outSign * borePx * 0.45f;
            float exPortY = cy + uy * (headD + headH * 0.25f);
            drawSolidStraightPipe(r, exPortX, exPortY, exPortX + outSign * borePx * 1.05f, exPortY, borePx * 0.24f,
                                  R::pressureWaveColor(snap.exhPrimPress[ci][1], 48000.0f), snap.exhPrimWallTemp[ci][1]);

            float inSide = (side == 0) ? +1.0f : -1.0f;
            float inL = static_cast<float>(cv.intakeLiftM) * pxPerM * 1.4f;
            float exL = static_cast<float>(cv.exhaustLiftM) * pxPerM * 1.4f;
            float ivOff = inSide * borePx * 0.22f, evOff = -inSide * borePx * 0.22f;
            drawSolidStraightPipe(r, cx + (side == 0 ? -24.0f : 24.0f), stage.y + stage.h * 0.30f,
                                  hx0 + nx * ivOff + ux * headH * 0.30f, hy0 + ny * ivOff + uy * headH * 0.30f,
                                  borePx * 0.24f, R::pressureWaveColor(snap.intakePress[ci][1], 55000.0f), 315.0f);

            drawSparkPlug(r, hx0, hy0, cx + ux * (headD + headH * 0.92f), cy + uy * (headD + headH * 0.92f), 1.05f, cv.sparkFiring, animTime);
            drawSilhouetteValve(r, hx0 + nx * ivOff + ux * (headH * 0.65f - inL), hy0 + ny * ivOff + uy * (headH * 0.65f - inL),
                                hx0 + nx * ivOff - ux * inL, hy0 + ny * ivOff - uy * inL, 14.0f, 2.8f, false);
            drawSilhouetteValve(r, hx0 + nx * evOff + ux * (headH * 0.65f - exL), hy0 + ny * evOff + uy * (headH * 0.65f - exL),
                                hx0 + nx * evOff - ux * exL, hy0 + ny * evOff - uy * exL, 12.0f, 2.8f, true);
        }

        // Top Valley IHI 2.38L / 2.70L Twin-Screw Supercharger Perched Right Inside the 90-deg V!
        float scX = cx, scY = stage.y + stage.h * 0.21f;
        float rotR = std::min(borePx * 0.30f, 26.0f);
        float sep  = rotR * 1.48f;
        // Serpentine drive belt from crank pulley to blower pulley (hidden immediately when snapped!)
        if (!snap.health.snapped) {
            r.addLine(cx - 13.0f, cy, scX - sep * 0.5f - rotR * 0.45f, scY + rotR * 0.85f, 3.0f, { 0.32f, 0.36f, 0.44f, 0.92f });
            r.addLine(cx + 13.0f, cy, scX + sep * 0.5f + rotR * 0.45f, scY + rotR * 0.85f, 3.0f, { 0.32f, 0.36f, 0.44f, 0.92f });
        }
        r.addRect(scX - sep * 0.5f - rotR - 14.0f, scY - rotR - 12.0f, sep + rotR * 2.0f + 28.0f, rotR * 2.0f + 26.0f, headCol, MatMode::CAST_ALUMINUM);
        r.addRectOutline(scX - sep * 0.5f - rotR - 14.0f, scY - rotR - 12.0f, sep + rotR * 2.0f + 28.0f, rotR * 2.0f + 26.0f, 1.4f, snap.health.snapped ? Color4{ 1.0f, 0.30f, 0.18f, 1.0f } : accent);
        r.addCircle(scX - sep * 0.5f, scY, rotR + 3.0f, COL_CAVITY, 28);
        r.addCircle(scX + sep * 0.5f, scY, rotR + 3.0f, COL_CAVITY, 28);
        float fAng = -static_cast<float>(snap.turboAngleRad) + 0.314f;
        float mAng = static_cast<float>(snap.turboAngleRad) * (5.0f / 3.0f);
        drawTwinScrewRotor(r, scX - sep * 0.5f, scY, rotR, mAng, 3, { 0.84f, 0.88f, 0.94f, 1.0f });
        drawTwinScrewRotor(r, scX + sep * 0.5f, scY, rotR, fAng, 5, accent);
        const char* zoomScHdr = snap.health.snapped
            ? "SUPERCHARGER BELT BROKEN (NA FALLBACK)"
            : (snap.highBoostMode ? "IHI 2.70L REDEYE TWIN-SCREW" : "IHI 2.38L TWIN-SCREW SUPERCHARGER");
        r.addTextCentered(scX, scY - rotR - 26.0f, zoomScHdr, 0.88f, snap.health.snapped ? Color4{ 1.0f, 0.36f, 0.20f, 1.0f } : accent);

        // Pass 2: EXACT Shared Cross-Plane V8 Crankpin (th1=0 -> Left TDC, th1=270 -> Right TDC!) + Twin Conrods + Pistons!
        double th1 = snap.cyl[0].thetaCycleDeg * DEG2RAD;
        float pinAng = static_cast<float>(-0.75 * PI - th1);
        drawEndOnCrankWeb(r, cx, cy, crankRadPx, pinAng, 1.0f);
        float pinX = cx + crankRadPx * std::cos(pinAng);
        float pinY = cy + crankRadPx * std::sin(pinAng);

        for (int side = 0; side < 2; ++side) {
            int ci = pairIdx[side];
            const auto& cv = snap.cyl[ci];
            float ux = ax[side], uy = ay[side];
            float tdcD = crankRadPx + rodPx;
            float crownD = tdcD - static_cast<float>(cv.pistonDispM) * pxPerM;
            float pistLen = pxPerM * 0.048f;
            float wristD = crownD - pistLen * 0.65f;
            float flameInt = std::clamp(static_cast<float>((cv.tempK - 450.0) / 2100.0) * static_cast<float>(0.35 + 0.65 * cv.burnedFrac), 0.0f, 1.0f);
            if (ci == 0 && snap.health.failure == MechanicalHealth::Failure::Rod)
                drawBrokenRodSegment(r, pinX, pinY, cx + ux * wristD, cy + uy * wristD, pxPerM * 0.0108f);
            else
                drawEndOnConrod(r, pinX, pinY, cx + ux * wristD, cy + uy * wristD, pxPerM * 0.0108f, side == 1);
            drawSilhouettePiston(r, cx + ux * crownD, cy + uy * crownD, -ux, -uy, borePx, pistLen, true, false, flameInt);

            char i1[64];
            std::snprintf(i1, sizeof(i1), "CYL #%d  |  %5.1f BAR  |  %.0f K", cfg.cylNumber[ci], cv.pressureBar, cv.tempK);
            float lx = (side == 0) ? (stage.x + stage.w * 0.22f) : (stage.x + stage.w * 0.78f);
            r.addTextCentered(lx, stage.y + stage.h - 46.0f, i1, 0.90f, COL_PISTON);
        }

        r.addCircle(cx, cy, 15.0f, COL_BG, 24);
        r.addCircle(cx, cy, 12.5f, COL_CRANK_MAIN, 24);
        r.addCircle(cx, cy, 4.8f, COL_BG, 14);
        drawCutawayFaultOverlay(r, stage, cx - borePx * 0.85f, cy - borePx * 0.85f, snap);
        r.addTextCentered(cx, stage.y + stage.h - 18.0f, "90-DEGREE CROSS-PLANE HEMI V8  |  SHARED CRANKPIN (#1 & #2)  |  VALLEY TWIN-SCREW BLOWER", 0.88f, accent);
    }

    // ========================================================================
    // 7. TRUE 60-DEGREE V12 CROSS-SECTION CUTAWAY (#1 LEFT -30~ & #7 RIGHT +30~)
    //    Both L539 Cylinders Sharing Crankpin #1 + Valley 3-Stage VIS Plenum + DOHC Ti Valves!
    // ========================================================================
    static void drawZoomedV12Pair(R& r, UiRect stage, const TelemetrySnapshot& snap,
                                  const EngineConfig& cfg, Color4 accent, float animTime) {
        r.addRect(stage.x, stage.y, stage.w, stage.h, COL_BG);
        float cx = stage.x + stage.w * 0.50f;
        float cy = stage.y + stage.h * 0.77f;
        float pxPerM = std::min((stage.w * 0.44f) / 0.30f, (stage.h * 0.66f) / static_cast<float>(cfg.conrodLength + cfg.stroke * 2.25));
        float borePx = static_cast<float>(cfg.bore) * pxPerM;
        float rodPx = static_cast<float>(cfg.conrodLength) * pxPerM;
        float crankRadPx = static_cast<float>(cfg.crankRadius) * pxPerM;

        Color4 blkCol = thermalMetalTint(snap, COL_BLOCK);
        Color4 headCol = thermalMetalTint(snap, COL_HEAD);
        r.addCircle(cx, cy, crankRadPx * 1.95f, headCol, 48);
        r.addCircle(cx, cy, crankRadPx * 1.56f, COL_CAVITY, 48);

        // Two Banks at EXACT 60-Degree V-Angle: Left (-30 deg) = Cyl #1 (idx 0), Right (+30 deg) = Cyl #7 (idx 6)
        constexpr float SIN30 = 0.50000000f;
        constexpr float COS30 = 0.86602540f;
        const int pairIdx[2] = { 0, 6 };
        const float ax[2] = { -SIN30, +SIN30 };
        const float ay[2] = { -COS30, -COS30 };

        for (int side = 0; side < 2; ++side) {
            int ci = pairIdx[side];
            const auto& cv = snap.cyl[ci];
            float ux = ax[side], uy = ay[side];
            float nx = -uy, ny = ux;

            float sleeveIn = rodPx - crankRadPx - pxPerM * 0.016f;
            float tdcD = crankRadPx + rodPx;
            float headD = tdcD + pxPerM * 0.030f;
            float headH = pxPerM * 0.082f;

            drawTaperedBeam(r, cx + ux * sleeveIn, cy + uy * sleeveIn, borePx * 0.70f,
                            cx + ux * headD, cy + uy * headD, borePx * 0.70f, blkCol);
            drawTaperedBeam(r, cx + ux * headD, cy + uy * headD, borePx * 0.76f,
                            cx + ux * (headD + headH), cy + uy * (headD + headH), borePx * 0.76f, headCol);
            drawTaperedBeam(r, cx + ux * (headD + headH), cy + uy * (headD + headH), borePx * 0.74f,
                            cx + ux * (headD + headH + 6.0f), cy + uy * (headD + headH + 6.0f), borePx * 0.74f, accent);

            float crownD = tdcD - static_cast<float>(cv.pistonDispM) * pxPerM;
            drawTaperedBeam(r, cx + ux * sleeveIn, cy + uy * sleeveIn, borePx * 0.49f,
                            cx + ux * headD, cy + uy * headD, borePx * 0.49f, COL_BORE);

            float tempN = std::clamp(static_cast<float>((cv.tempK - 310.0) / 2300.0), 0.0f, 1.0f);
            float mist = (cv.intakeLiftM > 0.001) ? static_cast<float>(cv.intakeLiftM / cfg.intakeMaxLift) : 0.0f;
            float hx0 = cx + ux * headD, hy0 = cy + uy * headD;
            float px0 = cx + ux * std::min(crownD, headD - 5.0f), py0 = cy + uy * std::min(crownD, headD - 5.0f);
            drawQuad4(r,
                      hx0 - nx * borePx * 0.47f, hy0 - ny * borePx * 0.47f, 0.0f, 0.0f,
                      hx0 + nx * borePx * 0.47f, hy0 + ny * borePx * 0.47f, 0.0f, 1.0f,
                      px0 + nx * borePx * 0.47f, py0 + ny * borePx * 0.47f, 1.0f, 1.0f,
                      px0 - nx * borePx * 0.47f, py0 - ny * borePx * 0.47f, 1.0f, 0.0f,
                      { tempN, static_cast<float>(cv.burnedFrac), cv.sparkFiring ? 1.0f : 0.0f, mist },
                      MatMode::COMBUSTION_FBM, static_cast<float>(ci) * 1.7f + animTime * 3.8f);

            // Outer Titanium Exhaust Header Port
            float outSign = (side == 0) ? -1.0f : +1.0f;
            float exPortX = cx + ux * (headD + headH * 0.28f) + outSign * borePx * 0.44f;
            float exPortY = cy + uy * (headD + headH * 0.28f);
            drawSolidStraightPipe(r, exPortX, exPortY, exPortX + outSign * borePx * 1.15f, exPortY + 8.0f, borePx * 0.22f,
                                  R::pressureWaveColor(snap.exhPrimPress[ci][1], 46000.0f), snap.exhPrimWallTemp[ci][1]);

            // Inner V-Valley Magnesium VIS Intake Runner + DOHC Titanium Valves + Dual Cam Lobes
            float inSide = (side == 0) ? +1.0f : -1.0f;
            float inL = static_cast<float>(cv.intakeLiftM) * pxPerM * 1.45f;
            float exL = static_cast<float>(cv.exhaustLiftM) * pxPerM * 1.45f;
            float ivOff = inSide * borePx * 0.22f, evOff = -inSide * borePx * 0.22f;
            drawSolidStraightPipe(r, cx + (side == 0 ? -24.0f : 24.0f), stage.y + 43.0f,
                                  hx0 + nx * ivOff + ux * headH * 0.30f, hy0 + ny * ivOff + uy * headH * 0.30f,
                                  borePx * 0.22f, R::pressureWaveColor(snap.intakePress[ci][1], 36000.0f), 305.0f);

            drawSparkPlug(r, hx0, hy0, cx + ux * (headD + headH * 0.90f), cy + uy * (headD + headH * 0.90f), 0.95f, cv.sparkFiring, animTime);
            drawSilhouetteValve(r, hx0 + nx * ivOff + ux * (headH * 0.62f - inL), hy0 + ny * ivOff + uy * (headH * 0.62f - inL),
                                hx0 + nx * ivOff - ux * inL, hy0 + ny * ivOff - uy * inL, 12.0f, 2.5f, false);
            drawSilhouetteValve(r, hx0 + nx * evOff + ux * (headH * 0.62f - exL), hy0 + ny * evOff + uy * (headH * 0.62f - exL),
                                hx0 + nx * evOff - ux * exL, hy0 + ny * evOff - uy * exL, 10.5f, 2.5f, true);

            double camIn = (cv.thetaCycleDeg * 0.5 + snap.varioCamInDeg * 0.5) * DEG2RAD;
            double camEx = (cv.thetaCycleDeg * 0.5 + snap.varioCamExDeg * 0.5 + 1.9) * DEG2RAD;
            float camR = std::max(5.5f, borePx * 0.14f);
            drawCamLobe(r, hx0 + nx * ivOff + ux * (headH * 0.78f), hy0 + ny * ivOff + uy * (headH * 0.78f), camR, static_cast<float>(camIn), COL_INTAKE);
            drawCamLobe(r, hx0 + nx * evOff + ux * (headH * 0.78f), hy0 + ny * evOff + uy * (headH * 0.78f), camR, static_cast<float>(camEx), COL_EXHAUST);
        }

        // Top Center V-Valley Cast-Magnesium 3-Stage VIS Plenum Box
        float plW = std::clamp(borePx * 1.95f, 128.0f, 178.0f), plH = 34.0f;
        float plX = cx - plW * 0.5f, plY = stage.y + 10.0f;
        r.addRect(plX, plY, plW, plH, { 0.105f, 0.122f, 0.145f, 1.0f }, MatMode::CARBON_FIBER);
        r.addRectOutline(plX, plY, plW, plH, 1.4f, accent);
        r.addTextCentered(cx, plY + 6.0f, "L539 3-STAGE VIS", 0.74f, accent);
        char vTxt[32]; std::snprintf(vTxt, sizeof(vTxt), "FLAPS: %s / %s",
                                     snap.resFlap1Open > 0.5f ? "OPEN" : "CLSD", snap.resFlap2Open > 0.5f ? "OPEN" : "CLSD");
        r.addTextCentered(cx, plY + 19.0f, vTxt, 0.64f, COL_INTAKE);

        // Exact Shared 60-Degree V12 Crankpin (#1 @ -120 deg, #7 @ -60 deg -> th1=60 hits #7 TDC!)
        double th1 = snap.cyl[0].thetaCycleDeg * DEG2RAD;
        float pinAng = static_cast<float>(-2.0 * PI / 3.0 + th1);
        drawEndOnCrankWeb(r, cx, cy, crankRadPx, pinAng, 1.0f);
        float pinX = cx + crankRadPx * std::cos(pinAng);
        float pinY = cy + crankRadPx * std::sin(pinAng);

        for (int side = 0; side < 2; ++side) {
            int ci = pairIdx[side];
            const auto& cv = snap.cyl[ci];
            float ux = ax[side], uy = ay[side];
            float tdcD = crankRadPx + rodPx;
            float crownD = tdcD - static_cast<float>(cv.pistonDispM) * pxPerM;
            float pistLen = pxPerM * 0.044f;
            float wristD = crownD - pistLen * 0.65f;
            float flameInt = std::clamp(static_cast<float>((cv.tempK - 450.0) / 2100.0) * static_cast<float>(0.35 + 0.65 * cv.burnedFrac), 0.0f, 1.0f);
            if (ci == 0 && snap.health.failure == MechanicalHealth::Failure::Rod)
                drawBrokenRodSegment(r, pinX, pinY, cx + ux * wristD, cy + uy * wristD, pxPerM * 0.0102f);
            else
                drawEndOnConrod(r, pinX, pinY, cx + ux * wristD, cy + uy * wristD, pxPerM * 0.0102f, side == 1);
            drawSilhouettePiston(r, cx + ux * crownD, cy + uy * crownD, -ux, -uy, borePx * 0.96f, pistLen, false, true, flameInt);

            char i1[64];
            std::snprintf(i1, sizeof(i1), "CYL #%d  |  %5.1f BAR  |  %.0f K", cfg.cylNumber[ci], cv.pressureBar, cv.tempK);
            float lx = (side == 0) ? (stage.x + stage.w * 0.22f) : (stage.x + stage.w * 0.78f);
            r.addTextCentered(lx, stage.y + stage.h - 44.0f, i1, 0.88f, COL_PISTON);
        }

        r.addCircle(cx, cy, 14.0f, COL_BG, 24);
        r.addCircle(cx, cy, 11.5f, COL_CRANK_MAIN, 24);
        r.addCircle(cx, cy, 4.4f, COL_BG, 14);
        drawCutawayFaultOverlay(r, stage, cx - borePx * 0.75f, cy - borePx * 0.85f, snap);
        r.addTextCentered(cx, stage.y + stage.h - 18.0f, "60-DEGREE EVEN-FIRE L539 V12  |  SHARED CRANKPIN (#1 & #7)  |  0.000 N PRIMARY & SECONDARY BALANCE", 0.84f, accent);
    }
};

} // namespace gt3
