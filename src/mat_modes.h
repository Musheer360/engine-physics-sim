#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include "engine_physics.h"

namespace gt3 {

struct Color4 {
    float r, g, b, a;
};

struct UiRect {
    float x, y, w, h;
    bool contains(float px, float py) const noexcept {
        return px >= x && px <= x + w && py >= y && py <= y + h;
    }
};

// Shader material modes executed in HLSL 5.0 PS_Geom on Intel Xe-LPG
namespace MatMode {
    constexpr float UI_FLAT          = 0.0f; // Crisp UI panels, gauges, graphs
    constexpr float CAST_ALUMINUM    = 1.0f; // Sand-cast Al block/head with micro-grain + studio lighting
    constexpr float MACHINED_PBR     = 2.0f; // CNC billet/forged titanium/chrome with GGX specular & env reflection
    constexpr float HONED_BORE       = 3.0f; // 45-deg crosshatch cylinder bore wall + live flame reflection
    constexpr float COMBUSTION_FBM   = 4.0f; // Volumetric fBM turbulent plasma flame / fuel mist / spark arc
    constexpr float PIPE_TIG_GLOW    = 5.0f; // 3D cylindrical pipe + TIG heat rings + Planck blackbody glow + wave
    constexpr float TURBO_SNAIL      = 6.0f; // Analytical logarithmic snail scroll + 3D swept spinning impeller + blur
    constexpr float SOFT_BLOOM       = 7.0f; // Radial volumetric glow / ambient shadow / spark & BOV jet bloom
    constexpr float COOLANT_JACKET   = 8.0f; // Translucent recessed cutaway coolant passage / finned intercooler
    constexpr float CARBON_FIBER     = 9.0f; // 2x2 diagonal twill woven motorsport carbon fiber + clearcoat
    constexpr float FORGED_STEEL     = 10.0f;// Seamless shot-peened 4340 forged billet crankshaft counterweight steel
}

} // namespace gt3
