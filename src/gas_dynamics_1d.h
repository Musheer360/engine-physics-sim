#pragma once
#include <immintrin.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include "engine_spec.h"

namespace gt3 {

// ============================================================================
// AVX2 + FMA3 Accelerated 1D Acoustic-Convective Gas Dynamics Pipe Segment
// Staggered grid:
//   - N cell-centered gauge pressures p[0..N-1] (Pa relative to P_atm)
//   - N+1 face-centered gas velocities u[0..N] (m/s), u[0]=inlet, u[N]=outlet
//   - N cell-centered gas temperatures T[0..N-1] (K) & pipe wall temp Twall[0..N-1] (K)
// N must be a multiple of 8 (16 or 24) for 256-bit AVX2 vector updates.
// ============================================================================
template <int N>
struct alignas(32) AcousticPipe {
    static_assert(N % 8 == 0 && N >= 8, "Pipe cell count N must be a multiple of 8 for AVX2");

    alignas(32) float p[N + 8]{};       // gauge pressure (Pa) - padded for safe AVX2 unaligned neighbor load
    alignas(32) float u[N + 8]{};       // face velocity (m/s), valid indices 0..N
    alignas(32) float T[N + 8]{};       // local gas temperature (K)
    alignas(32) float Twall[N + 8]{};   // pipe metal wall temperature (K)
    alignas(32) float c2[N + 8]{};      // local speed of sound squared c^2 = gamma*R*T (m^2/s^2)
    alignas(32) float invRho[N + 8]{};  // 1 / rho_i (m^3/kg)

    float length = 0.5f;
    float diameter = 0.05f;
    float area = 0.0019635f;
    float dx = 0.03f;
    float invDx = 33.333f;
    float frictionCoeff = 0.022f;     // Darcy-Weisbach turbulent pipe friction f_D
    float acousticLoss = 22.0f;       // Visco-thermal acoustic boundary layer damping (1/s)
    float wallHeatCoeff = 35.0f;      // Gas-to-wall convective heat transfer scaling
    float wallCoolCoeff = 0.12f;      // Wall-to-ambient cooling rate (1/s)
    float catResistance = 0.0f;       // Optional porous catalyst/GPF linear+quad damping (1/s)
    int   catStartCell = -1;
    int   catEndCell = -1;

    // Levine-Schwinger open-end radiation state (used when pipe terminates to atmosphere)
    float radPrevU = 0.0f;
    float radFilterState = 0.0f;
    float radiatedPressure = 0.0f;    // Far-field acoustic monopole pressure (Pa) at 1m reference
    float exitFlowEnvelope = 0.0f;    // Raw exit volume velocity (m^3/s) for turbulent air-noise rumble!

    void init(float len, float diam, float initTempK, float fDarcy = 0.024f, float acLoss = 18.0f) {
        length = len;
        diameter = diam;
        area = static_cast<float>(0.25 * PI) * diam * diam;
        dx = len / static_cast<float>(N);
        invDx = 1.0f / dx;
        frictionCoeff = fDarcy;
        acousticLoss = acLoss;
        radPrevU = 0.0f;
        radFilterState = 0.0f;
        radiatedPressure = 0.0f;

        for (int i = 0; i < N + 8; ++i) {
            p[i] = 0.0f;
            u[i] = 0.0f;
            T[i] = initTempK;
            Twall[i] = std::min(initTempK, 360.0f);
        }
        updateGasProperties(1.36f, 287.5f);
    }

    // Update local speed of sound squared c^2(T) and 1/rho(P, T) via AVX2
    void updateGasProperties(float gammaBase, float Rgas) noexcept {
        const __m256 vGammaR = _mm256_set1_ps(gammaBase * Rgas);
        const __m256 vR = _mm256_set1_ps(Rgas);
        const __m256 vPatm = _mm256_set1_ps(static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE));
        const __m256 vMinP = _mm256_set1_ps(6000.0f);
        const __m256 vMinT = _mm256_set1_ps(220.0f);
        const __m256 vMaxT = _mm256_set1_ps(2400.0f);

        for (int i = 0; i < N; i += 8) {
            __m256 vT = _mm256_min_ps(vMaxT, _mm256_max_ps(vMinT, _mm256_load_ps(&T[i])));
            __m256 vPabs = _mm256_max_ps(vMinP, _mm256_add_ps(vPatm, _mm256_load_ps(&p[i])));
            // c^2 = gamma * R * T
            __m256 vC2 = _mm256_mul_ps(vGammaR, vT);
            // 1/rho = R * T / P_abs
            __m256 vInvRho = _mm256_div_ps(_mm256_mul_ps(vR, vT), vPabs);
            _mm256_store_ps(&c2[i], vC2);
            _mm256_store_ps(&invRho[i], vInvRho);
        }
        // Mirror boundary guard values for neighbor loads
        p[N] = p[N - 1];
        c2[N] = c2[N - 1];
        invRho[N] = invRho[N - 1];
    }

    // AVX2-vectorized staggered momentum + nonlinear advection + friction update (internal faces 1..N-1)
    // Optional internal throttle butterfly face index (if >= 1, skipped here & solved with exact orifice equation)
    void stepVelocityAVX2(float dt, int throttleFaceIdx = -1) noexcept {
        const float dtInvDx = dt * invDx;
        const float halfFOverD_dt = (frictionCoeff / (2.0f * diameter)) * dt;
        const float viscDt = acousticLoss * dt;

        const __m256 vDtInvDx = _mm256_set1_ps(dtInvDx);
        const __m256 vHalfFD = _mm256_set1_ps(halfFOverD_dt);
        const __m256 vOnePlusVisc = _mm256_set1_ps(1.0f + viscDt);
        const __m256 vSignMask = _mm256_set1_ps(-0.0f);
        const __m256 vMaxU = _mm256_set1_ps(420.0f);
        const __m256 vMinU = _mm256_set1_ps(-420.0f);
        const __m256 vHalf = _mm256_set1_ps(0.5f);
        const __m256 vZero = _mm256_setzero_ps();
        const __m256 vConvWeight = _mm256_set1_ps(0.65f); // nonlinear wave steepening without shock overshoot

        float savedU0 = u[0];
        float savedUN = u[N];
        float savedUtb = (throttleFaceIdx >= 1 && throttleFaceIdx < N) ? u[throttleFaceIdx] : 0.0f;

        // Process faces f = 1 .. N-1 in 8-wide chunks starting at f = 1
        // Note: N is 16 or 24, so faces 1..N-1 are covered by chunks at 1, 9, (17)
        for (int f = 1; f < N; f += 8) {
            __m256 vU    = _mm256_loadu_ps(&u[f]);
            __m256 vUm1  = _mm256_loadu_ps(&u[f - 1]);
            __m256 vUp1  = _mm256_loadu_ps(&u[f + 1]);

            __m256 vP_R  = _mm256_loadu_ps(&p[f]);
            __m256 vP_L  = _mm256_loadu_ps(&p[f - 1]);
            __m256 vIR_R = _mm256_loadu_ps(&invRho[f]);
            __m256 vIR_L = _mm256_loadu_ps(&invRho[f - 1]);

            __m256 vInvRhoF = _mm256_mul_ps(vHalf, _mm256_add_ps(vIR_L, vIR_R));
            __m256 vDp = _mm256_sub_ps(vP_R, vP_L);

            // Upwind convective acceleration: u * du/dx
            __m256 vMaskPos = _mm256_cmp_ps(vU, vZero, _CMP_GE_OQ);
            __m256 vDuBack = _mm256_sub_ps(vU, vUm1);
            __m256 vDuFwd  = _mm256_sub_ps(vUp1, vU);
            __m256 vDuUpw  = _mm256_blendv_ps(vDuFwd, vDuBack, vMaskPos);
            __m256 vConv   = _mm256_mul_ps(vConvWeight, _mm256_mul_ps(vU, vDuUpw));

            // u_num = u - dt/dx * (invRhoF * dP + conv)
            __m256 vFlux = _mm256_fmadd_ps(vInvRhoF, vDp, vConv);
            __m256 vUnum = _mm256_fnmadd_ps(vDtInvDx, vFlux, vU);

            // Implicit friction damping denominator: 1 + visc*dt + (fD/2D)*|u|*dt
            __m256 vAbsU = _mm256_andnot_ps(vSignMask, vU);
            __m256 vDenom = _mm256_fmadd_ps(vHalfFD, vAbsU, vOnePlusVisc);
            __m256 vUnew = _mm256_div_ps(vUnum, vDenom);

            // Clamp velocity strictly inside physical Mach < 1.2 guard
            vUnew = _mm256_min_ps(vMaxU, _mm256_max_ps(vMinU, vUnew));
            _mm256_storeu_ps(&u[f], vUnew);
        }

        // Restore boundary faces (owned by boundary/junction solvers)
        u[0] = savedU0;
        u[N] = savedUN;
        if (throttleFaceIdx >= 1 && throttleFaceIdx < N) {
            u[throttleFaceIdx] = savedUtb;
        }

        // Apply porous catalyst/GPF damping if present in this pipe segment
        if (catResistance > 0.0f && catStartCell >= 1 && catEndCell < N) {
            float damp = 1.0f / (1.0f + catResistance * dt);
            for (int f = catStartCell; f <= catEndCell; ++f) {
                u[f] *= damp;
            }
        }
    }

    // AVX2-vectorized continuity / nonlinear pressure update (cells 0..N-1)
    // If throttleFaceIdx >= 1, blocks artificial pressure diffusion across the closed butterfly blade!
    void stepPressureAVX2(float dt, float gammaVal, int throttleFaceIdx = -1) noexcept {
        const float dtInvDx = dt * invDx;
        const __m256 vDtInvDx = _mm256_set1_ps(dtInvDx);
        const __m256 vGamma = _mm256_set1_ps(gammaVal);
        const __m256 vPatm = _mm256_set1_ps(static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE));
        const __m256 vMinPabs = _mm256_set1_ps(6000.0f);
        const __m256 vMinPg = _mm256_set1_ps(-95000.0f);  // > 0.063 bar abs floor (allows deep idle/overrun vacuum!)
        const __m256 vMaxPg = _mm256_set1_ps(450000.0f);  // < 5.5 bar abs ceiling
        const __m256 vHalf = _mm256_set1_ps(0.5f);
        const __m256 vZero = _mm256_setzero_ps();
        const __m256 vAdvWeight = _mm256_set1_ps(0.5f);
        // Tiny grid-scale artificial dissipation (kills Nyquist checkerboard while keeping 20Hz-16kHz crisp)
        const __m256 vDiff = _mm256_set1_ps(0.0022f);
        const __m256 vTwo = _mm256_set1_ps(2.0f);

        alignas(32) float pOld[N + 8];
        pOld[0] = p[0];
        for (int i = 0; i < N; i += 8) {
            _mm256_storeu_ps(&pOld[i + 1], _mm256_load_ps(&p[i]));
        }
        pOld[N + 1] = p[N - 1];

        for (int i = 0; i < N; i += 8) {
            __m256 vP   = _mm256_loadu_ps(&pOld[i + 1]);
            __m256 vPm1 = _mm256_loadu_ps(&pOld[i]);
            __m256 vPp1 = _mm256_loadu_ps(&pOld[i + 2]);

            __m256 vU_L = _mm256_load_ps(&u[i]);
            __m256 vU_R = _mm256_loadu_ps(&u[i + 1]);
            __m256 vDu  = _mm256_sub_ps(vU_R, vU_L);

            // Bulk modulus K = gamma * P_abs (captures finite-amplitude nonlinear acoustic stiffness!)
            __m256 vPabs = _mm256_max_ps(vMinPabs, _mm256_add_ps(vPatm, vP));
            __m256 vK = _mm256_mul_ps(vGamma, vPabs);

            // Upwind pressure advection u_cell * dp/dx
            __m256 vUc = _mm256_mul_ps(vHalf, _mm256_add_ps(vU_L, vU_R));
            __m256 vMaskPos = _mm256_cmp_ps(vUc, vZero, _CMP_GE_OQ);
            __m256 vDpUpw = _mm256_blendv_ps(_mm256_sub_ps(vPp1, vP), _mm256_sub_ps(vP, vPm1), vMaskPos);
            __m256 vAdv = _mm256_mul_ps(vAdvWeight, _mm256_mul_ps(vUc, vDpUpw));

            __m256 vFlux = _mm256_fmadd_ps(vK, vDu, vAdv);
            __m256 vPnew = _mm256_fnmadd_ps(vDtInvDx, vFlux, vP);

            // Laplacian grid-scale smoothing
            __m256 vLap = _mm256_sub_ps(_mm256_add_ps(vPm1, vPp1), _mm256_mul_ps(vTwo, vP));
            vPnew = _mm256_fmadd_ps(vDiff, vLap, vPnew);

            vPnew = _mm256_min_ps(vMaxPg, _mm256_max_ps(vMinPg, vPnew));
            _mm256_store_ps(&p[i], vPnew);
        }

        // Undo cross-blade Laplacian AND upwind advection leaks across closed throttle butterfly face!
        if (throttleFaceIdx >= 1 && throttleFaceIdx < N) {
            float pL = pOld[throttleFaceIdx];
            float pR = pOld[throttleFaceIdx + 1];
            float leakDiff = 0.0022f * (pR - pL);
            // Also cancel upwind pressure advection that reached across throttleFaceIdx
            float ucL = 0.5f * (u[throttleFaceIdx - 1] + u[throttleFaceIdx]);
            float ucR = 0.5f * (u[throttleFaceIdx] + u[throttleFaceIdx + 1]);
            float leakAdvL = (ucL < 0.0f) ? (-dtInvDx * 0.5f * ucL * (pR - pL)) : 0.0f;
            float leakAdvR = (ucR >= 0.0f) ? (-dtInvDx * 0.5f * ucR * (pR - pL)) : 0.0f;
            p[throttleFaceIdx - 1] = std::clamp(p[throttleFaceIdx - 1] - leakDiff - leakAdvL, -95000.0f, 450000.0f);
            p[throttleFaceIdx]     = std::clamp(p[throttleFaceIdx]     + leakDiff - leakAdvR, -95000.0f, 450000.0f);
        }
    }

    // Exact implicit nonlinear throttle butterfly orifice solver at face f = throttleFaceIdx
    // Models the 52mm close-coupled Individual Throttle Body (ITB) per cylinder!
    void stepInternalThrottle(int f, float dt, float openAreaEff) noexcept {
        float dp = p[f - 1] - p[f]; // pressure pushing positive velocity (toward plenum)
        float rhoF = 2.0f / (invRho[f - 1] + invRho[f]);
        // Flow ratio alpha = A_pipe / A_eff -> pressure loss coeff K = (A_pipe / A_eff - 1)^2
        float clampedArea = std::max(openAreaEff, 3.5e-8f); // airtight closed ITB blade (idle controlled strictly by DBW PID!)
        float ratio = area / clampedArea;
        float Kloss = std::max(0.0f, ratio - 1.0f);
        Kloss = Kloss * Kloss;
        // Effective acoustic inertance length of throttle body (~0.024 m)
        float L_eff = std::max(dx, 0.024f);
        // Implicit quadratic momentum update:
        // u_new + (dt * Kloss / (2 * L_eff)) * |u_new| * u_new = u_old + (dt / (rho * L_eff)) * dp
        float rhs = u[f] + (dt / (rhoF * L_eff)) * dp;
        float a = dt * Kloss / (2.0f * L_eff);
        float b = 1.0f + acousticLoss * dt;
        float sign = (rhs >= 0.0f) ? 1.0f : -1.0f;
        float absRhs = std::abs(rhs);
        float uNew = 0.0f;
        if (a < 1e-6f) {
            uNew = rhs / b;
        } else {
            // Exact positive root of a*x^2 + b*x - absRhs = 0
            uNew = sign * (-b + std::sqrt(b * b + 4.0f * a * absRhs)) / (2.0f * a);
        }
        u[f] = std::clamp(uNew, -340.0f, 340.0f);
    }

    // Levine-Schwinger (1948) Open Unflanged Circular Pipe End Boundary & Far-Field Monopole Radiation
    // Optional ambientGaugePa > 0 allows feeding pressurized intercooled turbocharger charge into intake!
    void stepOpenEndRadiation(float dt, float ambientTempK = 293.15f, float ambientGaugePa = 0.0f) noexcept {
        float a = 0.5f * diameter;            // pipe radius (m)
        float L_end = 0.6127f * a;            // exact Levine-Schwinger unflanged end correction (m)
        float rho = 1.0f / invRho[N - 1];
        float c = std::sqrt(c2[N - 1]);

        float tau = (L_end * 1.15f) / std::max(c, 300.0f);
        float alpha = dt / (tau + dt);

        float L_inertia = 0.5f * dx + L_end;
        float uOld = u[N];
        float pRadBack = 0.55f * rho * c * (uOld - radFilterState);
        float pJetLoss = (uOld > 0.0f) ? (0.45f * rho * uOld * uOld) : (0.15f * rho * uOld * std::abs(uOld));

        float du = (dt / (rho * L_inertia)) * ((p[N - 1] - ambientGaugePa) - pRadBack - pJetLoss);
        float uNew = (uOld + du) / (1.0f + (frictionCoeff * std::abs(uOld) / (2.0f * diameter) + acousticLoss) * dt);
        uNew = std::clamp(uNew, -380.0f, 380.0f);
        u[N] = uNew;

        radFilterState += alpha * (uNew - radFilterState);

        constexpr float rho0 = 1.2041f;
        float dudt = (uNew - radPrevU) / dt;
        radPrevU = uNew;
        radiatedPressure = (rho0 * area / static_cast<float>(FOUR_PI)) * dudt;
        exitFlowEnvelope = uNew * area; // m^3/s for audited engine-sim air-noise envelope rumble!
        (void)ambientTempK;
    }

    // Unconditionally-stable implicit upwind thermal advection & header wall ODE (stepped at 12 kHz)
    // (Prevents explicit CFL > 1.0 thermal blowup to 2,100 K at 9,000-11,000 RPM WOT!)
    void stepThermal(float dtThermal, float inletTempK, float ambientTempK, bool isExhaust) noexcept {
        float uIn = u[0];
        float Tprev = (uIn >= 0.0f) ? inletTempK : T[0];
        // Copy old T so backward/forward upwind sweep is order-independent and strictly bounded
        float Told[N];
        for (int i = 0; i < N; ++i) Told[i] = T[i];

        for (int i = 0; i < N; ++i) {
            float uc = 0.5f * (u[i] + u[i + 1]);
            float Tup = (uc >= 0.0f)
                ? ((i == 0) ? Tprev : Told[i - 1])
                : ((i == N - 1) ? ambientTempK : Told[i + 1]);
            float cfl = std::abs(uc) * dtThermal * invDx;

            // Convective heat transfer between gas and pipe metal wall (physical Dittus-Boelter scaling)
            float hGas = wallHeatCoeff * (0.25f + 0.045f * std::pow(std::abs(uc) + 1.0f, 0.8f));
            float hDt = hGas * dtThermal;

            // Exact implicit backward-Euler update (convex combination -> 100% oscillation-free for ANY CFL!)
            float Tnew = (Told[i] + cfl * Tup + hDt * Twall[i]) / (1.0f + cfl + hDt);
            T[i] = std::clamp(Tnew, 260.0f, 1650.0f);

            if (isExhaust) {
                // Stainless steel header wall thermal mass (heats up to 550-850 C cherry-orange glow under sustained WOT!)
                float qIn = 0.14f * (0.25f + 0.032f * std::abs(uc)) * (T[i] - Twall[i]);
                // Convective + Stefan-Boltzmann radiative cooling T^4
                float tr = Twall[i] * 0.001f;
                float ta = ambientTempK * 0.001f;
                float qOut = wallCoolCoeff * (Twall[i] - ambientTempK) + 0.065f * (tr * tr * tr * tr - ta * ta * ta * ta) * 100.0f;
                Twall[i] = std::clamp(Twall[i] + dtThermal * (qIn - qOut), ambientTempK, 1280.0f);
            } else {
                // Real warm cylinder-head intake port wall (~355 K water-cooled, ~385 K air-cooled)
                // Naturally warms slow low-RPM charge slightly while high-RPM air rushes past cool!
                Twall[i] = ambientTempK + wallCoolCoeff;
            }
        }
    }
};

// ============================================================================
// Complete Porsche 992 GT3 4.0L Flat-6 Intake & Exhaust 1D Wave Network
// ============================================================================
struct GT3GasNetwork {
    // --- Intake Side ---
    // Up to 8 Individual Intake Runners with close-coupled throttle face at cell 4
    std::array<AcousticPipe<16>, MAX_CYLINDERS> intakeRunners;
    // Left & Right Plenum Chambers
    float plenumP[2] = { 0.0f, 0.0f };       // gauge Pa
    float plenumT[2] = { 298.0f, 298.0f };   // K
    // Dual Switchable Resonance Crossover Flaps connecting Left <-> Right Plenums
    float resFlap1Vel = 0.0f; // Low/Mid RPM Helmholtz crossover tube velocity (m/s)
    float resFlap2Vel = 0.0f; // High RPM high-flow balance crossover tube velocity (m/s)
    // Dual Intake Airbox Snorkels radiating raw ITB induction sound to atmosphere
    std::array<AcousticPipe<16>, 2> intakeSnorkels;

    // --- Exhaust Side ---
    // Up to 8 Equal-Length Tubular Primary Headers (Left bank -> bank 0; Right bank -> bank 1)
    std::array<AcousticPipe<24>, MAX_CYLINDERS> exhPrimaries;
    // Left & Right 3-into-1 Collector Junction Volumes
    float collectorP[2] = { 0.0f, 0.0f };
    float collectorT[2] = { 650.0f, 650.0f };
    // Left & Right Collector Mid-Pipes (incorporating Catalyst / OPF acoustic resistance)
    std::array<AcousticPipe<16>, 2> exhCollectors;
    // Rear Center Silencer (Dual-path: Muffled Chamber + 135 Hz Helmholtz Anti-Drone + Sport X-Pipe Bypass)
    float mufflerP[2] = { 0.0f, 0.0f };      // Left & Right rear chamber pressures (Pa)
    float mufflerT[2] = { 560.0f, 560.0f };  // K
    float xPipeCrossVel = 0.0f;              // X-pipe cross-coupling flow between Left & Right banks
    // 135 Hz Side-Branch Helmholtz Drone-Cancelling Resonators (active when exhaust valves closed!)
    float helmholtzP[2] = { 0.0f, 0.0f };
    float helmholtzU[2] = { 0.0f, 0.0f };
    // Dual 76mm Center Rear Tailpipes radiating exact Levine-Schwinger monopole exhaust sound
    std::array<AcousticPipe<16>, 2> exhTailpipes;

    int thermalSubCounter = 0;
    int activeCylinders = 6;
    bool isSingleBank = false;
    std::array<int, MAX_CYLINDERS> cylBankMap = { 0, 0, 0, 1, 1, 1 };
    float cfgPlenumVol = 0.0075f;
    float cfgCollectorVol = 0.00175f;
    float cfgMufflerVol = 0.0135f;
    float cfgXPipeArea = 0.00145f;

    void init(const EngineConfig& cfg) {
        activeCylinders = cfg.numCylinders;
        isSingleBank = !cfg.dualBankExhaust;
        cylBankMap = cfg.cylBank;
        cfgPlenumVol = static_cast<float>(cfg.plenumBankVol);
        cfgCollectorVol = std::clamp(static_cast<float>(cfg.displacementTotal * 0.65), 0.00014f, 0.00175f);
        cfgMufflerVol = static_cast<float>(cfg.exhMufflerVol);
        cfgXPipeArea = cfg.xPipeArea;

        for (int i = 0; i < MAX_CYLINDERS; ++i) {
            intakeRunners[i].init(
                static_cast<float>(cfg.intakeRunnerLen),
                static_cast<float>(cfg.intakeRunnerDiam),
                305.0f, 0.024f, (cfg.hasTurbo || cfg.hasSupercharger) ? 115.0f : 98.0f // realistic bellmouth + curved port boundary damping
            );
            // Realistic intake port wall heating above ambient (higher on air-cooled RE 650 twin & Splendor single!)
            intakeRunners[i].wallHeatCoeff = 14.0f;
            intakeRunners[i].wallCoolCoeff = (cfg.layout == EngineLayout::ParallelTwin270 || cfg.layout == EngineLayout::SingleCyl) ? 95.0f : 58.0f;
            float primLen = static_cast<float>(std::max(cfg.exhPrimaryLen[i], 0.30));
            exhPrimaries[i].init(
                primLen,
                static_cast<float>(cfg.exhPrimaryDiam),
                700.0f, 0.026f, cfg.hasTurbo ? 68.0f : 72.0f // 3D bent header + collector cone scattering loss
            );
            exhPrimaries[i].wallHeatCoeff = 3.8f;
            exhPrimaries[i].wallCoolCoeff = 0.06f;
        }

        for (int b = 0; b < 2; ++b) {
            intakeSnorkels[b].init(
                static_cast<float>(cfg.snorkelLen) + (b == 1 ? 0.018f : 0.0f),
                static_cast<float>(cfg.snorkelDiam),
                295.0f, 0.035f, cfg.hasTurbo ? 140.0f : 155.0f // pleated air-filter acoustic damping (prevents +-29 kPa organ-pipe nodes!)
            );
            intakeSnorkels[b].wallHeatCoeff = 4.0f;
            intakeSnorkels[b].wallCoolCoeff = 12.0f;
            exhCollectors[b].init(
                static_cast<float>(cfg.exhCollectorLen) + (b == 1 ? 0.030f : -0.012f),
                static_cast<float>(cfg.exhCollectorDiam),
                660.0f, 0.028f, 34.0f
            );
            exhCollectors[b].wallHeatCoeff = 3.2f;
            exhCollectors[b].catStartCell = 6;
            exhCollectors[b].catEndCell = 13;
            exhCollectors[b].catResistance = cfg.exhCatResistance;

            exhTailpipes[b].init(
                static_cast<float>(cfg.exhTailpipeLen) + (b == 1 ? 0.024f : 0.0f),
                static_cast<float>(cfg.exhTailpipeDiam),
                600.0f, 0.022f, 16.0f
            );
            exhTailpipes[b].wallHeatCoeff = 2.6f;

            plenumP[b] = 0.0f;
            plenumT[b] = 298.0f;
            collectorP[b] = 0.0f;
            collectorT[b] = 560.0f;
            mufflerP[b] = 0.0f;
            mufflerT[b] = 480.0f;
            helmholtzP[b] = 0.0f;
            helmholtzU[b] = 0.0f;
        }
        resFlap1Vel = 0.0f;
        resFlap2Vel = 0.0f;
        xPipeCrossVel = 0.0f;
        thermalSubCounter = 0;
    }

    // Step entire 1D intake & exhaust acoustic-convective pipe network by dt (1 / 96,000 s)
    void step(
        float dt,
        const float cylIntakeMdot[MAX_CYLINDERS],
        const float cylExhaustMdot[MAX_CYLINDERS],
        const float cylTempK[MAX_CYLINDERS],
        float itbOpenAreaEff,
        float resFlap1Open,
        float resFlap2Open,
        float exhaustValveOpen,
        float turboBoostGaugePa = 0.0f,   // Intercooled compressor outlet gauge pressure (Pa) for 2JZ-GTE!
        float turboChargeTempK = 298.0f,  // Post-intercooler intake air temperature (K)
        float turbineBackpressDamp = 0.0f // Extra exhaust collector turbine wheel resistance (1/s)
    ) noexcept {
        constexpr float Patm = static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE);
        constexpr float gammaIn = 1.395f;
        constexpr float gammaEx = 1.335f;
        constexpr float Rgas = 287.5f;

        // --------------------------------------------------------------------
        // 1. INTAKE NETWORK (N Runners + Dual Plenums + 2 Snorkels / Turbo IC Feed)
        // --------------------------------------------------------------------
        for (int i = 0; i < activeCylinders; ++i) {
            auto& r = intakeRunners[i];
            int bank = cylBankMap[i];

            float rho0 = 1.0f / r.invRho[0];
            r.u[0] = std::clamp(-cylIntakeMdot[i] / (rho0 * r.area), -320.0f, 320.0f);

            float rhoN = 1.0f / r.invRho[15];
            float dpEnd = r.p[15] - plenumP[bank];
            float uEnd = r.u[16] + (dt / (rhoN * r.dx)) * dpEnd;
            r.u[16] = std::clamp(uEnd / (1.0f + (r.acousticLoss + 0.35f * std::abs(uEnd)) * dt), -320.0f, 320.0f);

            r.stepVelocityAVX2(dt, 4);
            r.stepInternalThrottle(4, dt, itbOpenAreaEff);
            r.stepPressureAVX2(dt, gammaIn, 4);
        }

        {
            float dpPlen = plenumP[0] - plenumP[1];
            float rhoP = std::max(0.25f, (Patm + 0.5f * (plenumP[0] + plenumP[1])) / (Rgas * turboChargeTempK));
            float a1 = 0.0014f * std::max(resFlap1Open, 0.02f);
            float damp1 = 28.0f + (1.0f - resFlap1Open) * 1800.0f;
            resFlap1Vel = (resFlap1Vel + (dt / (rhoP * 0.38f)) * dpPlen) / (1.0f + damp1 * dt);
            resFlap1Vel = std::clamp(resFlap1Vel, -240.0f, 240.0f);

            float a2 = 0.0032f * std::max(resFlap2Open, 0.01f);
            float damp2 = 22.0f + (1.0f - resFlap2Open) * 2400.0f;
            resFlap2Vel = (resFlap2Vel + (dt / (rhoP * 0.14f)) * dpPlen) / (1.0f + damp2 * dt);
            resFlap2Vel = std::clamp(resFlap2Vel, -240.0f, 240.0f);

            float qCross = isSingleBank ? 0.0f : (a1 * resFlap1Vel + a2 * resFlap2Vel);
            int numBanks = isSingleBank ? 1 : 2;

            for (int b = 0; b < numBanks; ++b) {
                auto& sn = intakeSnorkels[b];
                float rho0 = 1.0f / sn.invRho[0];
                float dpSn = plenumP[b] - sn.p[0];
                float u0 = sn.u[0] + (dt / (rho0 * sn.dx)) * dpSn;
                sn.u[0] = std::clamp(u0 / (1.0f + (sn.acousticLoss + 0.4f * std::abs(u0)) * dt), -260.0f, 260.0f);

                sn.stepVelocityAVX2(dt);
                // Feed ambient (0 Pa) for NA engines or pressurized intercooled boost (>0 Pa) for 2JZ-GTE!
                sn.stepOpenEndRadiation(dt, turboChargeTempK, turboBoostGaugePa);
                sn.stepPressureAVX2(dt, gammaIn);

                float qRunners = 0.0f;
                for (int i = 0; i < activeCylinders; ++i) {
                    if (cylBankMap[i] == b) qRunners += intakeRunners[i].area * intakeRunners[i].u[16];
                }
                float qSnorkelOut = sn.area * sn.u[0];
                float qNet = qRunners - qSnorkelOut + ((b == 0) ? -qCross : qCross);

                float Kplen = gammaIn * std::max(20000.0f, Patm + plenumP[b]);
                plenumP[b] += (Kplen * dt / cfgPlenumVol) * qNet;
                plenumP[b] = std::clamp(plenumP[b], -85000.0f, 260000.0f);
            }
        }

        // --------------------------------------------------------------------
        // 2. EXHAUST NETWORK
        // --------------------------------------------------------------------
        for (int i = 0; i < activeCylinders; ++i) {
            auto& ex = exhPrimaries[i];
            int bank = cylBankMap[i];

            float rho0 = 1.0f / ex.invRho[0];
            ex.u[0] = std::clamp(cylExhaustMdot[i] / (rho0 * ex.area), -360.0f, 380.0f);

            float rhoN = 1.0f / ex.invRho[23];
            float dpEnd = ex.p[23] - collectorP[bank];
            float uEnd = ex.u[24] + (dt / (rhoN * ex.dx)) * dpEnd;
            ex.u[24] = std::clamp(uEnd / (1.0f + (ex.acousticLoss + 0.35f * std::abs(uEnd)) * dt), -360.0f, 360.0f);

            ex.stepVelocityAVX2(dt);
            ex.stepPressureAVX2(dt, gammaEx);
        }

        int numBanks = isSingleBank ? 1 : 2;
        for (int b = 0; b < numBanks; ++b) {
            auto& col = exhCollectors[b];
            float rho0 = 1.0f / col.invRho[0];
            float dpIn = collectorP[b] - col.p[0];
            float u0 = col.u[0] + (dt / (rho0 * col.dx)) * dpIn;
            // Include turbine wheel backpressure damping for turbocharged 2JZ-GTE!
            col.u[0] = std::clamp(u0 / (1.0f + (col.acousticLoss + turbineBackpressDamp + 0.35f * std::abs(u0)) * dt), -360.0f, 360.0f);

            float rhoN = 1.0f / col.invRho[15];
            float dpOut = col.p[15] - mufflerP[b];
            float uN = col.u[16] + (dt / (rhoN * col.dx)) * dpOut;
            col.u[16] = std::clamp(uN / (1.0f + (col.acousticLoss + 0.35f * std::abs(uN)) * dt), -360.0f, 360.0f);

            col.stepVelocityAVX2(dt);
            col.stepPressureAVX2(dt, gammaEx);

            float qPrim = 0.0f;
            float tSum = 0.0f;
            int cnt = 0;
            for (int i = 0; i < activeCylinders; ++i) {
                if (cylBankMap[i] == b) {
                    qPrim += exhPrimaries[i].area * exhPrimaries[i].u[24];
                    tSum += exhPrimaries[i].T[23];
                    cnt++;
                }
            }
            collectorT[b] = (cnt > 0) ? (tSum / static_cast<float>(cnt)) : 600.0f;
            float qNet = qPrim - col.area * col.u[0];
            float Kcol = gammaEx * std::max(30000.0f, Patm + collectorP[b]);
            // Smooth Y-merge collector compliance volume scaled to engine displacement!
            collectorP[b] += (Kcol * dt / cfgCollectorVol) * qNet;
            collectorP[b] = std::clamp(collectorP[b], -65000.0f, 380000.0f);
        }

        // Rear Center Silencer + 135 Hz Anti-Drone Helmholtz + Sport X-Pipe Bypass
        {
            float dpX = isSingleBank ? 0.0f : (mufflerP[0] - mufflerP[1]);
            float rhoM = (Patm + 0.5f * (mufflerP[0] + (isSingleBank ? mufflerP[0] : mufflerP[1]))) / (Rgas * std::max(mufflerT[0], 350.0f));
            float xDamp = 48.0f + (1.0f - exhaustValveOpen) * 900.0f;
            xPipeCrossVel = isSingleBank ? 0.0f : ((xPipeCrossVel + (dt / (rhoM * 0.22f)) * dpX) / (1.0f + xDamp * dt));
            xPipeCrossVel = std::clamp(xPipeCrossVel, -280.0f, 280.0f);
            float qX = isSingleBank ? 0.0f : (cfgXPipeArea * xPipeCrossVel);

            float vEff = (isSingleBank ? cfgMufflerVol : (0.5f * cfgMufflerVol)) * (1.0f - 0.84f * exhaustValveOpen);
            float baffleDamp = 22.0f + (1.0f - exhaustValveOpen) * 420.0f;
            float helmScale = std::clamp(cfgMufflerVol / 0.0135f, 0.14f, 1.5f);

            for (int b = 0; b < numBanks; ++b) {
                auto& tp = exhTailpipes[b];
                float helmActive = 1.0f - 0.85f * exhaustValveOpen;
                float aNeck = 0.0012f * helmScale * helmActive;
                float dpH = mufflerP[b] - helmholtzP[b];
                helmholtzU[b] = (helmholtzU[b] + (dt / (rhoM * 0.14f)) * dpH) / (1.0f + 95.0f * dt);
                helmholtzU[b] = std::clamp(helmholtzU[b], -200.0f, 200.0f);
                float qHelm = aNeck * helmholtzU[b];
                float Khelm = gammaEx * std::max(40000.0f, Patm + helmholtzP[b]);
                helmholtzP[b] += (Khelm * dt / (0.0032f * helmScale)) * qHelm;
                helmholtzP[b] = std::clamp(helmholtzP[b], -60000.0f, 200000.0f);

                float rho0 = 1.0f / tp.invRho[0];
                float dpTp = mufflerP[b] - tp.p[0];
                float u0 = tp.u[0] + (dt / (rho0 * tp.dx)) * dpTp;
                tp.u[0] = std::clamp(u0 / (1.0f + (baffleDamp + 0.3f * std::abs(u0)) * dt), -360.0f, 360.0f);

                tp.stepVelocityAVX2(dt);
                tp.stepOpenEndRadiation(dt, 293.15f, 0.0f);
                tp.stepPressureAVX2(dt, gammaEx);

                float qIn = exhCollectors[b].area * exhCollectors[b].u[16];
                float qOut = tp.area * tp.u[0];
                float qNet = qIn - qOut - qHelm + ((b == 0) ? -qX : qX);
                float Kmuf = gammaEx * std::max(30000.0f, Patm + mufflerP[b]);
                mufflerP[b] += (Kmuf * dt / vEff) * qNet;
                mufflerP[b] = std::clamp(mufflerP[b], -60000.0f, 300000.0f);
                mufflerT[b] = exhCollectors[b].T[15];
            }
        }

        // --------------------------------------------------------------------
        // 3. THERMAL ADVECTION & PIPE WALL TEMPERATURE + SOUND SPEED UPDATE (12 kHz)
        // --------------------------------------------------------------------
        if (++thermalSubCounter >= 8) {
            thermalSubCounter = 0;
            float dtTh = dt * 8.0f;
            for (int i = 0; i < activeCylinders; ++i) {
                intakeRunners[i].stepThermal(dtTh, turboChargeTempK, 293.15f, false);
                intakeRunners[i].updateGasProperties(gammaIn, Rgas);

                float portGasT = (exhPrimaries[i].u[0] > 2.0f)
                    ? std::clamp(cylTempK[i] * 0.92f, 650.0f, 1650.0f)
                    : exhPrimaries[i].T[0];
                exhPrimaries[i].stepThermal(dtTh, portGasT, 293.15f, true);
                exhPrimaries[i].updateGasProperties(gammaEx, Rgas);
            }
            for (int b = 0; b < 2; ++b) {
                intakeSnorkels[b].stepThermal(dtTh, turboChargeTempK, 293.15f, false);
                intakeSnorkels[b].updateGasProperties(gammaIn, Rgas);

                exhCollectors[b].stepThermal(dtTh, collectorT[b], 293.15f, true);
                exhCollectors[b].updateGasProperties(gammaEx, Rgas);

                exhTailpipes[b].stepThermal(dtTh, mufflerT[b], 293.15f, true);
                exhTailpipes[b].updateGasProperties(gammaEx, Rgas);
            }
        }
    }
};

} // namespace gt3
