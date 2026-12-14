#pragma once
#include <immintrin.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include "engine_spec.h"
#include "thermodynamics.h"

namespace gt3 {

namespace detail {

// Full 23-bit IEEE-754 single-precision reciprocal via vrcpps + 1 Newton-Raphson step (zero divider stall!)
// Safe for strictly positive normal floats (rho, denom, rho*R, 1+hDt).
static inline __m256 rcp_nr_ps(__m256 x) noexcept {
    const __m256 vTwo = _mm256_set1_ps(2.0f);
    __m256 r = _mm256_rcp_ps(x);
    return _mm256_mul_ps(r, _mm256_fnmadd_ps(x, r, vTwo));
}

// Full 23-bit IEEE-754 single-precision sqrt via vrsqrtps + 1 Newton-Raphson step (zero sqrt/divider stall!)
// Safe for strictly positive normal floats (c^2 = gamma*R*T in [80000, 1000000]).
static inline __m256 sqrt_fast_ps(__m256 x) noexcept {
    const __m256 vHalf  = _mm256_set1_ps(0.5f);
    const __m256 vThree = _mm256_set1_ps(3.0f);
    __m256 r = _mm256_rsqrt_ps(x);
    __m256 r2 = _mm256_mul_ps(r, r);
    r = _mm256_mul_ps(_mm256_mul_ps(vHalf, r), _mm256_fnmadd_ps(x, r2, vThree));
    return _mm256_mul_ps(x, r);
}

// High-accuracy (< 3e-6 rel err) AVX2 x^0.8 for x >= 1.0f (used in 12 kHz Dittus-Boelter wall convection)
static inline __m256 pow08_ps(__m256 x) noexcept {
    const __m256i vExpMask  = _mm256_set1_epi32(0x7F800000);
    const __m256i vMantMask = _mm256_set1_epi32(0x007FFFFF);
    const __m256i vExpBias  = _mm256_set1_epi32(127);
    const __m256i vOneBits  = _mm256_set1_epi32(0x3F800000);
    const __m256  vOne      = _mm256_set1_ps(1.0f);
    const __m256  vHalf     = _mm256_set1_ps(0.5f);
    const __m256  vSqrt2    = _mm256_set1_ps(1.414213562f);

    __m256i xi = _mm256_castps_si256(x);
    __m256i ei = _mm256_sub_epi32(_mm256_srli_epi32(_mm256_and_si256(xi, vExpMask), 23), vExpBias);
    __m256  ef = _mm256_cvtepi32_ps(ei);
    __m256  m  = _mm256_castsi256_ps(_mm256_or_si256(_mm256_and_si256(xi, vMantMask), vOneBits));

    __m256 gt = _mm256_cmp_ps(m, vSqrt2, _CMP_GT_OQ);
    m  = _mm256_blendv_ps(m, _mm256_mul_ps(m, vHalf), gt);
    ef = _mm256_add_ps(ef, _mm256_and_ps(gt, vOne));

    __m256 t    = _mm256_mul_ps(_mm256_sub_ps(m, vOne), rcp_nr_ps(_mm256_add_ps(m, vOne)));
    __m256 t2   = _mm256_mul_ps(t, t);
    __m256 pLog = _mm256_fmadd_ps(t2, _mm256_set1_ps(0.2f), _mm256_set1_ps(0.333333333f));
    pLog = _mm256_fmadd_ps(t2, pLog, vOne);
    __m256 log2x = _mm256_fmadd_ps(_mm256_mul_ps(_mm256_set1_ps(2.885390082f), t), pLog, ef);

    __m256 z  = _mm256_mul_ps(_mm256_set1_ps(0.8f), log2x);
    __m256 zf = _mm256_round_ps(z, _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
    __m256 u  = _mm256_mul_ps(_mm256_sub_ps(z, zf), _mm256_set1_ps(0.693147181f));

    __m256 expU = _mm256_fmadd_ps(u, _mm256_set1_ps(0.008333333f), _mm256_set1_ps(0.041666667f));
    expU = _mm256_fmadd_ps(u, expU, _mm256_set1_ps(0.166666667f));
    expU = _mm256_fmadd_ps(u, expU, vHalf);
    expU = _mm256_fmadd_ps(u, expU, vOne);
    expU = _mm256_fmadd_ps(u, expU, vOne);

    __m256i zi = _mm256_cvtps_epi32(zf);
    __m256 pow2Zi = _mm256_castsi256_ps(_mm256_slli_epi32(_mm256_add_epi32(zi, vExpBias), 23));
    return _mm256_mul_ps(pow2Zi, expU);
}

// Shift AVX2 float vector right by 1 lane, inserting prevVec[7] into lane 0:
// Result: [prevVec[7], curVec[0], curVec[1], curVec[2] | curVec[3], curVec[4], curVec[5], curVec[6]]
static inline __m256 shift_right_1_ps(__m256 prevVec, __m256 curVec) noexcept {
    __m256 cross = _mm256_permute2f128_ps(prevVec, curVec, 0x21);
    return _mm256_castsi256_ps(_mm256_alignr_epi8(_mm256_castps_si256(curVec), _mm256_castps_si256(cross), 12));
}

} // namespace detail

// ============================================================================
// Unified Compressible + Inertial Orifice Face Velocity Solver
// Handles both ITB internal runner faces and Central-TB plenum inlet faces:
//   - At idle / part throttle: exact Heywood choked/subsonic compressible mass flow
//   - At WOT: smooth inertial 1D pipe propagation with tapered venturi recovery
// ============================================================================
inline float solveOrificeFaceVelocity(
    float uOld, float dt, float L_eff, float pipeArea, float openAreaEff,
    float pL_g, float TL, float rhoL,
    float pR_g, float TR, float rhoR,
    float gammaVal, float Rgas, float acLoss
) noexcept {
    constexpr float Patm = static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE);
    float pL = std::max(6000.0f, Patm + pL_g);
    float pR = std::max(6000.0f, Patm + pR_g);
    float dp = pL - pR; // positive pushes flow L -> R (+x)
    float clampedArea = std::max(openAreaEff, 3.0e-8f);
    float rhoUp = (dp >= 0.0f) ? rhoL : rhoR;
    float tUp   = (dp >= 0.0f) ? TL   : TR;
    float sqrtRT = std::sqrt(Rgas * std::max(tUp, 220.0f));
    float sqrtG  = (gammaVal > 1.36f) ? 1.1811012f : 1.1554220f;
    float cLim   = 0.95f * sqrtG * sqrtRT;

    // Smooth implicit quadratic momentum update preserving acoustic inertance near WOT
    float ratio = pipeArea / clampedArea;
    float kBase = std::max(0.0f, ratio - 1.0f);
    float Kloss = 0.42f * kBase * kBase;
    float rhs = uOld + (dt / (std::max(rhoUp, 0.05f) * L_eff)) * dp;
    float a = dt * Kloss / (2.0f * L_eff);
    float b = 1.0f + acLoss * dt;
    float sign = (rhs >= 0.0f) ? 1.0f : -1.0f;
    float absRhs = std::abs(rhs);
    float uInert = (a < 1e-6f)
        ? (rhs / b)
        : (sign * (-b + std::sqrt(b * b + 4.0f * a * absRhs)) / (2.0f * a));
    uInert = std::clamp(uInert, -cLim, cLim);

    // Enforce compressible sonic choke / orifice ceiling whenever throttled (< 82% pipe area),
    // with C^1 smoothstep blend across [65%, 82%] into pure inertial 1D ram wave at WOT (zero cliff!)
    if (clampedArea < 0.82f * pipeArea) {
        float pUp = (dp >= 0.0f) ? pL : pR;
        float pDn = (dp >= 0.0f) ? pR : pL;
        float pCrit   = (gammaVal > 1.36f) ? 0.5291f : 0.5395f;
        float psiCrit = (gammaVal > 1.36f) ? 0.6838f : 0.6736f;
        float pr = pDn / pUp;
        float psi = 0.0f;
        if (pr <= pCrit) {
            psi = psiCrit;
        } else {
            float dr = 1.0f - pr;
            if (dr < 1e-3f) {
                psi = std::sqrt(2.0f * dr * dr / (dr + 2e-4f));
            } else {
                float x = (pr - pCrit) / (1.0f - pCrit);
                psi = psiCrit * std::sqrt(std::max(0.0f, 1.0f - x * x));
            }
        }
        float signDp = (dp >= 0.0f) ? 1.0f : -1.0f;
        float mdotComp = signDp * clampedArea * pUp * psi / sqrtRT;
        float uComp = std::clamp(mdotComp / std::max(rhoUp * pipeArea, 1e-7f), -cLim, cLim);

        float restrictFrac = std::clamp((0.82f * pipeArea - clampedArea) / (0.82f * pipeArea), 0.0f, 1.0f);
        float alpha = restrictFrac * restrictFrac;
        float uBlended;
        if (uComp >= 0.0f) {
            float uTarget = (uInert < 0.0f) ? (0.5f * (uInert + uComp)) : std::min(uInert, uComp);
            uBlended = uTarget + alpha * (uComp - uTarget);
        } else {
            float uTarget = (uInert > 0.0f) ? (0.5f * (uInert + uComp)) : std::max(uInert, uComp);
            uBlended = uTarget + alpha * (uComp - uTarget);
        }
        float s = std::clamp((0.82f * pipeArea - clampedArea) / (0.17f * pipeArea), 0.0f, 1.0f);
        float w = s * s * (3.0f - 2.0f * s);
        return std::clamp(uInert + w * (uBlended - uInert), -cLim, cLim);
    }
    return uInert;
}

// ============================================================================
// AVX2 + FMA3 Accelerated Conservative 1D Acoustic-Convective Pipe Segment
// Staggered grid:
//   - N cell-centered gauge pressures p[0..N-1], densities rho[0..N-1], temps T[0..N-1]
//   - N+1 face-centered gas velocities u[0..N] (m/s), u[0]=inlet, u[N]=outlet
//   - Exact conservative mass flux (d(rho)/dt + d(rho*u)/dx = 0) and enthalpy
//     flux (dP/dt + gamma*R*d(rho*u*T)/dx = 0) -> 0.0% mass conservation error!
// ============================================================================
template <int N>
struct alignas(32) AcousticPipe {
    static_assert(N % 8 == 0 && N >= 8, "Pipe cell count N must be a multiple of 8 for AVX2");

    alignas(32) float p[N + 8]{};       // gauge pressure (Pa) - padded for safe AVX2 loads
    alignas(32) float rho[N + 8]{};     // cell gas density (kg/m^3) - strictly conserved!
    alignas(32) float u[N + 8]{};       // face velocity (m/s), valid indices 0..N
    alignas(32) float T[N + 8]{};       // local gas temperature (K)
    alignas(32) float Twall[N + 8]{};   // pipe metal wall temperature (K)
    alignas(32) float cSound[N + 8]{};  // cached local speed of sound c = sqrt(gamma*R*T) (m/s)

    float length = 0.5f;
    float diameter = 0.05f;
    float area = 0.0019635f;
    float invArea = 509.2958f;
    float dx = 0.03f;
    float invDx = 33.333f;
    float frictionCoeff = 0.022f;       // Darcy-Weisbach turbulent pipe friction f_D
    float halfFOverD = 0.22f;           // Cached frictionCoeff / (2 * diameter)
    float diffBase = 0.000048f;         // Cached 0.0016 * dx
    float radEndL = 0.0153f;            // Cached 0.6127 * 0.5 * diameter
    float radInvLInertia = 33.0f;       // Cached 1 / (0.5 * dx + radEndL)
    float radMonopoleScale = 0.000188f; // Cached rho0 * area / (4 * pi)
    float acousticLoss = 22.0f;         // Visco-thermal acoustic boundary layer damping (1/s)
    float wallHeatCoeff = 35.0f;        // Gas-to-wall convective heat transfer scaling
    float wallCoolCoeff = 0.12f;        // Wall-to-ambient cooling rate (1/s) or intake port delta-T
    float catResistance = 0.0f;         // Optional porous catalyst/GPF viscous damping (1/s)
    int   catStartCell = -1;
    int   catEndCell = -1;

    // Levine-Schwinger open-end radiation state
    float radPrevU = 0.0f;
    float radFilterState = 0.0f;
    float radiatedPressure = 0.0f;      // Far-field acoustic monopole pressure (Pa) at 1m reference
    float exitFlowEnvelope = 0.0f;      // Raw exit volume velocity (m^3/s) for air-noise rumble

    void init(float len, float diam, float initTempK, float fDarcy = 0.024f, float acLoss = 18.0f) {
        length = len;
        diameter = diam;
        area = static_cast<float>(0.25 * PI) * diam * diam;
        invArea = 1.0f / area;
        dx = len / static_cast<float>(N);
        invDx = 1.0f / dx;
        frictionCoeff = fDarcy;
        halfFOverD = fDarcy / (2.0f * diam);
        diffBase = 0.0016f * dx;
        radEndL = 0.6127f * 0.5f * diam;
        radInvLInertia = 1.0f / (0.5f * dx + radEndL);
        radMonopoleScale = 1.2041f * area / static_cast<float>(FOUR_PI);
        acousticLoss = acLoss;
        radPrevU = 0.0f;
        radFilterState = 0.0f;
        radiatedPressure = 0.0f;
        exitFlowEnvelope = 0.0f;

        for (int i = 0; i < N + 8; ++i) {
            p[i] = 0.0f;
            u[i] = 0.0f;
            T[i] = initTempK;
            Twall[i] = std::min(initTempK, 360.0f);
        }
        updateGasProperties(1.36f, 287.5f);
    }

    // Re-synchronize rho and cSound from (p, T) via AVX2 (used at init/reset)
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
            __m256 vC = _mm256_sqrt_ps(_mm256_mul_ps(vGammaR, vT));
            __m256 vRho = _mm256_div_ps(vPabs, _mm256_mul_ps(vR, vT));
            _mm256_store_ps(&cSound[i], vC);
            _mm256_store_ps(&rho[i], vRho);
        }
        p[N] = p[N - 1];
        T[N] = T[N - 1];
        rho[N] = rho[N - 1];
        cSound[N] = cSound[N - 1];
    }

    // AVX2-vectorized staggered momentum + full Galilean nonlinear advection + dynamic Mach-0.95 clamp
    // Register-buffers all chunks before storing back -> fixes in-place u[f-1] overwrite & zero store-forwarding stall!
    template <bool HasThrottle = false, bool HasCat = false>
    __attribute__((always_inline)) inline void stepVelocityAVX2Fast(float dt, int throttleFaceIdx = -1) noexcept {
        const float dtInvDx = dt * invDx;
        const float halfFOverD_dt = halfFOverD * dt;
        const float viscDt = acousticLoss * dt;

        const __m256 vDtInvDx = _mm256_set1_ps(dtInvDx);
        const __m256 vHalfFD = _mm256_set1_ps(halfFOverD_dt);
        const __m256 vOnePlusVisc = _mm256_set1_ps(1.0f + viscDt);
        const __m256 vSignMask = _mm256_set1_ps(-0.0f);
        const __m256 vZero = _mm256_setzero_ps();
        const __m256 vHalfMachLim = _mm256_set1_ps(0.475f); // 0.95 * 0.5 * (c_L + c_R)

        float savedU0 = u[0];
        float savedUN = u[N];
        float savedUtb = 0.0f;
        if constexpr (HasThrottle) {
            if (throttleFaceIdx >= 1 && throttleFaceIdx < N) savedUtb = u[throttleFaceIdx];
        }

        constexpr int CHUNKS = N / 8;
        __m256 outChunks[CHUNKS];

        for (int c = 0; c < CHUNKS; ++c) {
            const int i = c * 8;
            const int f = i + 1;
            __m256 vU    = _mm256_loadu_ps(&u[f]);
            __m256 vUm1  = _mm256_load_ps(&u[i]);
            __m256 vUp1  = _mm256_loadu_ps(&u[f + 1]);

            __m256 vP_R  = _mm256_loadu_ps(&p[f]);
            __m256 vP_L  = _mm256_load_ps(&p[i]);
            __m256 vRhoR = _mm256_loadu_ps(&rho[f]);
            __m256 vRhoL = _mm256_load_ps(&rho[i]);
            __m256 vC_R  = _mm256_loadu_ps(&cSound[f]);
            __m256 vC_L  = _mm256_load_ps(&cSound[i]);

            // Harmonic face inverse-density: 2 / (rho_L + rho_R) via full-precision NR reciprocal
            __m256 vInvSum  = detail::rcp_nr_ps(_mm256_add_ps(vRhoL, vRhoR));
            __m256 vInvRhoF = _mm256_add_ps(vInvSum, vInvSum);
            __m256 vDp      = _mm256_sub_ps(vP_R, vP_L);

            // Full Galilean upwind convective acceleration (weight = 1.0): u * du/dx
            __m256 vMaskPos = _mm256_cmp_ps(vU, vZero, _CMP_GE_OQ);
            __m256 vDuBack  = _mm256_sub_ps(vU, vUm1);
            __m256 vDuFwd   = _mm256_sub_ps(vUp1, vU);
            __m256 vDuUpw   = _mm256_blendv_ps(vDuFwd, vDuBack, vMaskPos);
            __m256 vConv    = _mm256_mul_ps(vU, vDuUpw);

            __m256 vFlux  = _mm256_fmadd_ps(vInvRhoF, vDp, vConv);
            __m256 vUnum  = _mm256_fnmadd_ps(vDtInvDx, vFlux, vU);

            __m256 vAbsU  = _mm256_andnot_ps(vSignMask, vU);
            __m256 vDenom = _mm256_fmadd_ps(vHalfFD, vAbsU, vOnePlusVisc);
            __m256 vUnew  = _mm256_mul_ps(vUnum, detail::rcp_nr_ps(vDenom));

            // Dynamic local sonic clamp using cached cSound[] (ZERO _mm256_sqrt_ps!)
            __m256 vMaxU = _mm256_mul_ps(vHalfMachLim, _mm256_add_ps(vC_L, vC_R));
            __m256 vMinU = _mm256_xor_ps(vMaxU, vSignMask);
            outChunks[c] = _mm256_min_ps(vMaxU, _mm256_max_ps(vMinU, vUnew));
        }

        for (int c = 0; c < CHUNKS; ++c) {
            _mm256_storeu_ps(&u[1 + c * 8], outChunks[c]);
        }

        u[0] = savedU0;
        u[N] = savedUN;
        if constexpr (HasThrottle) {
            if (throttleFaceIdx >= 1 && throttleFaceIdx < N) {
                u[throttleFaceIdx] = savedUtb;
            }
        }

        // Porous catalyst/GPF damping if present
        if constexpr (HasCat) {
            if (catResistance > 0.0f && catStartCell >= 1 && catEndCell < N) {
                float damp = 1.0f / (1.0f + catResistance * dt);
                for (int f = catStartCell; f <= catEndCell; ++f) {
                    u[f] *= damp;
                }
            }
        }
    }

    // Public compatible wrapper (preserves signature for unit tests / external callers)
    void stepVelocityAVX2(float dt, int throttleFaceIdx = -1) noexcept {
        if (throttleFaceIdx >= 1) stepVelocityAVX2Fast<true, true>(dt, throttleFaceIdx);
        else if (catResistance > 0.0f) stepVelocityAVX2Fast<false, true>(dt, -1);
        else stepVelocityAVX2Fast<false, false>(dt, -1);
    }

    // Exact Conservative Mass & Enthalpy Continuity Update (cells 0..N-1)
    // Single-pass register-pipelined AVX2 + FMA3 (ZERO stack flux arrays, ZERO scalar divisions!)
    template <bool HasThrottle = false, bool UpdateCSound = true>
    __attribute__((always_inline)) inline void stepConservativeContinuityFast(
        float dt, float invDt, float gammaR, float invGammaR, float Rgas,
        float mFlux0, float T_in0,
        float mFluxN, float T_inN,
        int throttleFaceIdx = -1
    ) noexcept {
        constexpr float Patm = static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE);
        const float dtInvDx = dt * invDx;
        const float diffCoeff = diffBase * invDt; // tiny conservative flux-form Nyquist damping
        const float diffInvGammaR = diffCoeff * invGammaR;

        // Exact boundary enthalpy fluxes (evaluated from pre-step boundary temperatures!)
        const float hFlux0 = mFlux0 * ((mFlux0 >= 0.0f) ? T_in0 : T[0]);
        const float hFluxN = mFluxN * ((mFluxN >= 0.0f) ? T[N - 1] : T_inN);

        const __m256 vZero      = _mm256_setzero_ps();
        const __m256 vDiff      = _mm256_set1_ps(diffCoeff);
        const __m256 vDiffInvGR = _mm256_set1_ps(diffInvGammaR);
        const __m256 vDtInvDx   = _mm256_set1_ps(dtInvDx);
        const __m256 vGrDtInvDx = _mm256_set1_ps(gammaR * dtInvDx);
        const __m256 vPatm      = _mm256_set1_ps(Patm);
        const __m256 vRgas      = _mm256_set1_ps(Rgas);
        const __m256 vGammaR    = _mm256_set1_ps(gammaR);
        const __m256 vMinRho    = _mm256_set1_ps(0.045f);
        const __m256 vMaxRho    = _mm256_set1_ps(12.0f);
        const __m256 vMinP      = _mm256_set1_ps(6000.0f);
        const __m256 vMaxP      = _mm256_set1_ps(650000.0f);
        const __m256 vMinT      = _mm256_set1_ps(220.0f);
        const __m256 vMaxT      = _mm256_set1_ps(2200.0f);

        constexpr int CHUNKS = N / 8;
        __m256 vPrevFm = _mm256_set1_ps(mFlux0);
        __m256 vPrevFh = _mm256_set1_ps(hFlux0);

        for (int c = 0; c < CHUNKS; ++c) {
            const int i = c * 8;
            const int f = i + 1;

            // Aligned cell loads (reused for BOTH left-side face fluxes and cell state updates!)
            __m256 vRhoL = _mm256_load_ps(&rho[i]);
            __m256 vPL   = _mm256_load_ps(&p[i]);
            __m256 vTL   = _mm256_load_ps(&T[i]);

            // Right-side face inputs f = i+1 .. i+8
            __m256 vU    = _mm256_loadu_ps(&u[f]);
            __m256 vRhoR = _mm256_loadu_ps(&rho[f]);
            __m256 vTR   = _mm256_loadu_ps(&T[f]);
            __m256 vPR   = _mm256_loadu_ps(&p[f]);

            __m256 vPos   = _mm256_cmp_ps(vU, vZero, _CMP_GE_OQ);
            __m256 vRhoUp = _mm256_blendv_ps(vRhoR, vRhoL, vPos);
            __m256 vTUp   = _mm256_blendv_ps(vTR,   vTL,   vPos);
            __m256 vFmR   = _mm256_mul_ps(vRhoUp, vU);
            __m256 vFhR   = _mm256_mul_ps(vFmR, vTUp);

            if constexpr (HasThrottle) {
                __m256 vDiffM = _mm256_mul_ps(vDiff,      _mm256_sub_ps(vRhoR, vRhoL));
                __m256 vDiffH = _mm256_mul_ps(vDiffInvGR, _mm256_sub_ps(vPR,   vPL));
                if (throttleFaceIdx >= f && throttleFaceIdx < f + 8) {
                    const __m256i vLanes = _mm256_setr_epi32(0, 1, 2, 3, 4, 5, 6, 7);
                    __m256 vTbMask = _mm256_castsi256_ps(
                        _mm256_cmpeq_epi32(vLanes, _mm256_set1_epi32(throttleFaceIdx - f))
                    );
                    vDiffM = _mm256_andnot_ps(vTbMask, vDiffM);
                    vDiffH = _mm256_andnot_ps(vTbMask, vDiffH);
                }
                vFmR = _mm256_sub_ps(vFmR, vDiffM);
                vFhR = _mm256_sub_ps(vFhR, vDiffH);
            } else {
                vFmR = _mm256_fnmadd_ps(vDiff,      _mm256_sub_ps(vRhoR, vRhoL), vFmR);
                vFhR = _mm256_fnmadd_ps(vDiffInvGR, _mm256_sub_ps(vPR,   vPL),   vFhR);
            }

            // On final chunk, lane 7 is boundary face N -> inject exact mFluxN / hFluxN!
            if (c == CHUNKS - 1) {
                vFmR = _mm256_blend_ps(vFmR, _mm256_set1_ps(mFluxN), 0x80);
                vFhR = _mm256_blend_ps(vFhR, _mm256_set1_ps(hFluxN), 0x80);
            }

            // Left face fluxes f = i .. i+7 directly from registers (ZERO stack traffic!)
            __m256 vFmL = detail::shift_right_1_ps(vPrevFm, vFmR);
            __m256 vFhL = detail::shift_right_1_ps(vPrevFh, vFhR);
            vPrevFm = vFmR;
            vPrevFh = vFhR;

            // Conservative cell update for cells i .. i+7
            __m256 vRhoNew  = _mm256_fnmadd_ps(vDtInvDx,   _mm256_sub_ps(vFmR, vFmL), vRhoL);
            __m256 vPabsNew = _mm256_fnmadd_ps(vGrDtInvDx, _mm256_sub_ps(vFhR, vFhL), _mm256_add_ps(vPatm, vPL));

            vRhoNew  = _mm256_min_ps(vMaxRho, _mm256_max_ps(vMinRho, vRhoNew));
            vPabsNew = _mm256_min_ps(vMaxP,   _mm256_max_ps(vMinP,   vPabsNew));

            __m256 vRhoRNew = _mm256_mul_ps(vRhoNew, vRgas);
            __m256 vTraw    = _mm256_mul_ps(vPabsNew, detail::rcp_nr_ps(vRhoRNew));
            __m256 vTnew    = _mm256_min_ps(vMaxT, _mm256_max_ps(vMinT, vTraw));

            __m256 vClamped = _mm256_cmp_ps(vTnew, vTraw, _CMP_NEQ_OQ);
            if (__builtin_expect(_mm256_movemask_ps(vClamped) != 0, 0)) {
                __m256 vPclamp = _mm256_min_ps(vMaxP, _mm256_max_ps(vMinP, _mm256_mul_ps(vRhoRNew, vTnew)));
                vPabsNew = _mm256_blendv_ps(vPabsNew, vPclamp, vClamped);
            }

            _mm256_store_ps(&rho[i], vRhoNew);
            _mm256_store_ps(&p[i],   _mm256_sub_ps(vPabsNew, vPatm));
            _mm256_store_ps(&T[i],   vTnew);
            if constexpr (UpdateCSound) {
                __m256 vC2 = _mm256_mul_ps(vGammaR, vTnew);
                __m256 vC  = detail::sqrt_fast_ps(vC2); // 23-bit IEEE exact, CPU-deterministic, zero divider stall!
                _mm256_store_ps(&cSound[i], vC);
            }
        }

        p[N] = p[N - 1];
        T[N] = T[N - 1];
        rho[N] = rho[N - 1];
        if constexpr (UpdateCSound) {
            cSound[N] = cSound[N - 1];
        }
    }

    // Public compatible wrapper (preserves signature for unit tests / external callers)
    void stepConservativeContinuity(
        float dt, float gammaVal, float Rgas,
        float mFlux0, float T_in0,
        float mFluxN, float T_inN,
        int throttleFaceIdx = -1
    ) noexcept {
        float gammaR = gammaVal * Rgas;
        if (throttleFaceIdx >= 1) {
            stepConservativeContinuityFast<true>(dt, 1.0f / dt, gammaR, 1.0f / gammaR, Rgas, mFlux0, T_in0, mFluxN, T_inN, throttleFaceIdx);
        } else {
            stepConservativeContinuityFast<false>(dt, 1.0f / dt, gammaR, 1.0f / gammaR, Rgas, mFlux0, T_in0, mFluxN, T_inN, -1);
        }
    }

    // Internal ITB throttle butterfly face solver
    void stepInternalThrottle(int f, float dt, float openAreaEff, float gammaVal, float Rgas) noexcept {
        float L_eff = std::max(dx, 0.024f);
        u[f] = solveOrificeFaceVelocity(
            u[f], dt, L_eff, area, openAreaEff,
            p[f - 1], T[f - 1], rho[f - 1],
            p[f],     T[f],     rho[f],
            gammaVal, Rgas, acousticLoss
        );
    }

    // Levine-Schwinger (1948) Open Circular Pipe End Boundary & Far-Field Monopole Radiation
    // Distinguishes rounded intake bellmouth/IC duct (isIntake=true: low K_in=0.06)
    // from sharp-edged unflanged exhaust tailpipe (isIntake=false: free jet K_out=0.08, sharp inflow K_in=0.65)!
    void stepOpenEndRadiation(float dt, float ambientTempK = 293.15f, float ambientGaugePa = 0.0f, bool isIntake = false, float precompRhoAmb = -1.0f, float invDtIn = -1.0f) noexcept {
        constexpr float Patm = static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE);
        const float invDt = (invDtIn > 0.0f) ? invDtIn : (1.0f / dt);
        float rhoCell = rho[N - 1];
        float rhoAmb = (precompRhoAmb > 0.0f)
            ? precompRhoAmb
            : (std::max(6000.0f, Patm + ambientGaugePa) / (287.5f * std::max(ambientTempK, 220.0f)));
        float uOld = u[N];
        float rhoFace = (uOld >= 0.0f) ? rhoCell : rhoAmb;
        float c = cSound[N - 1];

        float tau = (radEndL * 1.15f) / std::max(c, 300.0f);
        float alpha = dt / (tau + dt);

        float pRadBack = 0.55f * rhoFace * c * (uOld - radFilterState);
        float u2 = uOld * uOld;
        float pJetLoss = 0.0f;
        if (isIntake) {
            pJetLoss = (uOld >= 0.0f) ? (0.14f * rhoFace * u2) : (-0.06f * rhoFace * u2);
        } else {
            pJetLoss = (uOld >= 0.0f) ? (0.08f * rhoFace * u2) : (-0.65f * rhoFace * u2);
        }

        float du = (dt * radInvLInertia / std::max(rhoFace, 0.05f)) * ((p[N - 1] - ambientGaugePa) - pRadBack - pJetLoss);
        float uNew = (uOld + du) / (1.0f + (halfFOverD * std::abs(uOld) + acousticLoss) * dt);
        float cLim = 0.95f * c;
        uNew = std::clamp(uNew, -cLim, cLim);
        u[N] = uNew;

        radFilterState += alpha * (uNew - radFilterState);

        float dudt = (uNew - radPrevU) * invDt;
        radPrevU = uNew;
        radiatedPressure = radMonopoleScale * dudt;
        exitFlowEnvelope = uNew * area;
    }

    // Isochoric Gas-to-Wall Heat Exchange & Pipe Wall Thermal ODE (stepped at 12 kHz) - Full AVX2 + FMA3!
    // Mass (rho[i]) is strictly untouched -> exact mass conservation even across 1100K->500K exhaust cooling!
    void stepWallHeat(float dtTh, float gammaVal, float Rgas, float wallAmbientTempK, float intakeWallTargetK, bool isExhaust) noexcept {
        constexpr float Patm = static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE);
        const float gammaR = gammaVal * Rgas;
        const __m256 vHalf   = _mm256_set1_ps(0.5f);
        const __m256 vOne    = _mm256_set1_ps(1.0f);
        const __m256 vSign   = _mm256_set1_ps(-0.0f);
        const __m256 vWcDt   = _mm256_set1_ps(wallHeatCoeff * dtTh);
        const __m256 vC025   = _mm256_set1_ps(0.25f);
        const __m256 vC045   = _mm256_set1_ps(0.045f);
        const __m256 vMinT   = _mm256_set1_ps(220.0f);
        const __m256 vMaxT   = _mm256_set1_ps(2200.0f);
        const __m256 vMinP   = _mm256_set1_ps(6000.0f);
        const __m256 vMaxP   = _mm256_set1_ps(650000.0f);
        const __m256 vPatm   = _mm256_set1_ps(Patm);
        const __m256 vRgas   = _mm256_set1_ps(Rgas);
        const __m256 vGammaR = _mm256_set1_ps(gammaR);

        if (isExhaust) {
            const float ta = wallAmbientTempK * 0.001f;
            const float ta4 = ta * ta * ta * ta;
            const __m256 vDtTh    = _mm256_set1_ps(dtTh);
            const __m256 vWallAmb = _mm256_set1_ps(wallAmbientTempK);
            const __m256 vMaxWall = _mm256_set1_ps(1280.0f);
            const __m256 vCoolC   = _mm256_set1_ps(wallCoolCoeff);
            const __m256 vRadC    = _mm256_set1_ps(6.5f); // 0.065 * 100.0
            const __m256 vTa4     = _mm256_set1_ps(ta4);
            const __m256 v001     = _mm256_set1_ps(0.001f);
            const __m256 v014     = _mm256_set1_ps(0.14f);
            const __m256 v032     = _mm256_set1_ps(0.032f);

            for (int i = 0; i < N; i += 8) {
                __m256 vU0    = _mm256_load_ps(&u[i]);
                __m256 vU1    = _mm256_loadu_ps(&u[i + 1]);
                __m256 vAbsUc = _mm256_andnot_ps(vSign, _mm256_mul_ps(vHalf, _mm256_add_ps(vU0, vU1)));

                __m256 vPow08 = detail::pow08_ps(_mm256_add_ps(vAbsUc, vOne));
                __m256 vHDt   = _mm256_mul_ps(vWcDt, _mm256_fmadd_ps(vC045, vPow08, vC025));

                __m256 vT     = _mm256_load_ps(&T[i]);
                __m256 vTw    = _mm256_load_ps(&Twall[i]);
                __m256 vRho   = _mm256_load_ps(&rho[i]);

                __m256 vTnew  = _mm256_mul_ps(_mm256_fmadd_ps(vHDt, vTw, vT), detail::rcp_nr_ps(_mm256_add_ps(vOne, vHDt)));
                vTnew = _mm256_min_ps(vMaxT, _mm256_max_ps(vMinT, vTnew));

                __m256 vPabs = _mm256_min_ps(vMaxP, _mm256_max_ps(vMinP, _mm256_mul_ps(_mm256_mul_ps(vRho, vRgas), vTnew)));
                __m256 vC    = detail::sqrt_fast_ps(_mm256_mul_ps(vGammaR, vTnew));

                _mm256_store_ps(&T[i], vTnew);
                _mm256_store_ps(&p[i], _mm256_sub_ps(vPabs, vPatm));
                _mm256_store_ps(&cSound[i], vC);

                __m256 vQIn = _mm256_mul_ps(_mm256_mul_ps(v014, _mm256_fmadd_ps(v032, vAbsUc, vC025)), _mm256_sub_ps(vTnew, vTw));
                __m256 vTr  = _mm256_mul_ps(vTw, v001);
                __m256 vTr2 = _mm256_mul_ps(vTr, vTr);
                __m256 vTr4 = _mm256_mul_ps(vTr2, vTr2);
                __m256 vQOut = _mm256_fmadd_ps(vCoolC, _mm256_sub_ps(vTw, vWallAmb),
                                               _mm256_mul_ps(vRadC, _mm256_sub_ps(vTr4, vTa4)));
                __m256 vTwNew = _mm256_fmadd_ps(vDtTh, _mm256_sub_ps(vQIn, vQOut), vTw);
                vTwNew = _mm256_min_ps(vMaxWall, _mm256_max_ps(vWallAmb, vTwNew));
                _mm256_store_ps(&Twall[i], vTwNew);
            }
        } else {
            const __m256 vInTw = _mm256_set1_ps(intakeWallTargetK);
            for (int i = 0; i < N; i += 8) {
                __m256 vU0    = _mm256_load_ps(&u[i]);
                __m256 vU1    = _mm256_loadu_ps(&u[i + 1]);
                __m256 vAbsUc = _mm256_andnot_ps(vSign, _mm256_mul_ps(vHalf, _mm256_add_ps(vU0, vU1)));

                __m256 vPow08 = detail::pow08_ps(_mm256_add_ps(vAbsUc, vOne));
                __m256 vHDt   = _mm256_mul_ps(vWcDt, _mm256_fmadd_ps(vC045, vPow08, vC025));

                __m256 vT     = _mm256_load_ps(&T[i]);
                __m256 vTw    = _mm256_load_ps(&Twall[i]);
                __m256 vRho   = _mm256_load_ps(&rho[i]);

                __m256 vTnew  = _mm256_mul_ps(_mm256_fmadd_ps(vHDt, vTw, vT), detail::rcp_nr_ps(_mm256_add_ps(vOne, vHDt)));
                vTnew = _mm256_min_ps(vMaxT, _mm256_max_ps(vMinT, vTnew));

                __m256 vPabs = _mm256_min_ps(vMaxP, _mm256_max_ps(vMinP, _mm256_mul_ps(_mm256_mul_ps(vRho, vRgas), vTnew)));
                __m256 vC    = detail::sqrt_fast_ps(_mm256_mul_ps(vGammaR, vTnew));

                _mm256_store_ps(&T[i], vTnew);
                _mm256_store_ps(&p[i], _mm256_sub_ps(vPabs, vPatm));
                _mm256_store_ps(&cSound[i], vC);
                _mm256_store_ps(&Twall[i], vInTw);
            }
        }
        p[N] = p[N - 1];
        T[N] = T[N - 1];
        cSound[N] = cSound[N - 1];
    }
};

// ============================================================================
// Complete Multi-Engine Conservative 1D Intake & Exhaust Wave Network
// ============================================================================
struct GT3GasNetwork {
    // --- Intake Side ---
    std::array<AcousticPipe<16>, MAX_CYLINDERS> intakeRunners;
    float plenumP[2]   = { 0.0f, 0.0f };
    float plenumT[2]   = { 298.0f, 298.0f };
    float plenumRho[2] = { 1.18f, 1.18f };
    float resFlap1Vel  = 0.0f;
    float resFlap2Vel  = 0.0f;
    std::array<AcousticPipe<16>, 2> intakeSnorkels;

    // --- Exhaust Side ---
    std::array<AcousticPipe<24>, MAX_CYLINDERS> exhPrimaries;
    float collectorP[2]   = { 0.0f, 0.0f };
    float collectorT[2]   = { 650.0f, 650.0f };
    float collectorRho[2] = { 0.54f, 0.54f };
    std::array<AcousticPipe<16>, 2> exhCollectors;
    float mufflerP[2]     = { 0.0f, 0.0f };
    float mufflerT[2]     = { 560.0f, 560.0f };
    float mufflerRho[2]   = { 0.63f, 0.63f };
    float xPipeCrossVel   = 0.0f;
    float helmholtzP[2]   = { 0.0f, 0.0f };
    float helmholtzT[2]   = { 520.0f, 520.0f };
    float helmholtzRho[2] = { 0.68f, 0.68f };
    float helmholtzU[2]   = { 0.0f, 0.0f };
    std::array<AcousticPipe<16>, 2> exhTailpipes;

    int thermalSubCounter = 0;
    int activeCylinders = 6;
    bool isSingleBank = false;
    bool isSingleExit = false;
    bool mergeAtMuffler = false;
    bool hasActiveExhaust = false;
    bool isITB = true;
    bool isTurbo = false;
    bool isForcedInduction = false;
    bool isBoxer = false;
    EngineLayout cfgLayout = EngineLayout::FlatBoxer6;
    std::array<int, MAX_CYLINDERS> cylBankMap = { 0, 0, 0, 1, 1, 1 };
    int bankCylCount[2] = { 3, 3 };
    float cfgPlenumVol = 0.0075f;
    float cfgCollectorVol = 0.00175f;
    float cfgMufflerVol = 0.0135f;
    float cfgMufflerBaffleDamp = 260.0f;
    float cfgXPipeArea = 0.00145f;

    static inline void stepChamber(
        float& pGauge, float& rho, float& T, float vol, float dt,
        float sumMdot, float sumMdotT, float gammaVal, float Rgas,
        float minPg, float maxPg, float wallT, float wallRate
    ) noexcept {
        constexpr float Patm = static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE);
        const float invVol = 1.0f / vol;
        const float dtInvVol = dt * invVol;
        const float minPabs = Patm + minPg;
        const float maxPabs = Patm + maxPg;

        float rhoNew = std::clamp(rho + sumMdot * dtInvVol, 0.045f, 12.0f);
        float pAbsNew = (Patm + pGauge) + (gammaVal * Rgas * dtInvVol) * sumMdotT;
        pAbsNew = std::clamp(pAbsNew, minPabs, maxPabs);

        float invRhoR = 1.0f / (rhoNew * Rgas);
        float tTmp = std::clamp(pAbsNew * invRhoR, 220.0f, 2200.0f);
        float wDt = wallRate * dt;
        float tNew = std::clamp((tTmp + wDt * wallT) / (1.0f + wDt), 220.0f, 2200.0f);
        float rawPabs = rhoNew * Rgas * tNew;
        pAbsNew = std::clamp(rawPabs, minPabs, maxPabs);

        rho = rhoNew;
        pGauge = pAbsNew - Patm;
        T = (pAbsNew == rawPabs) ? tNew : std::clamp(pAbsNew * invRhoR, 220.0f, 2200.0f);
    }

    void init(const EngineConfig& cfg) {
        constexpr float Patm = static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE);
        constexpr float Rgas = 287.5f;

        activeCylinders = cfg.numCylinders;
        isSingleBank = !cfg.dualBankExhaust;
        isSingleExit = cfg.singleExitExhaust || isSingleBank;
        mergeAtMuffler = cfg.mergeExhaustAtMuffler && !isSingleExit;
        hasActiveExhaust = cfg.hasActiveExhaust;
        isITB = cfg.isITB;
        isTurbo = cfg.hasTurbo;
        isForcedInduction = cfg.hasTurbo || cfg.hasSupercharger;
        isBoxer = (cfg.layout == EngineLayout::FlatBoxer6);
        cfgLayout = cfg.layout;
        cylBankMap = cfg.cylBank;
        bankCylCount[0] = 0; bankCylCount[1] = 0;
        for (int i = 0; i < activeCylinders; ++i) {
            bankCylCount[std::clamp(cylBankMap[i], 0, 1)]++;
        }

        cfgPlenumVol = static_cast<float>(cfg.plenumBankVol);
        cfgCollectorVol = std::clamp(static_cast<float>(cfg.displacementTotal * 0.65), 0.00014f, 0.00175f);
        cfgMufflerVol = static_cast<float>(cfg.exhMufflerVol);
        cfgMufflerBaffleDamp = cfg.mufflerBaffleDamp;
        cfgXPipeArea = cfg.xPipeArea;

        for (int i = 0; i < MAX_CYLINDERS; ++i) {
            intakeRunners[i].init(
                static_cast<float>(cfg.intakeRunnerLen),
                static_cast<float>(cfg.intakeRunnerDiam),
                305.0f, 0.020f, isForcedInduction ? 68.0f : 52.0f
            );
            intakeRunners[i].wallHeatCoeff = 5.5f;
            intakeRunners[i].wallCoolCoeff = (cfg.layout == EngineLayout::ParallelTwin270 || cfg.layout == EngineLayout::SingleCyl) ? 70.0f : 42.0f;

            float primLen = static_cast<float>(std::max(cfg.exhPrimaryLen[i], 0.30));
            exhPrimaries[i].init(
                primLen,
                static_cast<float>(cfg.exhPrimaryDiam),
                700.0f, 0.024f, cfg.hasTurbo ? 55.0f : 58.0f
            );
            exhPrimaries[i].wallHeatCoeff = 3.8f;
            exhPrimaries[i].wallCoolCoeff = 0.06f;
        }

        // ZERO hardcoded bank length asymmetry for symmetric multi-cylinder layouts!
        for (int b = 0; b < 2; ++b) {
            intakeSnorkels[b].init(
                static_cast<float>(cfg.snorkelLen),
                static_cast<float>(cfg.snorkelDiam),
                295.0f, 0.028f, isForcedInduction ? 82.0f : 96.0f
            );
            intakeSnorkels[b].wallHeatCoeff = 4.0f;
            intakeSnorkels[b].wallCoolCoeff = 12.0f;

            exhCollectors[b].init(
                static_cast<float>(cfg.exhCollectorLen),
                static_cast<float>(cfg.exhCollectorDiam),
                660.0f, 0.028f, 32.0f
            );
            exhCollectors[b].wallHeatCoeff = 3.2f;
            exhCollectors[b].catStartCell = 6;
            exhCollectors[b].catEndCell = 13;
            exhCollectors[b].catResistance = cfg.exhCatResistance;

            exhTailpipes[b].init(
                static_cast<float>(cfg.exhTailpipeLen),
                static_cast<float>(cfg.exhTailpipeDiam),
                600.0f, 0.022f, 16.0f
            );
            exhTailpipes[b].wallHeatCoeff = 2.6f;

            plenumP[b] = 0.0f;     plenumT[b] = 298.0f;     plenumRho[b] = Patm / (Rgas * 298.0f);
            collectorP[b] = 0.0f;  collectorT[b] = 620.0f;  collectorRho[b] = Patm / (Rgas * 620.0f);
            mufflerP[b] = 0.0f;    mufflerT[b] = 520.0f;    mufflerRho[b] = Patm / (Rgas * 520.0f);
            helmholtzP[b] = 0.0f;  helmholtzT[b] = 480.0f;  helmholtzRho[b] = Patm / (Rgas * 480.0f);
            helmholtzU[b] = 0.0f;
        }
        resFlap1Vel = 0.0f;
        resFlap2Vel = 0.0f;
        xPipeCrossVel = 0.0f;
        thermalSubCounter = 0;
    }

    // Step entire conservative 1D intake & exhaust wave network by dt (1 / 96,000 s)
    void step(
        float dt,
        const float cylIntakeMdot[MAX_CYLINDERS],
        const float cylExhaustMdot[MAX_CYLINDERS],
        const float cylTempK[MAX_CYLINDERS],
        float itbOpenAreaEff,
        float resFlap1Open,
        float resFlap2Open,
        float exhaustValveOpen,
        float turboBoostGaugePa = 0.0f,
        float turboChargeTempK = 298.0f,
        float turbineNozzleArea = 0.0f // Effective pre-turbine nozzle throat area per bank (m^2) when isTurbo!
    ) noexcept {
        constexpr float Patm = static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE);
        constexpr float gammaIn = 1.395f;
        constexpr float gammaEx = 1.335f;
        constexpr float Rgas = 287.5f;
        constexpr float gammaInR = gammaIn * Rgas;
        constexpr float invGammaInR = 1.0f / gammaInR;
        constexpr float gammaExR = gammaEx * Rgas;
        constexpr float invGammaExR = 1.0f / gammaExR;
        constexpr float T_amb = static_cast<float>(PhysicalConstants::AMBIENT_TEMP);

        const float invDt = 1.0f / dt;
        const int numBanks = isSingleBank ? 1 : 2;
        const int tbFaceIdx = isITB ? 4 : -1;

        // --------------------------------------------------------------------
        // 1. INTAKE NETWORK (Conservative Runners + Plenums + Snorkels / Central TB)
        // --------------------------------------------------------------------
        float plenSumM[2]  = { 0.0f, 0.0f };
        float plenSumMT[2] = { 0.0f, 0.0f };

        for (int i = 0; i < activeCylinders; ++i) {
            auto& r = intakeRunners[i];
            int bank = cylBankMap[i];

            // Face 0 (intake valve): exact mass flux matches cylinder orifice mdot!
            float mFlux0 = -cylIntakeMdot[i] * r.invArea;
            if (mFlux0 == 0.0f) {
                r.u[0] = 0.0f;
            } else {
                float rho0Up = (mFlux0 >= 0.0f) ? (std::max(6000.0f, Patm + r.p[0]) / (Rgas * std::clamp(cylTempK[i], 260.0f, 1800.0f))) : r.rho[0];
                float c0Lim = 0.95f * r.cSound[0];
                r.u[0] = std::clamp(mFlux0 / std::max(rho0Up, 0.05f), -c0Lim, c0Lim);
            }
            float tIn0 = std::clamp(cylTempK[i], 280.0f, 1600.0f); // reversion backflow carries hot cylinder gas

            // Face 16 (plenum junction): momentum update + exact conservative mass flux!
            float dpEnd = r.p[15] - plenumP[bank];
            float rhoEndFace = 0.5f * (r.rho[15] + plenumRho[bank]);
            float uEnd = r.u[16] + (dt * r.invDx / std::max(rhoEndFace, 0.05f)) * dpEnd;
            float cEndLim = 0.95f * r.cSound[15];
            r.u[16] = std::clamp(uEnd / (1.0f + (r.acousticLoss + 0.35f * std::abs(uEnd)) * dt), -cEndLim, cEndLim);

            float rhoNUp = (r.u[16] >= 0.0f) ? r.rho[15] : plenumRho[bank];
            float tNUp   = (r.u[16] >= 0.0f) ? r.T[15]   : plenumT[bank];
            float mFluxN = rhoNUp * r.u[16];

            // Accumulate EXACT opposite flux into plenum[bank]!
            float mdotToPlen = r.area * mFluxN;
            plenSumM[bank]  += mdotToPlen;
            plenSumMT[bank] += mdotToPlen * tNUp;

            if (isITB) {
                r.stepVelocityAVX2Fast<true, false>(dt, tbFaceIdx);
                r.stepInternalThrottle(4, dt, itbOpenAreaEff, gammaIn, Rgas);
                r.stepConservativeContinuityFast<true>(dt, invDt, gammaInR, invGammaInR, Rgas, mFlux0, tIn0, mFluxN, plenumT[bank], tbFaceIdx);
            } else {
                r.stepVelocityAVX2Fast<false, false>(dt, -1);
                r.stepConservativeContinuityFast<false>(dt, invDt, gammaInR, invGammaInR, Rgas, mFlux0, tIn0, mFluxN, plenumT[bank], -1);
            }
        }

        // Plenum resonance crossover + Snorkels (with Central TB at plenum inlet for !isITB!)
        {
            float mCross = 0.0f, mCrossT = 0.0f;
            if (!isSingleBank) {
                float dpPlen = plenumP[0] - plenumP[1];
                float rhoP = 0.5f * (plenumRho[0] + plenumRho[1]);
                float cPlen = 0.95f * std::sqrt(gammaIn * Rgas * 0.5f * (plenumT[0] + plenumT[1]));

                // Common-plenum (!isITB or single-airbox bikes) get wide-open equalizer; GT3 uses dual switchable flaps!
                if (!isITB) {
                    float aEq = 0.0055f;
                    resFlap2Vel = (resFlap2Vel + (dt / (std::max(rhoP, 0.05f) * 0.09f)) * dpPlen) / (1.0f + 35.0f * dt);
                    resFlap2Vel = std::clamp(resFlap2Vel, -cPlen, cPlen);
                    resFlap1Vel = 0.0f;
                    float rhoUp = (resFlap2Vel >= 0.0f) ? plenumRho[0] : plenumRho[1];
                    float tUp   = (resFlap2Vel >= 0.0f) ? plenumT[0]   : plenumT[1];
                    mCross  = aEq * rhoUp * resFlap2Vel;
                    mCrossT = mCross * tUp;
                } else {
                    float a1 = 0.0014f * std::max(resFlap1Open, 0.02f);
                    float damp1 = 28.0f + (1.0f - resFlap1Open) * 1800.0f;
                    resFlap1Vel = (resFlap1Vel + (dt / (std::max(rhoP, 0.05f) * 0.38f)) * dpPlen) / (1.0f + damp1 * dt);
                    resFlap1Vel = std::clamp(resFlap1Vel, -cPlen, cPlen);

                    float a2 = 0.0032f * std::max(resFlap2Open, 0.01f);
                    float damp2 = 22.0f + (1.0f - resFlap2Open) * 2400.0f;
                    resFlap2Vel = (resFlap2Vel + (dt / (std::max(rhoP, 0.05f) * 0.14f)) * dpPlen) / (1.0f + damp2 * dt);
                    resFlap2Vel = std::clamp(resFlap2Vel, -cPlen, cPlen);

                    float qCross = a1 * resFlap1Vel + a2 * resFlap2Vel;
                    float rhoUp = (qCross >= 0.0f) ? plenumRho[0] : plenumRho[1];
                    float tUp   = (qCross >= 0.0f) ? plenumT[0]   : plenumT[1];
                    mCross  = rhoUp * qCross;
                    mCrossT = mCross * tUp;
                }
            }

            float rhoAmbBoost = std::max(6000.0f, Patm + turboBoostGaugePa) / (Rgas * std::max(turboChargeTempK, 220.0f));
            for (int b = 0; b < numBanks; ++b) {
                auto& sn = intakeSnorkels[b];

                if (!isITB) {
                    // Central Throttle Body sits right at the plenum inlet (between snorkel cell 0 & plenum[b])!
                    float bankTbArea = itbOpenAreaEff * static_cast<float>(std::max(bankCylCount[b], 1));
                    float L_tb = std::max(sn.dx, 0.024f);
                    sn.u[0] = solveOrificeFaceVelocity(
                        sn.u[0], dt, L_tb, sn.area, bankTbArea,
                        plenumP[b], plenumT[b], plenumRho[b],
                        sn.p[0],    sn.T[0],    sn.rho[0],
                        gammaIn, Rgas, sn.acousticLoss
                    );
                } else {
                    float dpSn = plenumP[b] - sn.p[0];
                    float rhoSn0 = 0.5f * (plenumRho[b] + sn.rho[0]);
                    float u0 = sn.u[0] + (dt * sn.invDx / std::max(rhoSn0, 0.05f)) * dpSn;
                    float cLim = 0.95f * sn.cSound[0];
                    sn.u[0] = std::clamp(u0 / (1.0f + (sn.acousticLoss + 0.4f * std::abs(u0)) * dt), -cLim, cLim);
                }

                float rho0Up = (sn.u[0] >= 0.0f) ? plenumRho[b] : sn.rho[0];
                float t0Up   = (sn.u[0] >= 0.0f) ? plenumT[b]   : sn.T[0];
                float mFlux0 = rho0Up * sn.u[0];

                sn.stepVelocityAVX2Fast<false, false>(dt);
                sn.stepOpenEndRadiation(dt, turboChargeTempK, turboBoostGaugePa, true, rhoAmbBoost, invDt);

                float rhoNUp = (sn.u[16] >= 0.0f) ? sn.rho[15] : rhoAmbBoost;
                float mFluxN = rhoNUp * sn.u[16];
                sn.stepConservativeContinuityFast<false>(dt, invDt, gammaInR, invGammaInR, Rgas, mFlux0, plenumT[b], mFluxN, turboChargeTempK);

                // Exact conservative plenum update (pulls real turboChargeTempK into plenumT[b]!)
                float mdotSnOut = sn.area * mFlux0;
                float sumM  = plenSumM[b]  - mdotSnOut + ((b == 0) ? -mCross  : mCross);
                float sumMT = plenSumMT[b] - mdotSnOut * t0Up + ((b == 0) ? -mCrossT : mCrossT);
                float plenWallT = isForcedInduction ? std::max(turboChargeTempK, T_amb + 12.0f) : (T_amb + 18.0f);
                stepChamber(plenumP[b], plenumRho[b], plenumT[b], cfgPlenumVol, dt,
                            sumM, sumMT, gammaIn, Rgas, -88000.0f, 260000.0f, plenWallT, 1.5f);
            }
            if (isSingleBank) {
                plenumP[1] = plenumP[0]; plenumT[1] = plenumT[0]; plenumRho[1] = plenumRho[0];
            }
        }

        // --------------------------------------------------------------------
        // 2. EXHAUST NETWORK (2x Substepped Primaries + Conservative Collectors & Mufflers)
        // --------------------------------------------------------------------
        float colSumM[2]  = { 0.0f, 0.0f };
        float colSumMT[2] = { 0.0f, 0.0f };

        const float subDt = 0.5f * dt; // 2x substep on 24-cell primaries keeps CFL < 0.52 at Mach 0.95 & 1500 K!
        const float invSubDt = 2.0f * invDt;
        for (int i = 0; i < activeCylinders; ++i) {
            auto& ex = exhPrimaries[i];
            int bank = cylBankMap[i];

            float portGasT = std::clamp(cylTempK[i] * 0.95f, 380.0f, 1850.0f);
            float invPortRT = 1.0f / (Rgas * portGasT);
            float mFlux0 = cylExhaustMdot[i] * ex.invArea;
            float subDtInvDx = subDt * ex.invDx;
            float halfArea = 0.5f * ex.area;

            for (int sub = 0; sub < 2; ++sub) {
                if (mFlux0 == 0.0f) {
                    ex.u[0] = 0.0f;
                } else {
                    float rho0Up = (mFlux0 >= 0.0f)
                        ? (std::max(6000.0f, Patm + ex.p[0]) * invPortRT)
                        : ex.rho[0];
                    float c0Lim = 0.95f * ex.cSound[0];
                    ex.u[0] = std::clamp(mFlux0 / std::max(rho0Up, 0.05f), -c0Lim, c0Lim);
                }

                float dpEnd = ex.p[23] - collectorP[bank];
                float rhoEnd = 0.5f * (ex.rho[23] + collectorRho[bank]);
                float uEnd = ex.u[24] + (subDtInvDx / std::max(rhoEnd, 0.05f)) * dpEnd;
                float cEndLim = 0.95f * ex.cSound[23];
                ex.u[24] = std::clamp(uEnd / (1.0f + (ex.acousticLoss + 0.35f * std::abs(uEnd)) * subDt), -cEndLim, cEndLim);

                float rhoNUp = (ex.u[24] >= 0.0f) ? ex.rho[23] : collectorRho[bank];
                float tNUp   = (ex.u[24] >= 0.0f) ? ex.T[23]   : collectorT[bank];
                float mFluxN = rhoNUp * ex.u[24];

                // Average the two half-step fluxes into collector[bank]
                float mdotToCol = halfArea * mFluxN;
                colSumM[bank]  += mdotToCol;
                colSumMT[bank] += mdotToCol * tNUp;

                ex.stepVelocityAVX2Fast<false, false>(subDt);
                if (sub == 0) {
                    ex.stepConservativeContinuityFast<false, false>(subDt, invSubDt, gammaExR, invGammaExR, Rgas, mFlux0, portGasT, mFluxN, collectorT[bank]);
                } else {
                    ex.stepConservativeContinuityFast<false, true>(subDt, invSubDt, gammaExR, invGammaExR, Rgas, mFlux0, portGasT, mFluxN, collectorT[bank]);
                }
            }
        }

        // Collectors + Mid-pipes (with physical CT12B turbine nozzle restriction on turbocharged engines!)
        float mufInM[2]  = { 0.0f, 0.0f };
        float mufInMT[2] = { 0.0f, 0.0f };

        for (int b = 0; b < numBanks; ++b) {
            auto& col = exhCollectors[b];
            int mufTargetBank = (isSingleExit || mergeAtMuffler) ? 0 : b;

            if (isTurbo && turbineNozzleArea > 1e-6f) {
                // Physical pre-turbine nozzle throat restriction creating authentic 90-210 kPa EMP!
                float L_turb = std::max(col.dx, 0.045f);
                col.u[0] = solveOrificeFaceVelocity(
                    col.u[0], dt, L_turb, col.area, turbineNozzleArea,
                    collectorP[b], collectorT[b], collectorRho[b],
                    col.p[0],      col.T[0],      col.rho[0],
                    gammaEx, Rgas, col.acousticLoss
                );
            } else {
                float dpIn = collectorP[b] - col.p[0];
                float rho0Face = 0.5f * (collectorRho[b] + col.rho[0]);
                float u0 = col.u[0] + (dt * col.invDx / std::max(rho0Face, 0.05f)) * dpIn;
                float c0Lim = 0.95f * col.cSound[0];
                col.u[0] = std::clamp(u0 / (1.0f + (col.acousticLoss + 0.35f * std::abs(u0)) * dt), -c0Lim, c0Lim);
            }

            float dpOut = col.p[15] - mufflerP[mufTargetBank];
            float rhoNFace = 0.5f * (col.rho[15] + mufflerRho[mufTargetBank]);
            float uN = col.u[16] + (dt * col.invDx / std::max(rhoNFace, 0.05f)) * dpOut;
            float cNLim = 0.95f * col.cSound[15];
            col.u[16] = std::clamp(uN / (1.0f + (col.acousticLoss + 0.35f * std::abs(uN)) * dt), -cNLim, cNLim);

            float rho0Up = (col.u[0] >= 0.0f) ? collectorRho[b] : col.rho[0];
            float t0Up   = (col.u[0] >= 0.0f) ? collectorT[b]   : col.T[0];
            float mFlux0 = rho0Up * col.u[0];

            float rhoNUp = (col.u[16] >= 0.0f) ? col.rho[15] : mufflerRho[mufTargetBank];
            float tNUp   = (col.u[16] >= 0.0f) ? col.T[15]   : mufflerT[mufTargetBank];
            float mFluxN = rhoNUp * col.u[16];

            // Accumulate EXACT exit flux into target muffler (merges both banks into muffler[0] if singleExit!)
            float mdotToMuf = col.area * mFluxN;
            mufInM[mufTargetBank]  += mdotToMuf;
            mufInMT[mufTargetBank] += mdotToMuf * tNUp;

            col.stepVelocityAVX2Fast<false, true>(dt);
            // Reverse flow at collector exit pulls HOT mufflerT[mufTargetBank], NEVER 293.15 K!!
            col.stepConservativeContinuityFast<false>(dt, invDt, gammaExR, invGammaExR, Rgas, mFlux0, collectorT[b], mFluxN, mufflerT[mufTargetBank]);

            float mdotColOut = col.area * mFlux0;
            stepChamber(collectorP[b], collectorRho[b], collectorT[b], cfgCollectorVol, dt,
                        colSumM[b] - mdotColOut, colSumMT[b] - mdotColOut * t0Up,
                        gammaEx, Rgas, -65000.0f, 380000.0f, 520.0f, 0.25f);
        }

        // Rear Silencer + 135 Hz Anti-Drone Helmholtz + Sport X-Pipe Bypass + Tailpipes
        {
            const int numOutBanks = isSingleExit ? 1 : 2;
            const bool sharedMuf = isSingleExit || mergeAtMuffler;
            float mX = 0.0f, mXT = 0.0f;
            if (numOutBanks == 2 && !mergeAtMuffler) {
                float dpX = mufflerP[0] - mufflerP[1];
                float rhoM = 0.5f * (mufflerRho[0] + mufflerRho[1]);
                float cMuf = 0.95f * std::sqrt(gammaEx * Rgas * 0.5f * (mufflerT[0] + mufflerT[1]));
                float xDamp = 48.0f + (1.0f - exhaustValveOpen) * 900.0f;
                xPipeCrossVel = (xPipeCrossVel + (dt / (std::max(rhoM, 0.05f) * 0.22f)) * dpX) / (1.0f + xDamp * dt);
                xPipeCrossVel = std::clamp(xPipeCrossVel, -cMuf, cMuf);
                float rhoUp = (xPipeCrossVel >= 0.0f) ? mufflerRho[0] : mufflerRho[1];
                float tUp   = (xPipeCrossVel >= 0.0f) ? mufflerT[0]   : mufflerT[1];
                mX  = cfgXPipeArea * rhoUp * xPipeCrossVel;
                mXT = mX * tUp;
            } else {
                xPipeCrossVel = 0.0f;
            }

            float vEff = (sharedMuf ? cfgMufflerVol : (0.5f * cfgMufflerVol)) * (1.0f - 0.80f * exhaustValveOpen);
            float baffleDamp = 22.0f + (1.0f - exhaustValveOpen) * cfgMufflerBaffleDamp;
            float helmScale = std::clamp(cfgMufflerVol / 0.0135f, 0.14f, 1.5f);
            float rhoAmb = Patm / (Rgas * T_amb);
            float sharedTpOutM = 0.0f, sharedTpOutMT = 0.0f;
            float sharedHelmM = 0.0f, sharedHelmMT = 0.0f;

            for (int b = 0; b < numOutBanks; ++b) {
                auto& tp = exhTailpipes[b];
                const int mb = sharedMuf ? 0 : b;

                float mHelm = 0.0f, tHUp = mufflerT[mb];
                if (!mergeAtMuffler || b == 0) {
                    float helmActive = 1.0f - 0.85f * exhaustValveOpen;
                    float aNeck = 0.0012f * helmScale * helmActive;
                    float dpH = mufflerP[mb] - helmholtzP[b];
                    float rhoH = 0.5f * (mufflerRho[mb] + helmholtzRho[b]);
                    float cH = 0.95f * std::sqrt(gammaEx * Rgas * std::max(mufflerT[mb], 260.0f));
                    helmholtzU[b] = (helmholtzU[b] + (dt / (std::max(rhoH, 0.05f) * 0.14f)) * dpH) / (1.0f + 95.0f * dt);
                    helmholtzU[b] = std::clamp(helmholtzU[b], -cH, cH);
                    float rhoHUp = (helmholtzU[b] >= 0.0f) ? mufflerRho[mb] : helmholtzRho[b];
                    tHUp = (helmholtzU[b] >= 0.0f) ? mufflerT[mb] : helmholtzT[b];
                    mHelm = aNeck * rhoHUp * helmholtzU[b];
                    stepChamber(helmholtzP[b], helmholtzRho[b], helmholtzT[b], 0.0032f * helmScale, dt,
                                mHelm, mHelm * tHUp, gammaEx, Rgas, -60000.0f, 200000.0f, 440.0f, 0.4f);
                }

                if (hasActiveExhaust && exhaustValveOpen < 0.96f) {
                    // Real active exhaust flap diverts flow through restricted baffled passages (~38% open bypass area!)
                    float valveAreaEff = tp.area * (0.34f + 0.66f * exhaustValveOpen);
                    float L_vlv = std::max(tp.dx, 0.035f);
                    tp.u[0] = solveOrificeFaceVelocity(
                        tp.u[0], dt, L_vlv, tp.area, valveAreaEff,
                        mufflerP[mb], mufflerT[mb], mufflerRho[mb],
                        tp.p[0],      tp.T[0],      tp.rho[0],
                        gammaEx, Rgas, baffleDamp
                    );
                } else {
                    float dpTp = mufflerP[mb] - tp.p[0];
                    float rhoTp0 = 0.5f * (mufflerRho[mb] + tp.rho[0]);
                    float u0 = tp.u[0] + (dt * tp.invDx / std::max(rhoTp0, 0.05f)) * dpTp;
                    float c0Lim = 0.95f * tp.cSound[0];
                    tp.u[0] = std::clamp(u0 / (1.0f + (baffleDamp + 0.3f * std::abs(u0)) * dt), -c0Lim, c0Lim);
                }

                float rho0Up = (tp.u[0] >= 0.0f) ? mufflerRho[mb] : tp.rho[0];
                float t0Up   = (tp.u[0] >= 0.0f) ? mufflerT[mb]   : tp.T[0];
                float mFlux0 = rho0Up * tp.u[0];

                tp.stepVelocityAVX2Fast<false, false>(dt);
                tp.stepOpenEndRadiation(dt, T_amb, 0.0f, false, rhoAmb, invDt);

                float rhoNUp = (tp.u[16] >= 0.0f) ? tp.rho[15] : rhoAmb;
                float mFluxN = rhoNUp * tp.u[16];
                tp.stepConservativeContinuityFast<false>(dt, invDt, gammaExR, invGammaExR, Rgas, mFlux0, mufflerT[mb], mFluxN, T_amb);

                float mdotTpOut = tp.area * mFlux0;
                if (mergeAtMuffler) {
                    sharedTpOutM  += mdotTpOut;
                    sharedTpOutMT += mdotTpOut * t0Up;
                    sharedHelmM   += mHelm;
                    sharedHelmMT  += mHelm * tHUp;
                } else {
                    float sumM  = mufInM[b]  - mdotTpOut - mHelm + ((b == 0) ? -mX  : mX);
                    float sumMT = mufInMT[b] - mdotTpOut * t0Up - mHelm * tHUp + ((b == 0) ? -mXT : mXT);
                    stepChamber(mufflerP[b], mufflerRho[b], mufflerT[b], vEff, dt,
                                sumM, sumMT, gammaEx, Rgas, -60000.0f, 300000.0f, 460.0f, 0.3f);
                }
            }

            if (mergeAtMuffler) {
                stepChamber(mufflerP[0], mufflerRho[0], mufflerT[0], vEff, dt,
                            mufInM[0] - sharedTpOutM - sharedHelmM,
                            mufInMT[0] - sharedTpOutMT - sharedHelmMT,
                            gammaEx, Rgas, -60000.0f, 300000.0f, 460.0f, 0.3f);
                mufflerP[1] = mufflerP[0];
                mufflerT[1] = mufflerT[0];
                mufflerRho[1] = mufflerRho[0];
            }

            if (isSingleExit) {
                mufflerP[1] = mufflerP[0];
                mufflerT[1] = mufflerT[0];
                mufflerRho[1] = mufflerRho[0];
                exhTailpipes[1].radiatedPressure = exhTailpipes[0].radiatedPressure;
                exhTailpipes[1].exitFlowEnvelope = exhTailpipes[0].exitFlowEnvelope;
                exhTailpipes[1].u[16] = exhTailpipes[0].u[16];
                exhTailpipes[1].T[0] = exhTailpipes[0].T[0];
                exhTailpipes[1].T[15] = exhTailpipes[0].T[15];
                for (int k = 0; k < 16; ++k) exhTailpipes[1].p[k] = exhTailpipes[0].p[k];
            }
        }

        // --------------------------------------------------------------------
        // 3. ISOCHORIC WALL HEAT TRANSFER & HEADER METAL TEMP ODE (12 kHz)
        //    (Strictly separates wallAmbientTempK=293.15 K from gas boundary T!)
        // --------------------------------------------------------------------
        if (++thermalSubCounter >= 8) {
            thermalSubCounter = 0;
            float dtTh = dt * 8.0f;
            for (int i = 0; i < activeCylinders; ++i) {
                float runWallT = std::max(T_amb + intakeRunners[i].wallCoolCoeff, turboChargeTempK);
                intakeRunners[i].stepWallHeat(dtTh, gammaIn, Rgas, T_amb, runWallT, false);
                exhPrimaries[i].stepWallHeat(dtTh, gammaEx, Rgas, T_amb, T_amb, true);
            }
            for (int b = 0; b < numBanks; ++b) {
                float snWallT = isForcedInduction ? turboChargeTempK : (T_amb + intakeSnorkels[b].wallCoolCoeff);
                intakeSnorkels[b].stepWallHeat(dtTh, gammaIn, Rgas, T_amb, snWallT, false);
                exhCollectors[b].stepWallHeat(dtTh, gammaEx, Rgas, T_amb, T_amb, true);
            }
            int numOutBanks = isSingleExit ? 1 : 2;
            for (int b = 0; b < numOutBanks; ++b) {
                exhTailpipes[b].stepWallHeat(dtTh, gammaEx, Rgas, T_amb, T_amb, true);
            }
        }
    }
};

} // namespace gt3
