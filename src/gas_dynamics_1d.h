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

// High-accuracy (< 3e-6 rel err) AVX2 x^0.8 for x >= 1.0f (used in 3 kHz Dittus-Boelter wall convection)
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
    float gammaVal, float Rgas, float acLoss,
    float pAmb = static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE)
) noexcept {
    float pL = std::max(6000.0f, pAmb + pL_g);
    float pR = std::max(6000.0f, pAmb + pR_g);
    float dp = pL - pR; // positive pushes flow L -> R (+x)
    float clampedArea = std::max(openAreaEff, 3.0e-8f);
    float rhoUp = (dp >= 0.0f) ? rhoL : rhoR;
    float tUp   = (dp >= 0.0f) ? TL   : TR;
    float sqrtRT = std::sqrt(Rgas * std::max(tUp, 220.0f));
    float sqrtG  = std::sqrt(std::clamp(gammaVal, 1.25f, 1.45f));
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
//   - Exact conservative mass & enthalpy flux + smooth per-tick 96 kHz FMA thermal relaxation
//     (ZERO 12 kHz thermal-step spur!) + smooth advective end-slug monopole radiation!
// ============================================================================
template <int N>
struct alignas(32) AcousticPipe {
    static_assert(N % 8 == 0 && N >= 8, "Pipe cell count N must be a multiple of 8 for AVX2");

    alignas(32) float p[N + 8]{};       // gauge pressure (Pa) - padded for safe AVX2 loads
    alignas(32) float rho[N + 8]{};     // cell gas density (kg/m^3) - strictly conserved!
    alignas(32) float u[N + 8]{};       // face velocity (m/s), valid indices 0..N
    alignas(32) float T[N + 8]{};       // local gas temperature (K)
    alignas(32) float Twall[N + 8]{};   // pipe metal wall temperature (K)
    alignas(32) float hRate[N + 8]{};   // cached convective heat relaxation rate (1/s), updated at 3 kHz, applied smoothly @ 96 kHz!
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
    float radMonopoleArea = 0.000156f;  // Cached area / (4 * pi) for true dynamic mass-flux monopole!
    float acousticLoss = 22.0f;         // Visco-thermal Kirchhoff acoustic boundary layer damping (1/s)
    float wallHeatCoeff = 35.0f;        // Gas-to-wall convective heat transfer scaling
    float wallCoolCoeff = 0.12f;        // Wall-to-ambient cooling rate (1/s) or intake port delta-T
    float catResistance = 0.0f;         // Optional porous catalyst/GPF viscous damping (1/s)
    int   catStartCell = -1;
    int   catEndCell = -1;

    // Levine-Schwinger open-end radiation state (advective slug density -> ZERO zero-crossing clicks!)
    float radSlugRho = 1.2041f;
    float radPrevU = 0.0f;
    float radPrevFlux = 0.0f;
    float radFilterState = 0.0f;
    float radiatedPressure = 0.0f;      // Far-field acoustic monopole pressure (Pa) at 1m reference
    float exitFlowEnvelope = 0.0f;      // Raw exit volume velocity (m^3/s) for low-freq rumble

    void init(float len, float diam, float initTempK, float fDarcy = 0.024f, float acLoss = 18.0f,
              float pAmb = static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE)) {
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
        radMonopoleArea = area / static_cast<float>(FOUR_PI);
        // Physical Kirchhoff thermoviscous wall damping scales inversely with small pipe diameter
        float kirchhoffScale = std::clamp(std::sqrt(0.045f / std::max(diam, 0.015f)), 0.75f, 1.85f);
        acousticLoss = acLoss * kirchhoffScale;
        radPrevU = 0.0f;
        radPrevFlux = 0.0f;
        radFilterState = 0.0f;
        radiatedPressure = 0.0f;
        exitFlowEnvelope = 0.0f;

        for (int i = 0; i < N + 8; ++i) {
            p[i] = 0.0f;
            u[i] = 0.0f;
            T[i] = initTempK;
            Twall[i] = std::min(initTempK, 360.0f);
            hRate[i] = 0.0f;
        }
        updateGasProperties(1.36f, 287.5f, pAmb);
        radSlugRho = rho[N - 1];
    }

    // Re-synchronize rho and cSound from (p, T) via AVX2 (used at init/reset)
    void updateGasProperties(float gammaBase, float Rgas,
                             float pAmb = static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE)) noexcept {
        const __m256 vGammaR = _mm256_set1_ps(gammaBase * Rgas);
        const __m256 vR = _mm256_set1_ps(Rgas);
        const __m256 vPatm = _mm256_set1_ps(pAmb);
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
    template <bool HasThrottle = false, bool HasCat = false>
    __attribute__((always_inline)) inline void stepVelocityAVX2Fast(float dt, int throttleFaceIdx = -1) noexcept {
        const float dtInvDx = dt * invDx;
        const float halfFOverD_dt = halfFOverD * dt;
        const float viscDt = acousticLoss * dt;

        const __m256 vDtInvDx = _mm256_set1_ps(dtInvDx);
        const __m256 vHalfFD = _mm256_set1_ps(halfFOverD_dt);
        const __m256 vOnePlusVisc = _mm256_set1_ps(1.0f + viscDt);
        const __m256 vSignMask = _mm256_set1_ps(-0.0f);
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

            __m256 vInvSum  = detail::rcp_nr_ps(_mm256_add_ps(vRhoL, vRhoR));
            __m256 vInvRhoF = _mm256_add_ps(vInvSum, vInvSum);
            __m256 vDp      = _mm256_sub_ps(vP_R, vP_L);

            __m256 vDuBack  = _mm256_sub_ps(vU, vUm1);
            __m256 vDuFwd   = _mm256_sub_ps(vUp1, vU);
            __m256 vDuUpw   = _mm256_blendv_ps(vDuBack, vDuFwd, vU);
            __m256 vConv    = _mm256_mul_ps(vU, vDuUpw);

            __m256 vFlux  = _mm256_fmadd_ps(vInvRhoF, vDp, vConv);
            __m256 vUnum  = _mm256_fnmadd_ps(vDtInvDx, vFlux, vU);

            __m256 vAbsU  = _mm256_andnot_ps(vSignMask, vU);
            __m256 vDenom = _mm256_fmadd_ps(vHalfFD, vAbsU, vOnePlusVisc);
            __m256 vUnew  = _mm256_mul_ps(vUnum, detail::rcp_nr_ps(vDenom));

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

        if constexpr (HasCat) {
            if (catResistance > 0.0f && catStartCell >= 1 && catEndCell < N) {
                float damp = 1.0f / (1.0f + catResistance * dt);
                for (int f = catStartCell; f <= catEndCell; ++f) {
                    u[f] *= damp;
                }
            }
        }
    }

    void stepVelocityAVX2(float dt, int throttleFaceIdx = -1) noexcept {
        if (throttleFaceIdx >= 1) stepVelocityAVX2Fast<true, true>(dt, throttleFaceIdx);
        else if (catResistance > 0.0f) stepVelocityAVX2Fast<false, true>(dt, -1);
        else stepVelocityAVX2Fast<false, false>(dt, -1);
    }

    // Exact Conservative Mass & Enthalpy Continuity + Smooth Per-Tick Thermal Relaxation (ZERO 12 kHz spur!)
    template <bool HasThrottle = false, bool UpdateCSound = true>
    __attribute__((always_inline)) inline void stepConservativeContinuityFast(
        float dt, float invDt, float gammaR, float invGammaR, float Rgas,
        float mFlux0, float T_in0,
        float mFluxN, float T_inN,
        int throttleFaceIdx = -1,
        float pAmb = static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE)
    ) noexcept {
        const float dtInvDx = dt * invDx;
        const float diffCoeff = diffBase * invDt;
        const float diffInvGammaR = diffCoeff * invGammaR;

        const float hFlux0 = mFlux0 * ((mFlux0 >= 0.0f) ? T_in0 : T[0]);
        const float hFluxN = mFluxN * ((mFluxN >= 0.0f) ? T[N - 1] : T_inN);

        const __m256 vDt        = _mm256_set1_ps(dt);
        const __m256 vDiff      = _mm256_set1_ps(diffCoeff);
        const __m256 vDiffInvGR = _mm256_set1_ps(diffInvGammaR);
        const __m256 vDtInvDx   = _mm256_set1_ps(dtInvDx);
        const __m256 vGrDtInvDx = _mm256_set1_ps(gammaR * dtInvDx);
        const __m256 vPatm      = _mm256_set1_ps(pAmb);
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

            __m256 vRhoL = _mm256_load_ps(&rho[i]);
            __m256 vPL   = _mm256_load_ps(&p[i]);
            __m256 vTL   = _mm256_load_ps(&T[i]);

            __m256 vU    = _mm256_loadu_ps(&u[f]);
            __m256 vRhoR = _mm256_loadu_ps(&rho[f]);
            __m256 vTR   = _mm256_loadu_ps(&T[f]);
            __m256 vPR   = _mm256_loadu_ps(&p[f]);

            // Upwind selection needs only the sign bit. For signed zero
            // either upstream state produces exactly zero advective flux.
            __m256 vRhoUp = _mm256_blendv_ps(vRhoL, vRhoR, vU);
            __m256 vTUp   = _mm256_blendv_ps(vTL,   vTR,   vU);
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

            if (c == CHUNKS - 1) {
                vFmR = _mm256_blend_ps(vFmR, _mm256_set1_ps(mFluxN), 0x80);
                vFhR = _mm256_blend_ps(vFhR, _mm256_set1_ps(hFluxN), 0x80);
            }

            __m256 vFmL = detail::shift_right_1_ps(vPrevFm, vFmR);
            __m256 vFhL = detail::shift_right_1_ps(vPrevFh, vFhR);
            vPrevFm = vFmR;
            vPrevFh = vFhR;

            __m256 vRhoNew  = _mm256_fnmadd_ps(vDtInvDx,   _mm256_sub_ps(vFmR, vFmL), vRhoL);
            __m256 vPabsNew = _mm256_fnmadd_ps(vGrDtInvDx, _mm256_sub_ps(vFhR, vFhL), _mm256_add_ps(vPatm, vPL));

            vRhoNew  = _mm256_min_ps(vMaxRho, _mm256_max_ps(vMinRho, vRhoNew));
            vPabsNew = _mm256_min_ps(vMaxP,   _mm256_max_ps(vMinP,   vPabsNew));

            __m256 vRhoRNew = _mm256_mul_ps(vRhoNew, vRgas);
            __m256 vTraw    = _mm256_mul_ps(vPabsNew, detail::rcp_nr_ps(vRhoRNew));
            __m256 vTnew    = _mm256_min_ps(vMaxT, _mm256_max_ps(vMinT, vTraw));

            // Smooth per-tick 96 kHz isochoric wall heat relaxation (mass rho strictly conserved, ZERO 12 kHz pressure jump!)
            __m256 vHDt = _mm256_mul_ps(_mm256_load_ps(&hRate[i]), vDt);
            __m256 vTw  = _mm256_load_ps(&Twall[i]);
            // h*dt < 0.002 for these rates. The explicit convex update
            // preserves a uniform temperature exactly, including at rest.
            vTnew = _mm256_fmadd_ps(vHDt, _mm256_sub_ps(vTw,vTnew), vTnew);
            vPabsNew = _mm256_min_ps(vMaxP, _mm256_max_ps(vMinP, _mm256_mul_ps(vRhoRNew, vTnew)));

            _mm256_store_ps(&rho[i], vRhoNew);
            _mm256_store_ps(&p[i],   _mm256_sub_ps(vPabsNew, vPatm));
            _mm256_store_ps(&T[i],   vTnew);
            if constexpr (UpdateCSound) {
                __m256 vC2 = _mm256_mul_ps(vGammaR, vTnew);
                __m256 vC  = detail::sqrt_fast_ps(vC2);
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

    void stepConservativeContinuity(
        float dt, float gammaVal, float Rgas,
        float mFlux0, float T_in0,
        float mFluxN, float T_inN,
        int throttleFaceIdx = -1,
        float pAmb = static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE)
    ) noexcept {
        float gammaR = gammaVal * Rgas;
        if (throttleFaceIdx >= 1) {
            stepConservativeContinuityFast<true>(dt, 1.0f / dt, gammaR, 1.0f / gammaR, Rgas, mFlux0, T_in0, mFluxN, T_inN, throttleFaceIdx, pAmb);
        } else {
            stepConservativeContinuityFast<false>(dt, 1.0f / dt, gammaR, 1.0f / gammaR, Rgas, mFlux0, T_in0, mFluxN, T_inN, -1, pAmb);
        }
    }

    void stepInternalThrottle(int f, float dt, float openAreaEff, float gammaVal, float Rgas, float pAmb) noexcept {
        float L_eff = std::max(dx, 0.024f);
        u[f] = solveOrificeFaceVelocity(
            u[f], dt, L_eff, area, openAreaEff,
            p[f - 1], T[f - 1], rho[f - 1],
            p[f],     T[f],     rho[f],
            gammaVal, Rgas, acousticLoss, pAmb
        );
    }

    // Levine-Schwinger (1948) Open Circular Pipe End Boundary & True Dynamic Hot-Gas Monopole Radiation
    //   - Smooth advective end-slug density radSlugRho -> ZERO zero-crossing step clicks!
    //   - C^inf smooth inflow/outflow jet loss blend across u = 0!
    //   - Hot/cold acoustic impedance transmission T_imp = 2*Z_amb / (Z_exh + Z_amb) + stack buoyancy (gravity)!
    void stepOpenEndRadiation(
        float dt,
        float pAmb = static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE),
        float ambientTempK = 293.15f,
        float ambientGaugePa = 0.0f,
        bool isIntake = false,
        float precompRhoAmb = -1.0f,
        float invDtIn = -1.0f,
        float gravityVal = static_cast<float>(PhysicalConstants::GRAVITY),
        float precompCAmb = 343.21f
    ) noexcept {
        const float invDt = (invDtIn > 0.0f) ? invDtIn : (1.0f / dt);
        float rhoCell = rho[N - 1];
        float rhoAmb = (precompRhoAmb > 0.0f)
            ? precompRhoAmb
            : (std::max(6000.0f, pAmb + ambientGaugePa) / (287.5f * std::max(ambientTempK, 220.0f)));
        float uOld = u[N];

        // Smooth physical advective end-plug density across flow reversals (eliminates 2.2x-3.86x rhoFace click!)
        float rhoUp = (uOld >= 0.0f) ? rhoCell : rhoAmb;
        float flushAlpha = std::clamp((std::abs(uOld) + 10.0f) * dt * radInvLInertia, 0.0f, 0.22f);
        radSlugRho += flushAlpha * (rhoUp - radSlugRho);
        float rhoFace = std::max(radSlugRho, 0.05f);
        float c = cSound[N - 1];

        float tau = (radEndL * 1.15f) / std::max(c, 300.0f);
        float alpha = dt / (tau + dt);

        float pRadBack = 0.55f * rhoFace * c * (uOld - radFilterState);
        // Fast CRT-free C^1 smooth outflow/inflow K_jet transition (zero slope kink at u = 0!)
        float xBlend = uOld * 0.35f;
        float sOut = 0.5f + 0.5f * (xBlend / (1.0f + std::abs(xBlend)));
        float kEff = isIntake
            ? (sOut * 0.14f - (1.0f - sOut) * 0.06f)
            : (sOut * 0.08f - (1.0f - sOut) * 0.65f);
        float pJetLoss = kEff * rhoFace * (uOld * uOld);

        // Hydrostatic exhaust stack buoyancy draft (gravity g * delta_rho * delta_z)
        float pBuoy = isIntake ? 0.0f : ((rhoAmb - rhoFace) * gravityVal * 0.14f);

        float du = (dt * radInvLInertia / rhoFace) * ((p[N - 1] - ambientGaugePa + pBuoy) - pRadBack - pJetLoss);
        float uNew = (uOld + du) / (1.0f + (halfFOverD * std::abs(uOld) + acousticLoss) * dt);
        float cLim = 0.95f * c;
        uNew = std::clamp(uNew, -cLim, cLim);
        u[N] = uNew;

        radFilterState += alpha * (uNew - radFilterState);

        // Exact dynamic hot-gas mass-flux monopole with hot/cold acoustic impedance transmission (zero sqrt!)
        float zCell = rhoFace * std::max(c, 220.0f);
        float zAmb  = rhoAmb * precompCAmb;
        float tImp  = (2.0f * zAmb) / std::max(zCell + zAmb, 10.0f);
        float flux  = rhoFace * uNew;
        float dFluxDt = (flux - radPrevFlux) * invDt;
        radPrevFlux = flux;
        radPrevU = uNew;
        radiatedPressure = radMonopoleArea * tImp * dFluxDt;
        exitFlowEnvelope = uNew * area;
    }

    // 3 kHz Dittus-Boelter Convective Rate & Pipe Metal Wall ODE (ONLY updates hRate[] & Twall[], NEVER jumps p[]!)
    void updateWallHeatRates(float dtTh, float wallAmbientTempK, float intakeWallTargetK, bool isExhaust, float airspeedCoolBoost = 0.0f) noexcept {
        const __m256 vHalf   = _mm256_set1_ps(0.5f);
        const __m256 vOne    = _mm256_set1_ps(1.0f);
        const __m256 vSign   = _mm256_set1_ps(-0.0f);
        const __m256 vWc     = _mm256_set1_ps(wallHeatCoeff);
        const __m256 vC025   = _mm256_set1_ps(0.25f);
        const __m256 vC045   = _mm256_set1_ps(0.045f);
        const __m256 vAlphaH = _mm256_set1_ps(dtTh/(0.0103f+dtTh)); // ~10 ms turbulent boundary-layer thermal inertia (zero 12 kHz stairstep!)

        if (isExhaust) {
            const float ta = wallAmbientTempK * 0.001f;
            const float ta4 = ta * ta * ta * ta;
            const __m256 vDtTh    = _mm256_set1_ps(dtTh);
            const __m256 vWallAmb = _mm256_set1_ps(wallAmbientTempK);
            const __m256 vMaxWall = _mm256_set1_ps(1280.0f);
            const __m256 vCoolC   = _mm256_set1_ps(wallCoolCoeff + airspeedCoolBoost);
            const __m256 vRadC    = _mm256_set1_ps(6.5f);
            const __m256 vTa4     = _mm256_set1_ps(ta4);
            const __m256 v001     = _mm256_set1_ps(0.001f);
            const __m256 v014     = _mm256_set1_ps(0.14f);
            const __m256 v032     = _mm256_set1_ps(0.032f);

            for (int i = 0; i < N; i += 8) {
                __m256 vU0    = _mm256_load_ps(&u[i]);
                __m256 vU1    = _mm256_loadu_ps(&u[i + 1]);
                __m256 vAbsUc = _mm256_andnot_ps(vSign, _mm256_mul_ps(vHalf, _mm256_add_ps(vU0, vU1)));

                __m256 vPow08 = detail::pow08_ps(_mm256_add_ps(vAbsUc, vOne));
                __m256 vH     = _mm256_mul_ps(vWc, _mm256_fmadd_ps(vC045, vPow08, vC025));
                __m256 vHOld  = _mm256_load_ps(&hRate[i]);
                _mm256_store_ps(&hRate[i], _mm256_fmadd_ps(vAlphaH, _mm256_sub_ps(vH, vHOld), vHOld));

                __m256 vT   = _mm256_load_ps(&T[i]);
                __m256 vTw  = _mm256_load_ps(&Twall[i]);
                __m256 vQIn = _mm256_mul_ps(_mm256_mul_ps(v014, _mm256_fmadd_ps(v032, vAbsUc, vC025)), _mm256_sub_ps(vT, vTw));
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
                __m256 vH     = _mm256_mul_ps(vWc, _mm256_fmadd_ps(vC045, vPow08, vC025));
                __m256 vHOld  = _mm256_load_ps(&hRate[i]);
                _mm256_store_ps(&hRate[i], _mm256_fmadd_ps(vAlphaH, _mm256_sub_ps(vH, vHOld), vHOld));
                _mm256_store_ps(&Twall[i], vInTw);
            }
        }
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
    AcousticPipe<16> scInletPipe; // Hellcat 0.42 m x 98 mm Air-Catcher cold-air inlet duct!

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
    float colAcU[2]       = { 0.0f, 0.0f }, colAcPcap[2] = { 0.0f, 0.0f };
    float mufAcU[2]       = { 0.0f, 0.0f }, mufAcPcap[2] = { 0.0f, 0.0f };
    float primUnburnedFuel[2] = { 0.0f, 0.0f }; // WOT shift spark-cut unburned fuel advecting down primaries (kg)
    float colUnburnedFuel[2]  = { 0.0f, 0.0f }; // Collector unburned fuel reservoir for 1D-CFD shift deflagration (kg)
    float lastDetQDot[2]      = { 0.0f, 0.0f }; // Live collector deflagration heat release (W/bank; 0 outside shift crack)
    std::array<AcousticPipe<32>, 2> exhTailpipes; // N=32 cells -> resolves waves up to ~6.9 kHz with organic Euler steepening!

    // Chamber metal in kelvin. Double precision preserves small increments.
    double silencerWallK[2]{}, manifoldWallK[2]{};
    float colWallRate{}, mufWallRate{}, shellVol{}, activeVol{};
    int thermalSubCounter = 0;
    int activeCylinders = 6;
    bool isSingleBank = false;
    bool isSingleIntakePlenum = false;
    bool isSingleExit = false;
    bool mergeAtMuffler = false;
    bool hasActiveExhaust = false;
    bool hasHelmholtzDroneTrap = false;
    bool xPipeAtCollector = false;
    bool isITB = true;
    bool isTurbo = false;
    bool isSupercharged = false;
    bool isForcedInduction = false;
    bool isBoxer = false;
    bool isV12 = false;
    bool isMotorcycle = false;
    EngineLayout cfgLayout = EngineLayout::FlatBoxer6;
    std::array<int, MAX_CYLINDERS> cylBankMap = { 0, 0, 0, 1, 1, 1 };
    int bankCylCount[2] = { 3, 3 };
    float cfgPlenumVol = 0.0075f;
    float cfgCollectorVol = 0.00175f;
    float cfgMufflerVol = 0.0135f;
    float cfgMufflerBaffleDamp = 260.0f;
    float cfgXPipeArea = 0.00145f;
    float cfgMufflerHfBypass = 0.35f;
    float cfgColHfBypass = 0.48f;

    static inline void stepChamber(
        float& pGauge, float& rho, float& T, float vol, float dt,
        float sumMdot, float sumMdotT, float gammaVal, float Rgas,
        float minPg, float maxPg, float wallT, float wallRate,
        float pAmb = static_cast<float>(PhysicalConstants::AMBIENT_PRESSURE)
    ) noexcept {
        const float invVol = 1.0f / vol;
        const float dtInvVol = dt * invVol;
        const float minPabs = std::max(6000.0f, pAmb + minPg);
        const float maxPabs = pAmb + maxPg;

        float rhoNew = std::clamp(rho + sumMdot * dtInvVol, 0.045f, 12.0f);
        float pAbsNew = (pAmb + pGauge) + (gammaVal * Rgas * dtInvVol) * sumMdotT;
        pAbsNew = std::clamp(pAbsNew, minPabs, maxPabs);

        float invRhoR = 1.0f / (rhoNew * Rgas);
        float tTmp = std::clamp(pAbsNew * invRhoR, 220.0f, 2200.0f);
        float wDt = wallRate * dt;
        float tNew = std::clamp((tTmp + wDt * wallT) / (1.0f + wDt), 220.0f, 2200.0f);
        float rawPabs = rhoNew * Rgas * tNew;
        pAbsNew = std::clamp(rawPabs, minPabs, maxPabs);

        rho = rhoNew;
        pGauge = pAbsNew - pAmb;
        T = (pAbsNew == rawPabs) ? tNew : std::clamp(pAbsNew * invRhoR, 220.0f, 2200.0f);
    }

    void init(const EngineConfig& cfg, const EnvironmentState& env = EnvironmentState{}, bool warm = true) {
        const float pAmb = static_cast<float>(env.ambientPressurePa());
        const float tAmb = static_cast<float>(env.ambientTempK);
        constexpr float Rgas = 287.5f;

        activeCylinders = cfg.numCylinders;
        isSingleBank = !cfg.dualBankExhaust;
        isSingleIntakePlenum = cfg.singleIntakePlenum || isSingleBank;
        isSingleExit = cfg.singleExitExhaust || isSingleBank;
        mergeAtMuffler = cfg.mergeExhaustAtMuffler && !isSingleExit;
        hasActiveExhaust = cfg.hasActiveExhaust;
        hasHelmholtzDroneTrap = cfg.hasHelmholtzDroneTrap;
        xPipeAtCollector = cfg.xPipeAtCollector;
        isITB = cfg.isITB;
        isTurbo = cfg.hasTurbo;
        isSupercharged = cfg.hasSupercharger;
        isForcedInduction = cfg.hasTurbo || cfg.hasSupercharger;
        isBoxer = (cfg.layout == EngineLayout::FlatBoxer6);
        isV12 = (cfg.layout == EngineLayout::V12_60Deg);
        isMotorcycle = cfg.isMotorcycle;
        cfgLayout = cfg.layout;
        cylBankMap = cfg.cylBank;
        bankCylCount[0] = 0; bankCylCount[1] = 0;
        for (int i = 0; i < activeCylinders; ++i) {
            bankCylCount[std::clamp(cylBankMap[i], 0, 1)]++;
        }

        cfgPlenumVol = static_cast<float>(cfg.plenumBankVol);
        cfgCollectorVol = (cfg.exhCollectorVol > 0.0)
            ? static_cast<float>(cfg.exhCollectorVol)
            : std::clamp(static_cast<float>(cfg.displacementTotal * 0.55), 0.00014f, 0.0045f);
        cfgMufflerVol = static_cast<float>(cfg.exhMufflerVol);
        shellVol = (isSingleExit || mergeAtMuffler) ? cfgMufflerVol : cfgMufflerVol*0.5f;
        activeVol = shellVol;
        colWallRate = 28.f*std::cbrt(0.00175f/cfgCollectorVol);
        mufWallRate = 34.f*std::cbrt(0.0135f/shellVol);
        cfgMufflerBaffleDamp = cfg.mufflerBaffleDamp;
        cfgXPipeArea = cfg.xPipeArea;
        cfgMufflerHfBypass = cfg.mufflerHfBypass;
        cfgColHfBypass = (cfg.id == EngineId::PorscheGT3_992 || cfg.id == EngineId::LamborghiniAventador_SVJ) ? 0.62f : 0.48f;

        for (int i = 0; i < MAX_CYLINDERS; ++i) {
            intakeRunners[i].init(
                static_cast<float>(cfg.intakeRunnerLen),
                static_cast<float>(cfg.intakeRunnerDiam),
                warm ? tAmb + 12.0f : tAmb, 0.020f, isForcedInduction ? 68.0f : 52.0f, pAmb
            );
            intakeRunners[i].wallHeatCoeff = 5.5f;
            intakeRunners[i].wallCoolCoeff = (cfg.layout == EngineLayout::ParallelTwin270 || cfg.layout == EngineLayout::SingleCyl) ? 70.0f : 42.0f;

            float primLen = static_cast<float>(std::max(cfg.exhPrimaryLen[i], 0.30));
            exhPrimaries[i].init(
                primLen,
                static_cast<float>(cfg.exhPrimaryDiam),
                warm ? 700.0f : tAmb, 0.024f, cfg.hasTurbo ? 55.0f : 52.0f, pAmb
            );
            exhPrimaries[i].wallHeatCoeff = cfg.isMotorcycle ? 7.8f : 3.8f;
            exhPrimaries[i].wallCoolCoeff = cfg.exhHeaderWallCoolCoeff;
        }

        for (int b = 0; b < 2; ++b) {
            intakeSnorkels[b].init(
                static_cast<float>(cfg.snorkelLen),
                static_cast<float>(cfg.snorkelDiam),
                tAmb + 2.0f, 0.028f, cfg.intakeSnorkelAcousticLoss, pAmb
            );
            intakeSnorkels[b].wallHeatCoeff = 4.0f;
            intakeSnorkels[b].wallCoolCoeff = 12.0f;

            float colSign  = isSingleBank ? 0.0f : ((b == 0) ? -0.5f : +0.5f);
            float tpSign   = (isSingleBank || isSingleExit) ? 0.0f : ((b == 0) ? -0.5f : +0.5f);
            float colLenB  = std::max(0.15f, static_cast<float>(cfg.exhCollectorLen) + colSign * cfg.exhBankLenOffset);
            float tpLenB   = std::max(0.22f, static_cast<float>(cfg.exhTailpipeLen)  + tpSign  * cfg.exhBankLenOffset);

            exhCollectors[b].init(
                colLenB,
                static_cast<float>(cfg.exhCollectorDiam),
                warm ? 660.0f : tAmb, 0.028f, 32.0f, pAmb
            );
            exhCollectors[b].wallHeatCoeff = isTurbo ? 14.0f : 38.0f;
            exhCollectors[b].wallCoolCoeff = cfg.exhHeaderWallCoolCoeff;
            exhCollectors[b].catStartCell = 6;
            exhCollectors[b].catEndCell = 13;
            exhCollectors[b].catResistance = cfg.exhCatResistance;

            exhTailpipes[b].init(
                tpLenB,
                static_cast<float>(cfg.exhTailpipeDiam),
                warm ? 560.0f : tAmb, 0.022f, cfg.exhTailpipeAcLoss, pAmb
            );
            exhTailpipes[b].wallHeatCoeff = cfg.isMotorcycle ? 6.5f : 2.6f;
            exhTailpipes[b].wallCoolCoeff = cfg.exhHeaderWallCoolCoeff * 1.4f;

            plenumP[b] = 0.0f;     plenumT[b] = warm ? tAmb + 5.0f : tAmb; plenumRho[b] = pAmb / (Rgas * plenumT[b]);
            collectorP[b] = 0.0f;  collectorT[b] = warm ? 620.0f : tAmb; collectorRho[b] = pAmb / (Rgas * collectorT[b]);
            mufflerP[b] = 0.0f;    mufflerT[b] = warm ? 520.0f : tAmb; mufflerRho[b] = pAmb / (Rgas * mufflerT[b]);
            helmholtzP[b] = 0.0f;  helmholtzT[b] = warm ? 480.0f : tAmb; helmholtzRho[b] = pAmb / (Rgas * helmholtzT[b]);
            helmholtzU[b] = 0.0f;
            colAcU[b] = 0.0f; colAcPcap[b] = 0.0f;
            mufAcU[b] = 0.0f; mufAcPcap[b] = 0.0f;
            primUnburnedFuel[b] = 0.0f;
            colUnburnedFuel[b]  = 0.0f;
            lastDetQDot[b]      = 0.0f;
            silencerWallK[b] = warm ? (isMotorcycle ? 395 : 460) : tAmb;
            manifoldWallK[b] = warm ? 520 : tAmb;
        }
        // Hellcat Air-Catcher cold-air inlet duct (0.42 m x 98 mm headlight horn)
        scInletPipe.init(0.420f, 0.098f, tAmb + 2.0f, 0.022f, 44.0f, pAmb);
        scInletPipe.wallHeatCoeff = 3.0f;
        scInletPipe.wallCoolCoeff = 6.0f;

        resFlap1Vel = 0.0f;
        resFlap2Vel = 0.0f;
        xPipeCrossVel = 0.0f;
        thermalSubCounter = 0;
    }

    // Step Hellcat 1D Air-Catcher Cold-Air Inlet Duct driven by real Lysholm suction minus bypass recirculation!
    // mdotInletNet > 0 pulls ambient air into the supercharger (cell 0 = blower inlet, cell 15 = headlight horn)
    void stepScInletPipe(
        float dt, float mdotInletNet, float pAmb, float tAmb, float rhoAmb, float gravityVal, float cAmb
    ) noexcept {
        constexpr float gammaIn = 1.395f;
        constexpr float Rgas = 287.5f;
        constexpr float gammaInR = gammaIn * Rgas;
        constexpr float invGammaInR = 1.0f / gammaInR;
        const float invDt = 1.0f / dt;

        // Face 0: blower suction / bypass backflow boundary with 50 us inlet-snout acoustic inertia
        // (breaks explicit algebraic p[0]->mdotBypass->u[0] loop -> ZERO Nyquist clicks on snap throttle lift!)
        float mFlux0Target = -mdotInletNet * scInletPipe.invArea;
        float rho0Up = scInletPipe.rho[0];
        float c0Lim = 0.90f * scInletPipe.cSound[0];
        float u0Target = std::clamp(mFlux0Target / std::max(rho0Up, 0.08f), -c0Lim, c0Lim);
        scInletPipe.u[0] += 0.18f * (u0Target - scInletPipe.u[0]);
        float mFlux0 = scInletPipe.u[0] * rho0Up;

        scInletPipe.stepVelocityAVX2Fast<false, false>(dt);
        scInletPipe.stepOpenEndRadiation(dt, pAmb, tAmb, 0.0f, true, rhoAmb, invDt, gravityVal, cAmb);

        float rhoNUp = (scInletPipe.u[16] >= 0.0f) ? scInletPipe.rho[15] : rhoAmb;
        float mFluxN = rhoNUp * scInletPipe.u[16];
        scInletPipe.stepConservativeContinuityFast<false>(
            dt, invDt, gammaInR, invGammaInR, Rgas,
            mFlux0, tAmb + 22.0f, mFluxN, tAmb, -1, pAmb
        );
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
        float turbineNozzleArea = 0.0f,
        const EnvironmentState& env = EnvironmentState{},
        float vehicleSpeedMs = 0.0f, float warmFraction = 1.0f,
        float wgOpen = 0.0f, float turboBankAsym = 0.0f, float engineRpm = 0.0f,
        bool shiftSparkCutActive = false, float gbDetTau = 0.0034f,
        float gbDetEta = 0.24f, float gbMaxQDotW = 165000.0f, float gbMaxFuelKg = 6.5e-5f
    ) noexcept {
        const float pAmb = static_cast<float>(env.ambientPressurePa());
        const float tAmb = static_cast<float>(env.ambientTempK);
        const float cAmb = static_cast<float>(env.speedOfSoundMs());
        const float grav = static_cast<float>(env.gravity);
        constexpr float gammaIn = 1.395f;
        constexpr float Rgas = 287.5f;
        constexpr float gammaInR = gammaIn * Rgas;
        constexpr float invGammaInR = 1.0f / gammaInR;

        // Temperature-dependent exhaust gamma(T) matching NASA-7 GasTables (1.375 @ 350 K -> 1.298 @ 1200 K)
        float avgColT = 0.5f * (collectorT[0] + collectorT[1]);
        const float gammaEx = std::clamp(1.395f - 0.000085f * (avgColT - 300.0f), 1.295f, 1.385f);
        const float gammaExR = gammaEx * Rgas;
        const float invGammaExR = 1.0f / gammaExR;

        const float invDt = 1.0f / dt;
        const float subDt = 0.5f * dt;
        const float invSubDt = 2.0f * invDt;
        const int numExhBanks = isSingleBank ? 1 : 2;
        const int tbFaceIdx = isITB ? 4 : -1;

        // --------------------------------------------------------------------
        // 1. INTAKE NETWORK (Conservative Runners + Plenums + 2x Substepped Snorkels)
        // --------------------------------------------------------------------
        float plenSumM[2]  = { 0.0f, 0.0f };
        float plenSumMT[2] = { 0.0f, 0.0f };

        for (int i = 0; i < activeCylinders; ++i) {
            auto& r = intakeRunners[i];
            int pBank = isSingleIntakePlenum ? 0 : cylBankMap[i];

            float mFlux0 = -cylIntakeMdot[i] * r.invArea;
            if (mFlux0 == 0.0f) {
                r.u[0] = 0.0f;
            } else {
                float rho0Up = (mFlux0 >= 0.0f)
                    ? (std::max(6000.0f, pAmb + r.p[0]) / (Rgas * std::clamp(cylTempK[i], 260.0f, 1800.0f)))
                    : r.rho[0];
                float c0Lim = 0.95f * r.cSound[0];
                r.u[0] = std::clamp(mFlux0 / std::max(rho0Up, 0.05f), -c0Lim, c0Lim);
            }
            float tIn0 = std::clamp(cylTempK[i], 280.0f, 1600.0f);

            float dpEnd = r.p[15] - plenumP[pBank];
            float rhoEndFace = 0.5f * (r.rho[15] + plenumRho[pBank]);
            float uEnd = r.u[16] + (dt * r.invDx / std::max(rhoEndFace, 0.05f)) * dpEnd;
            float cEndLim = 0.95f * r.cSound[15];
            r.u[16] = std::clamp(uEnd / (1.0f + (r.acousticLoss + 0.35f * std::abs(uEnd)) * dt), -cEndLim, cEndLim);

            float rhoNUp = (r.u[16] >= 0.0f) ? r.rho[15] : plenumRho[pBank];
            float tNUp   = (r.u[16] >= 0.0f) ? r.T[15]   : plenumT[pBank];
            float mFluxN = rhoNUp * r.u[16];

            float mdotToPlen = r.area * mFluxN;
            plenSumM[pBank]  += mdotToPlen;
            plenSumMT[pBank] += mdotToPlen * tNUp;

            if (isITB) {
                r.stepVelocityAVX2Fast<true, false>(dt, tbFaceIdx);
                r.stepInternalThrottle(4, dt, itbOpenAreaEff, gammaIn, Rgas, pAmb);
                r.stepConservativeContinuityFast<true>(dt, invDt, gammaInR, invGammaInR, Rgas, mFlux0, tIn0, mFluxN, plenumT[pBank], tbFaceIdx, pAmb);
            } else {
                r.stepVelocityAVX2Fast<false, false>(dt, -1);
                r.stepConservativeContinuityFast<false>(dt, invDt, gammaInR, invGammaInR, Rgas, mFlux0, tIn0, mFluxN, plenumT[pBank], -1, pAmb);
            }
        }

        // Plenum resonance crossover + 2x Substepped Snorkels (keeps CFL < 0.52 even on 110 mm Splendor/GT3!)
        {
            float mCross = 0.0f, mCrossT = 0.0f;
            if (!isSingleIntakePlenum) {
                float dpPlen = plenumP[0] - plenumP[1];
                float rhoP = 0.5f * (plenumRho[0] + plenumRho[1]);
                float cPlen = 0.95f * std::sqrt(gammaIn * Rgas * 0.5f * (plenumT[0] + plenumT[1]));

                if (!isITB && !isV12) {
                    float aEq = 0.0055f;
                    resFlap2Vel = (resFlap2Vel + (dt / (std::max(rhoP, 0.05f) * 0.09f)) * dpPlen) / (1.0f + 35.0f * dt);
                    resFlap2Vel = std::clamp(resFlap2Vel, -cPlen, cPlen);
                    resFlap1Vel = 0.0f;
                    float rhoUp = (resFlap2Vel >= 0.0f) ? plenumRho[0] : plenumRho[1];
                    float tUp   = (resFlap2Vel >= 0.0f) ? plenumT[0]   : plenumT[1];
                    mCross  = aEq * rhoUp * resFlap2Vel;
                    mCrossT = mCross * tUp;
                } else {
                    // Balanced GT3 VarioRam & Aventador SVJ 3-Stage VIS cross-bank resonance ducts!
                    // SVJ: Stage 2 (Flap 1) tuned to 248 Hz (~5,000 RPM); Stage 3 (Flap 1+2) tuned to 342 Hz (~6,800 RPM)!
                    float a1 = (isV12 ? 0.0058f : (isBoxer ? 0.0018f : 0.0014f)) * std::max(resFlap1Open, 0.03f);
                    float L1 = isV12 ? 0.22f : 0.36f;
                    float damp1 = 26.0f + (1.0f - resFlap1Open) * 1600.0f;
                    resFlap1Vel = (resFlap1Vel + (dt / (std::max(rhoP, 0.05f) * L1)) * dpPlen) / (1.0f + damp1 * dt);
                    resFlap1Vel = std::clamp(resFlap1Vel, -cPlen, cPlen);

                    float a2 = (isV12 ? 0.0038f : (isBoxer ? 0.0038f : 0.0032f)) * std::max(resFlap2Open, 0.01f);
                    float L2 = isV12 ? 0.16f : 0.14f;
                    float damp2 = 22.0f + (1.0f - resFlap2Open) * 2200.0f;
                    resFlap2Vel = (resFlap2Vel + (dt / (std::max(rhoP, 0.05f) * L2)) * dpPlen) / (1.0f + damp2 * dt);
                    resFlap2Vel = std::clamp(resFlap2Vel, -cPlen, cPlen);

                    float qCross = a1 * resFlap1Vel + a2 * resFlap2Vel;
                    float rhoUp = (qCross >= 0.0f) ? plenumRho[0] : plenumRho[1];
                    float tUp   = (qCross >= 0.0f) ? plenumT[0]   : plenumT[1];
                    mCross  = rhoUp * qCross;
                    mCrossT = mCross * tUp;
                }
            }

            float rhoAmbBoost = std::max(6000.0f, pAmb + turboBoostGaugePa) / (Rgas * std::max(turboChargeTempK, 220.0f));
            // Single-plenum SRAD bikes (Hayabusa) feed 2 symmetric snorkels into plenum[0]; single-TB Swift feeds 1 snorkel!
            const bool dualSnorkelsToSinglePlen = isSingleIntakePlenum && isITB && !isSingleBank;
            const int numSnorkels = (isSingleIntakePlenum && !dualSnorkelsToSinglePlen) ? 1 : 2;
            float snOutM[2]  = { 0.0f, 0.0f };
            float snOutMT[2] = { 0.0f, 0.0f };

            for (int s = 0; s < numSnorkels; ++s) {
                auto& sn = intakeSnorkels[s];
                int pBank = isSingleIntakePlenum ? 0 : s;
                float radAcc = 0.0f;
                float halfArea = 0.5f * sn.area;

                for (int sub = 0; sub < 2; ++sub) {
                    if (!isITB) {
                        int cylsFed = isSingleIntakePlenum ? activeCylinders : std::max(bankCylCount[pBank], 1);
                        float bankTbArea = itbOpenAreaEff * static_cast<float>(cylsFed);
                        float L_tb = std::max(sn.dx, 0.024f);
                        sn.u[0] = solveOrificeFaceVelocity(
                            sn.u[0], subDt, L_tb, sn.area, bankTbArea,
                            plenumP[pBank], plenumT[pBank], plenumRho[pBank],
                            sn.p[0],        sn.T[0],        sn.rho[0],
                            gammaIn, Rgas, sn.acousticLoss, pAmb
                        );
                    } else {
                        float dpSn = plenumP[pBank] - sn.p[0];
                        float rhoSn0 = 0.5f * (plenumRho[pBank] + sn.rho[0]);
                        float u0 = sn.u[0] + (subDt * sn.invDx / std::max(rhoSn0, 0.05f)) * dpSn;
                        float cLim = 0.95f * sn.cSound[0];
                        sn.u[0] = std::clamp(u0 / (1.0f + (sn.acousticLoss + 0.4f * std::abs(u0)) * subDt), -cLim, cLim);
                    }

                    float rho0Up = (sn.u[0] >= 0.0f) ? plenumRho[pBank] : sn.rho[0];
                    float t0Up   = (sn.u[0] >= 0.0f) ? plenumT[pBank]   : sn.T[0];
                    float mFlux0 = rho0Up * sn.u[0];

                    sn.stepVelocityAVX2Fast<false, false>(subDt);
                    sn.stepOpenEndRadiation(subDt, pAmb, turboChargeTempK, turboBoostGaugePa, true, rhoAmbBoost, invSubDt, grav, cAmb);
                    radAcc += 0.5f * sn.radiatedPressure;

                    float rhoNUp = (sn.u[16] >= 0.0f) ? sn.rho[15] : rhoAmbBoost;
                    float mFluxN = rhoNUp * sn.u[16];
                    if (sub == 0) {
                        sn.stepConservativeContinuityFast<false, false>(subDt, invSubDt, gammaInR, invGammaInR, Rgas, mFlux0, plenumT[pBank], mFluxN, turboChargeTempK, -1, pAmb);
                    } else {
                        sn.stepConservativeContinuityFast<false, true>(subDt, invSubDt, gammaInR, invGammaInR, Rgas, mFlux0, plenumT[pBank], mFluxN, turboChargeTempK, -1, pAmb);
                    }

                    float mdotSn = halfArea * mFlux0;
                    snOutM[pBank]  += mdotSn;
                    snOutMT[pBank] += mdotSn * t0Up;
                }
                sn.radiatedPressure = radAcc;
            }

            const int numPlenums = isSingleIntakePlenum ? 1 : 2;
            float plenWallT = isForcedInduction ? std::max(turboChargeTempK, tAmb + warmFraction*12.0f) : (tAmb + warmFraction*18.0f);
            for (int b = 0; b < numPlenums; ++b) {
                float sumM  = plenSumM[b]  - snOutM[b]  + ((b == 0) ? -mCross  : mCross);
                float sumMT = plenSumMT[b] - snOutMT[b] + ((b == 0) ? -mCrossT : mCrossT);
                stepChamber(plenumP[b], plenumRho[b], plenumT[b], cfgPlenumVol, dt,
                            sumM, sumMT, gammaIn, Rgas, -88000.0f, 260000.0f, plenWallT, 1.5f, pAmb);
            }
            if (isSingleIntakePlenum) {
                plenumP[1] = plenumP[0]; plenumT[1] = plenumT[0]; plenumRho[1] = plenumRho[0];
                if (!dualSnorkelsToSinglePlen) {
                    intakeSnorkels[1].radiatedPressure = intakeSnorkels[0].radiatedPressure;
                    intakeSnorkels[1].exitFlowEnvelope = intakeSnorkels[0].exitFlowEnvelope;
                }
            }
        }

        // --------------------------------------------------------------------
        // 2. EXHAUST NETWORK (CFL-limited Primaries + Collectors + N=32 Tailpipes)
        // --------------------------------------------------------------------
        // Passive zero-DC-bias RLC high-frequency acoustic bridge across collectorP[b] (primaries[23] <-> col[0])
        float colAcMdot[2] = { 0.0f, 0.0f };
        float colAcTup[2]  = { collectorT[0], collectorT[1] };
        {
            constexpr float L_ac = 0.065f;
            constexpr float wCol2 = (static_cast<float>(TWO_PI) * 480.0f) * (static_cast<float>(TWO_PI) * 480.0f);
            float pPrimSum[2] = { 0.0f, 0.0f }, rhoPrimSum[2] = { 0.0f, 0.0f };
            float tPrimSum[2] = { 0.0f, 0.0f }, cPrimMin[2]   = { 1e6f, 1e6f };
            for (int i = 0; i < activeCylinders; ++i) {
                int b = cylBankMap[i];
                pPrimSum[b]   += exhPrimaries[i].p[23];
                rhoPrimSum[b] += exhPrimaries[i].rho[23];
                tPrimSum[b]   += exhPrimaries[i].T[23];
                cPrimMin[b]    = std::min(cPrimMin[b], exhPrimaries[i].cSound[23]);
            }
            float betaCol = isTurbo ? (0.26f + 0.48f * std::clamp(wgOpen, 0.0f, 1.0f)) : cfgColHfBypass;
            float rCol = 180.0f + (1.0f - betaCol) * 420.0f;
            for (int b = 0; b < numExhBanks; ++b) {
                if (bankCylCount[b] <= 0) continue;
                float invCnt = 1.0f / static_cast<float>(bankCylCount[b]);
                float p1   = pPrimSum[b] * invCnt;
                float rho1 = rhoPrimSum[b] * invCnt;
                float T1   = tPrimSum[b] * invCnt;
                const auto& col = exhCollectors[b];
                float p2   = col.p[0];
                float rho2 = col.rho[0];
                float T2   = col.T[0];
                float rhoAvg = std::max(0.5f * (rho1 + rho2), 0.05f);
                float cLim   = 0.45f * std::min(cPrimMin[b], col.cSound[0]);
                float uNew   = (colAcU[b] + (dt / (rhoAvg * L_ac)) * (p1 - p2 - colAcPcap[b])) / (1.0f + rCol * dt);
                uNew = std::clamp(uNew, -cLim, cLim);
                colAcU[b] = uNew;
                colAcPcap[b] = std::clamp(colAcPcap[b] + (rhoAvg * L_ac * wCol2) * dt * uNew, -3.8e5f, 3.8e5f);
                float rhoUp  = (uNew >= 0.0f) ? rho1 : rho2;
                colAcTup[b]  = (uNew >= 0.0f) ? T1   : T2;
                colAcMdot[b] = betaCol * col.area * rhoUp * uNew;
            }
        }

        float colSumM[2]  = { 0.0f, 0.0f };
        float colSumMT[2] = { 0.0f, 0.0f };

        for (int i = 0; i < activeCylinders; ++i) {
            auto& ex = exhPrimaries[i];
            int bank = cylBankMap[i];
            float primAcFlux = colAcMdot[bank] / (static_cast<float>(std::max(bankCylCount[bank], 1)) * ex.area);

            float portGasT = std::clamp(cylTempK[i] * 0.95f, 380.0f, 1850.0f);
            float invPortRT = 1.0f / (Rgas * portGasT);
            float mFlux0 = cylExhaustMdot[i] * ex.invArea;
            // Select once per geometry. At the 2200 K clamp, c < 937 m/s.
            // Long tubes meet c*dt/dx < 0.5 even at the thermal ceiling.
            // Short tubes use two half steps. Average both mass and
            // enthalpy flux over the same interval seen by the collector.
            bool split = ex.dx < 1875.f*dt;
            float headerDt = split ? subDt : dt;
            float invHeaderDt = split ? invSubDt : invDt;
            float headerDtInvDx = headerDt * ex.invDx;
            float weightedArea = (split ? 0.5f : 1.f) * ex.area;

            for (int sub = split ? 0 : 1; sub < 2; ++sub) {
                if (mFlux0 == 0.0f) {
                    ex.u[0] = 0.0f;
                } else {
                    float rho0Up = (mFlux0 >= 0.0f)
                        ? (std::max(6000.0f, pAmb + ex.p[0]) * invPortRT)
                        : ex.rho[0];
                    float c0Lim = 0.95f * ex.cSound[0];
                    ex.u[0] = std::clamp(mFlux0 / std::max(rho0Up, 0.05f), -c0Lim, c0Lim);
                }

                float dpEnd = ex.p[23] - collectorP[bank];
                float rhoEnd = 0.5f * (ex.rho[23] + collectorRho[bank]);
                float uEnd = ex.u[24] + (headerDtInvDx / std::max(rhoEnd, 0.05f)) * dpEnd;
                float cEndLim = 0.95f * ex.cSound[23];
                ex.u[24] = std::clamp(uEnd / (1.0f + (ex.acousticLoss + 0.35f * std::abs(uEnd)) * headerDt), -cEndLim, cEndLim);

                float rhoNUp = (ex.u[24] >= 0.0f) ? ex.rho[23] : collectorRho[bank];
                float tNUp   = (ex.u[24] >= 0.0f) ? ex.T[23]   : collectorT[bank];
                float mFluxN = rhoNUp * ex.u[24];

                float mdotToCol = weightedArea * mFluxN;
                colSumM[bank]  += mdotToCol;
                colSumMT[bank] += mdotToCol * tNUp;

                float mFluxNTot = mFluxN + primAcFlux;
                float tExInN = (primAcFlux < 0.0f && std::abs(primAcFlux) > std::abs(mFluxN)) ? colAcTup[bank] : collectorT[bank];

                ex.stepVelocityAVX2Fast<false, false>(headerDt);
                if (sub == 0) {
                    ex.stepConservativeContinuityFast<false, false>(headerDt, invHeaderDt, gammaExR, invGammaExR, Rgas, mFlux0, portGasT, mFluxNTot, tExInN, -1, pAmb);
                } else {
                    ex.stepConservativeContinuityFast<false, true>(headerDt, invHeaderDt, gammaExR, invGammaExR, Rgas, mFlux0, portGasT, mFluxNTot, tExInN, -1, pAmb);
                }
            }
        }

        // Optional under-engine header balance crossover tube between collectorP[0] & collectorP[1] (RE 650 Twin!)
        float mColX = 0.0f, mColXT = 0.0f;
        if (xPipeAtCollector && numExhBanks == 2 && cfgXPipeArea > 1e-6f) {
            float dpCX = collectorP[0] - collectorP[1];
            float rhoC = 0.5f * (collectorRho[0] + collectorRho[1]);
            float cCol = 0.475f * (exhCollectors[0].cSound[0] + exhCollectors[1].cSound[0]);
            xPipeCrossVel = (xPipeCrossVel + (dt / (std::max(rhoC, 0.05f) * 0.18f)) * dpCX) / (1.0f + 210.0f * dt);
            xPipeCrossVel = std::clamp(xPipeCrossVel, -cCol, cCol);
            float rhoUp = (xPipeCrossVel >= 0.0f) ? collectorRho[0] : collectorRho[1];
            float tUp   = (xPipeCrossVel >= 0.0f) ? collectorT[0]   : collectorT[1];
            mColX  = cfgXPipeArea * rhoUp * xPipeCrossVel;
            mColXT = mColX * tUp;
        }

        // Passive zero-DC-bias RLC high-frequency acoustic bridge across mufflerP (col[15] <-> tp[0])
        float mufColOutMdot[2] = { 0.0f, 0.0f };
        float mufTpInMdot[2]   = { 0.0f, 0.0f };
        float mufColTin[2]     = { mufflerT[0], mufflerT[1] };
        float mufTpTin[2]      = { mufflerT[0], mufflerT[1] };
        {
            constexpr float L_ac = 0.065f;
            constexpr float wMuf2 = (static_cast<float>(TWO_PI) * 340.0f) * (static_cast<float>(TWO_PI) * 340.0f);
            float betaMuf = hasActiveExhaust ? (0.04f + 0.76f * exhaustValveOpen) : cfgMufflerHfBypass;
            float rMuf = 180.0f + (1.0f - betaMuf) * 420.0f;
            const bool sharedMufBridge = isSingleExit || mergeAtMuffler;
            if (sharedMufBridge) {
                float p1   = isSingleBank ? exhCollectors[0].p[15]      : 0.5f * (exhCollectors[0].p[15]   + exhCollectors[1].p[15]);
                float rho1 = isSingleBank ? exhCollectors[0].rho[15]    : 0.5f * (exhCollectors[0].rho[15] + exhCollectors[1].rho[15]);
                float T1   = isSingleBank ? exhCollectors[0].T[15]      : 0.5f * (exhCollectors[0].T[15]   + exhCollectors[1].T[15]);
                float c1   = isSingleBank ? exhCollectors[0].cSound[15] : std::min(exhCollectors[0].cSound[15], exhCollectors[1].cSound[15]);
                float p2   = mergeAtMuffler ? 0.5f * (exhTailpipes[0].p[0]   + exhTailpipes[1].p[0])   : exhTailpipes[0].p[0];
                float rho2 = mergeAtMuffler ? 0.5f * (exhTailpipes[0].rho[0] + exhTailpipes[1].rho[0]) : exhTailpipes[0].rho[0];
                float T2   = mergeAtMuffler ? 0.5f * (exhTailpipes[0].T[0]   + exhTailpipes[1].T[0])   : exhTailpipes[0].T[0];
                float c2   = mergeAtMuffler ? std::min(exhTailpipes[0].cSound[0], exhTailpipes[1].cSound[0]) : exhTailpipes[0].cSound[0];
                float rhoAvg = std::max(0.5f * (rho1 + rho2), 0.05f);
                float cLim   = 0.45f * std::min(c1, c2);
                float uNew   = (mufAcU[0] + (dt / (rhoAvg * L_ac)) * (p1 - p2 - mufAcPcap[0])) / (1.0f + rMuf * dt);
                uNew = std::clamp(uNew, -cLim, cLim);
                mufAcU[0] = uNew;
                mufAcPcap[0] = std::clamp(mufAcPcap[0] + (rhoAvg * L_ac * wMuf2) * dt * uNew, -2.5e5f, 2.5e5f);
                float rhoUp = (uNew >= 0.0f) ? rho1 : rho2;
                float tUp   = (uNew >= 0.0f) ? T1   : T2;
                float aDown = mergeAtMuffler ? (2.0f * exhTailpipes[0].area) : exhTailpipes[0].area;
                float mAc   = betaMuf * aDown * rhoUp * uNew;
                if (isSingleBank) {
                    mufColOutMdot[0] = mAc;
                } else {
                    mufColOutMdot[0] = 0.5f * mAc;
                    mufColOutMdot[1] = 0.5f * mAc;
                }
                if (mergeAtMuffler) {
                    mufTpInMdot[0] = 0.5f * mAc;
                    mufTpInMdot[1] = 0.5f * mAc;
                } else {
                    mufTpInMdot[0] = mAc;
                }
                mufColTin[0] = mufColTin[1] = tUp;
                mufTpTin[0]  = mufTpTin[1]  = tUp;
            } else {
                for (int b = 0; b < 2; ++b) {
                    const auto& col = exhCollectors[b];
                    const auto& tp  = exhTailpipes[b];
                    float rhoAvg = std::max(0.5f * (col.rho[15] + tp.rho[0]), 0.05f);
                    float cLim   = 0.45f * std::min(col.cSound[15], tp.cSound[0]);
                    float uNew   = (mufAcU[b] + (dt / (rhoAvg * L_ac)) * (col.p[15] - tp.p[0] - mufAcPcap[b])) / (1.0f + rMuf * dt);
                    uNew = std::clamp(uNew, -cLim, cLim);
                    mufAcU[b] = uNew;
                    mufAcPcap[b] = std::clamp(mufAcPcap[b] + (rhoAvg * L_ac * wMuf2) * dt * uNew, -2.5e5f, 2.5e5f);
                    float rhoUp = (uNew >= 0.0f) ? col.rho[15] : tp.rho[0];
                    float tUp   = (uNew >= 0.0f) ? col.T[15]   : tp.T[0];
                    float mAc   = betaMuf * tp.area * rhoUp * uNew;
                    mufColOutMdot[b] = mAc;
                    mufTpInMdot[b]   = mAc;
                    mufColTin[b]     = tUp;
                    mufTpTin[b]      = tUp;
                }
            }
        }

        // Collectors + Mid-pipes (with physical CT12B turbine nozzle restriction on turbocharged engines!)
        float mufInM[2]  = { 0.0f, 0.0f };
        float mufInMT[2] = { 0.0f, 0.0f };

        for (int b = 0; b < numExhBanks; ++b) {
            auto& col = exhCollectors[b];
            int mufTargetBank = (isSingleExit || mergeAtMuffler) ? 0 : b;

            if (isTurbo && turbineNozzleArea > 1e-6f) {
                float L_turb = std::max(col.dx, 0.045f);
                // Sequential EGCV bank asymmetry (+-14%*(1-egcvFrac), constant bank sum -> zero dyno shift, restores 1.5x!)
                float asym = std::clamp(turboBankAsym, -0.35f, 0.35f);
                float turbAreaBank = turbineNozzleArea * ((b == 0) ? (1.0f + asym) : (1.0f - asym));
                col.u[0] = solveOrificeFaceVelocity(
                    col.u[0], dt, L_turb, col.area, turbAreaBank,
                    collectorP[b], collectorT[b], collectorRho[b],
                    col.p[0],      col.T[0],      col.rho[0],
                    gammaEx, Rgas, col.acousticLoss, pAmb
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

            float mdotToMuf = col.area * mFluxN;
            mufInM[mufTargetBank]  += mdotToMuf;
            mufInMT[mufTargetBank] += mdotToMuf * tNUp;

            float tColIn = collectorT[b];
            if (isTurbo && turbineNozzleArea > 1e-6f && mFlux0 > 0.0f) {
                float pUpAbs = std::max(6000.0f, pAmb + collectorP[b]);
                float pDnAbs = std::max(6000.0f, pAmb + col.p[0]);
                if (pUpAbs > pDnAbs) {
                    float u = std::clamp(1.0f - pDnAbs / pUpAbs, 0.0f, 0.80f);
                    // Adiabatic turbine enthalpy extraction: dT/T = eta_t * (1 - PR^(-(gamma-1)/gamma)), gamma ~ 1.33
                    float isentDrop = u * (0.248f + u * (0.0932f + u * (0.0545f + 0.036f * u)));
                    tColIn = std::max(tAmb, collectorT[b] * (1.0f - 0.72f * isentDrop));
                }
            }
            float mFlux0Tot = mFlux0 + colAcMdot[b] * col.invArea;
            float mufOutFlux = mufColOutMdot[b] * col.invArea;
            float mFluxNTot = mFluxN + mufOutFlux;
            float tColOutIn = (mufOutFlux < 0.0f && std::abs(mufOutFlux) > std::abs(mFluxN)) ? mufColTin[b] : mufflerT[mufTargetBank];

            col.stepVelocityAVX2Fast<false, true>(dt);
            col.stepConservativeContinuityFast<false>(dt, invDt, gammaExR, invGammaExR, Rgas, mFlux0Tot, tColIn, mFluxNTot, tColOutIn, -1, pAmb);

            // WOT upshift spark-cut unburned fuel advection (12 ms primary transit) & hot collector deflagration
            float qDotDet = 0.0f;
            if (primUnburnedFuel[b] > 1e-11f) {
                float dmAdv = primUnburnedFuel[b] * std::min(1.0f, dt * (1.0f / 0.012f));
                primUnburnedFuel[b] -= dmAdv;
                colUnburnedFuel[b] = std::min(colUnburnedFuel[b] + dmAdv, gbMaxFuelKg);
                if (primUnburnedFuel[b] < 1e-12f) primUnburnedFuel[b] = 0.0f;
            }
            if (colUnburnedFuel[b] > 1e-11f) {
                // Ignites immediately on spark restoration against hot collector walls / returning flame front
                // (cold pipes at < 500 K still purge cleanly with zero afterburn!)
                if (!shiftSparkCutActive && (collectorT[b] > 520.0f || manifoldWallK[b] > 540.0)) {
                    float dmBurn = colUnburnedFuel[b] * std::min(1.0f, dt / std::max(gbDetTau, 0.002f));
                    colUnburnedFuel[b] -= dmBurn;
                    qDotDet = std::min((dmBurn / dt) * 43.5e6f * gbDetEta, gbMaxQDotW);
                } else {
                    colUnburnedFuel[b] *= (1.0f - dt * 3.0f);
                }
                if (colUnburnedFuel[b] < 1e-12f) colUnburnedFuel[b] = 0.0f;
            }

            lastDetQDot[b] = qDotDet;
            float mdotColOut = col.area * mFlux0;
            float sumM  = colSumM[b]  - mdotColOut + ((b == 0) ? -mColX  : mColX);
            float sumMT = colSumMT[b] - mdotColOut * t0Up + ((b == 0) ? -mColXT : mColXT) + (qDotDet / 1150.0f);
            stepChamber(collectorP[b], collectorRho[b], collectorT[b], cfgCollectorVol, dt,
                        sumM, sumMT, gammaEx, Rgas, -65000.0f, 380000.0f, float(manifoldWallK[b]), colWallRate, pAmb);
        }

        // Rear Silencer + Optional Anti-Drone Helmholtz + X-Pipe + 2x Substepped N=32 Tailpipes
        {
            const int numOutBanks = isSingleExit ? 1 : 2;
            const bool sharedMuf = isSingleExit || mergeAtMuffler;
            float mX = 0.0f, mXT = 0.0f;
            if (!xPipeAtCollector && numOutBanks == 2 && !mergeAtMuffler && cfgXPipeArea > 1e-6f) {
                float dpX = mufflerP[0] - mufflerP[1];
                float rhoM = 0.5f * (mufflerRho[0] + mufflerRho[1]);
                float cMuf = 0.475f * (exhTailpipes[0].cSound[0] + exhTailpipes[1].cSound[0]);
                float xDamp = 48.0f + (1.0f - exhaustValveOpen) * 750.0f;
                xPipeCrossVel = (xPipeCrossVel + (dt / (std::max(rhoM, 0.05f) * 0.22f)) * dpX) / (1.0f + xDamp * dt);
                xPipeCrossVel = std::clamp(xPipeCrossVel, -cMuf, cMuf);
                float rhoUp = (xPipeCrossVel >= 0.0f) ? mufflerRho[0] : mufflerRho[1];
                float tUp   = (xPipeCrossVel >= 0.0f) ? mufflerT[0]   : mufflerT[1];
                mX  = cfgXPipeArea * rhoUp * xPipeCrossVel;
                mXT = mX * tUp;
            } else if (!xPipeAtCollector) {
                xPipeCrossVel = 0.0f;
            }

            float openVolFrac = (isBoxer || isV12) ? 0.80f : 0.78f; // Clean open bypass with 0 shock clicks & exact GT3/SVJ curves!
            float vEff = (sharedMuf ? cfgMufflerVol : (0.5f * cfgMufflerVol)) * (1.0f - openVolFrac * exhaustValveOpen);
            vEff = std::max(vEff, 0.00065f);
            float baffleDamp = 22.0f + (1.0f - exhaustValveOpen) * cfgMufflerBaffleDamp;
            float helmScale = std::clamp(cfgMufflerVol / 0.0135f, 0.14f, 1.5f);
            float rhoAmb = pAmb / (Rgas * tAmb);
            // Physical V^(-1/3) exposed silencer cooling (keeps Splendor 1.6 L chrome silencer at realistic ~550-650 K!)
            activeVol = vEff;
            float sharedTpOutM = 0.0f, sharedTpOutMT = 0.0f;
            float sharedHelmM = 0.0f, sharedHelmMT = 0.0f;

            for (int b = 0; b < numOutBanks; ++b) {
                auto& tp = exhTailpipes[b];
                const int mb = sharedMuf ? 0 : b;

                float mHelm = 0.0f, tHUp = mufflerT[mb];
                if (hasHelmholtzDroneTrap && (!mergeAtMuffler || b == 0)) {
                    float helmActive = 1.0f - 0.85f * exhaustValveOpen;
                    // Porsche 992 GT3 anti-drone side-branch stays >= 0.55 active below 2,200 RPM even with ForceOpen!
                    if (isBoxer && engineRpm > 1.0f && engineRpm < 2450.0f) {
                        float lowRpmTrap = std::clamp((2450.0f - engineRpm) / 250.0f, 0.0f, 1.0f);
                        helmActive = std::max(helmActive, 0.65f * lowRpmTrap);
                    }
                    float aNeck = 0.0012f * helmScale * helmActive;
                    float dpH = mufflerP[mb] - helmholtzP[b];
                    float rhoH = 0.5f * (mufflerRho[mb] + helmholtzRho[b]);
                    float cH = 0.95f * tp.cSound[0];
                    helmholtzU[b] = (helmholtzU[b] + (dt / (std::max(rhoH, 0.05f) * 0.14f)) * dpH) / (1.0f + 95.0f * dt);
                    helmholtzU[b] = std::clamp(helmholtzU[b], -cH, cH);
                    float rhoHUp = (helmholtzU[b] >= 0.0f) ? mufflerRho[mb] : helmholtzRho[b];
                    tHUp = (helmholtzU[b] >= 0.0f) ? mufflerT[mb] : helmholtzT[b];
                    mHelm = aNeck * rhoHUp * helmholtzU[b];
                    stepChamber(helmholtzP[b], helmholtzRho[b], helmholtzT[b], 0.0032f * helmScale, dt,
                                mHelm, mHelm * tHUp, gammaEx, Rgas, -60000.0f, 200000.0f, float(silencerWallK[mb]), 0.4f, pAmb);
                }

                // 2x Substepped N=32 Tailpipe (CFL < 0.50 even at 1200 K & Mach 0.95; resolves organic steepening to ~6.9 kHz!)
                float tpOutM = 0.0f, tpOutMT = 0.0f;
                float radAcc = 0.0f;
                float halfArea = 0.5f * tp.area;
                for (int sub = 0; sub < 2; ++sub) {
                    if (hasActiveExhaust && exhaustValveOpen < 0.96f) {
                        // Active exhaust flap diverts flow through baffled passages (~46% open area for Hellcat, ~36% GT3/SVJ)
                        float minFrac = (isBoxer || isV12) ? 0.36f : 0.46f;
                        float valveAreaEff = tp.area * (minFrac + (1.0f - minFrac) * exhaustValveOpen);
                        float L_vlv = std::max(tp.dx * 2.0f, 0.035f);
                        tp.u[0] = solveOrificeFaceVelocity(
                            tp.u[0], subDt, L_vlv, tp.area, valveAreaEff,
                            mufflerP[mb], mufflerT[mb], mufflerRho[mb],
                            tp.p[0],      tp.T[0],      tp.rho[0],
                            gammaEx, Rgas, baffleDamp, pAmb
                        );
                    } else {
                        float dpTp = mufflerP[mb] - tp.p[0];
                        float rhoTp0 = 0.5f * (mufflerRho[mb] + tp.rho[0]);
                        // Open active exhaust keeps exact tp.dx continuity; baffled/closed silencer enforces grid-independent 45 mm baffle neck!
                        float L_baf = tp.dx + (1.0f - exhaustValveOpen) * std::max(0.045f - tp.dx, 0.0f);
                        float u0 = tp.u[0] + (subDt / (std::max(rhoTp0, 0.05f) * L_baf)) * dpTp;
                        float c0Lim = 0.95f * tp.cSound[0];
                        tp.u[0] = std::clamp(u0 / (1.0f + (baffleDamp + 0.3f * std::abs(u0)) * subDt), -c0Lim, c0Lim);
                    }

                    float rho0Up = (tp.u[0] >= 0.0f) ? mufflerRho[mb] : tp.rho[0];
                    float t0Up   = (tp.u[0] >= 0.0f) ? mufflerT[mb]   : tp.T[0];
                    float mFlux0 = rho0Up * tp.u[0];
                    float mufAcFlux = mufTpInMdot[b] * tp.invArea;
                    float mFlux0Tot = mFlux0 + mufAcFlux;
                    float tTpIn = (mufAcFlux > 0.0f && std::abs(mufAcFlux) > std::abs(mFlux0)) ? mufTpTin[b] : mufflerT[mb];

                    tp.stepVelocityAVX2Fast<false, false>(subDt);
                    tp.stepOpenEndRadiation(subDt, pAmb, tAmb, 0.0f, false, rhoAmb, invSubDt, grav, cAmb);
                    radAcc += 0.5f * tp.radiatedPressure;

                    float rhoNUp = (tp.u[32] >= 0.0f) ? tp.rho[31] : rhoAmb;
                    float mFluxN = rhoNUp * tp.u[32];
                    if (sub == 0) {
                        tp.stepConservativeContinuityFast<false, false>(subDt, invSubDt, gammaExR, invGammaExR, Rgas, mFlux0Tot, tTpIn, mFluxN, tAmb, -1, pAmb);
                    } else {
                        tp.stepConservativeContinuityFast<false, true>(subDt, invSubDt, gammaExR, invGammaExR, Rgas, mFlux0Tot, tTpIn, mFluxN, tAmb, -1, pAmb);
                    }

                    float mdotSub = halfArea * mFlux0;
                    tpOutM  += mdotSub;
                    tpOutMT += mdotSub * t0Up;
                }
                tp.radiatedPressure = radAcc;

                if (mergeAtMuffler) {
                    sharedTpOutM  += tpOutM;
                    sharedTpOutMT += tpOutMT;
                    sharedHelmM   += mHelm;
                    sharedHelmMT  += mHelm * tHUp;
                } else {
                    float sumM  = mufInM[b]  - tpOutM  - mHelm + ((b == 0) ? -mX  : mX);
                    float sumMT = mufInMT[b] - tpOutMT - mHelm * tHUp + ((b == 0) ? -mXT : mXT);
                    stepChamber(mufflerP[b], mufflerRho[b], mufflerT[b], vEff, dt,
                                sumM, sumMT, gammaEx, Rgas, -60000.0f, 300000.0f, float(silencerWallK[b]), mufWallRate, pAmb);
                }
            }

            if (mergeAtMuffler) {
                // 4-2-1-2 central collector/catalyst chamber (F3 Hayabusa): hot mid-collector secondary afterburn on QS restore
                float midDetMT = 0.28f * (lastDetQDot[0] + lastDetQDot[1]) / 1150.0f;
                stepChamber(mufflerP[0], mufflerRho[0], mufflerT[0], vEff, dt,
                            mufInM[0] - sharedTpOutM - sharedHelmM,
                            mufInMT[0] - sharedTpOutMT - sharedHelmMT + midDetMT,
                            gammaEx, Rgas, -60000.0f, 300000.0f, float(silencerWallK[0]), mufWallRate, pAmb);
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
                exhTailpipes[1].u[32] = exhTailpipes[0].u[32];
                exhTailpipes[1].T[0] = exhTailpipes[0].T[0];
                exhTailpipes[1].T[31] = exhTailpipes[0].T[31];
                for (int k = 0; k < 32; ++k) exhTailpipes[1].p[k] = exhTailpipes[0].p[k];
            }
        }

        // --------------------------------------------------------------------
        // 3. 3 kHz DITTUS-BOELTER RATE & PIPE METAL WALL ODE
        //    (Updates ONLY hRate[] & Twall[]; thermal gas relaxation runs smoothly every 96 kHz tick -> ZERO 12 kHz spur!)
        // --------------------------------------------------------------------
        if (++thermalSubCounter >= 32) {
            thermalSubCounter = 0;
            float dtTh = dt * 32.0f;
            // Match gas relaxation to m*cv*k*(Tgas-Twall) at the thermal
            // rate. Use geometric volume for shell mass even with flap open.
            double outsideH = 10.+4.*std::sqrt(std::abs(vehicleSpeedMs));
            auto heatShell = [&](double& metal, float gas, float density, float vol,
                                 float size, float rate, float surface) {
                double heat = density*vol*Rgas/(gammaEx-1.)*rate*(gas-metal);
                double ambientLoss = surface*(metal-tAmb)*
                    (outsideH+0.72*5.6704e-8*(metal+tAmb)*(metal*metal+tAmb*tAmb));
                metal += dtTh*(heat-ambientLoss)/(180.+size*145000.);
            };
            // Preserve exposed shell convective area even when active exhaust bypasses volume.
            mufWallRate = 34.f*std::cbrt(0.0135f/shellVol)*(shellVol/std::max(activeVol, 0.0005f));
            for (int b=0;b<numExhBanks;++b)
                heatShell(manifoldWallK[b],collectorT[b],collectorRho[b],cfgCollectorVol,
                          cfgCollectorVol,colWallRate,0.02f+12.f*cfgCollectorVol);
            for (int b=0;b<((isSingleExit||mergeAtMuffler)?1:2);++b)
                heatShell(silencerWallK[b],mufflerT[b],mufflerRho[b],activeVol,
                          shellVol,mufWallRate,0.04f+16.f*shellVol);
            if (isSingleExit||mergeAtMuffler) silencerWallK[1]=silencerWallK[0];
            float bikeAirCool = isMotorcycle ? (0.015f * std::abs(vehicleSpeedMs)) : 0.0f;
            for (int i = 0; i < activeCylinders; ++i) {
                float runWallT = std::max(tAmb + warmFraction * intakeRunners[i].wallCoolCoeff, turboChargeTempK);
                intakeRunners[i].updateWallHeatRates(dtTh, tAmb, runWallT, false);
                exhPrimaries[i].updateWallHeatRates(dtTh, tAmb, tAmb, true, bikeAirCool);
            }
            const bool dualSnorkelsToSinglePlen = isSingleIntakePlenum && isITB && !isSingleBank;
            const int numSnorkels = (isSingleIntakePlenum && !dualSnorkelsToSinglePlen) ? 1 : 2;
            for (int s = 0; s < numSnorkels; ++s) {
                float snWallT = isForcedInduction ? turboChargeTempK : (tAmb + warmFraction*intakeSnorkels[s].wallCoolCoeff);
                intakeSnorkels[s].updateWallHeatRates(dtTh, tAmb, snWallT, false);
            }
            if (isSupercharged) {
                scInletPipe.updateWallHeatRates(dtTh, tAmb, tAmb + warmFraction*8.0f, false);
            }
            for (int b = 0; b < numExhBanks; ++b) {
                exhCollectors[b].updateWallHeatRates(dtTh, tAmb, tAmb, true, bikeAirCool);
            }
            int numOutBanks = isSingleExit ? 1 : 2;
            for (int b = 0; b < numOutBanks; ++b) {
                exhTailpipes[b].updateWallHeatRates(dtTh, tAmb, tAmb, true, bikeAirCool);
            }
        }
    }
};

} // namespace gt3
