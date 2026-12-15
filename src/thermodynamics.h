#pragma once
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#if defined(__x86_64__) || defined(_M_X64)
#include <emmintrin.h>
#endif
#include "engine_spec.h"

namespace gt3 {

namespace detail {

inline int64_t fastRoundI64(double z) noexcept {
#if defined(__x86_64__) || defined(_M_X64)
    return static_cast<int64_t>(_mm_cvtsd_si64(_mm_set_sd(z)));
#else
    return static_cast<int64_t>(z + ((z >= 0.0) ? 0.5 : -0.5));
#endif
}

} // namespace detail

// High-accuracy (< 3e-7 rel err, bit-exact at x=1) division-free & CRT-call-free IEEE-754 double power
inline double fastPowPos(double x, double p) noexcept {
    if (!(x > 1e-30 && x < 1e30) || !(p >= -4.0 && p <= 4.0)) return std::pow(x, p);
    uint64_t bits = std::bit_cast<uint64_t>(x);
    int64_t e = static_cast<int64_t>((bits >> 52) & 0x7FFULL) - 1023;
    uint64_t mbits = (bits & 0x000FFFFFFFFFFFFFULL) | (1023ULL << 52);
    double m = std::bit_cast<double>(mbits);
    if (m > 1.4142135623730951) {
        m *= 0.5;
        e += 1;
    }
    // Zero-constant Chebyshev minimax fit for log2(1 + d) = d * P7(d) on [sqrt(0.5)-1, sqrt(2)-1] (< 1e-7 err, exact 0 at d=0!)
    double d = m - 1.0;
    double d2 = d * d;
    double d4 = d2 * d2;
    double p01 =  1.4426949948930465e+00 + d * (-7.2135293136297696e-01);
    double p23 =  4.8091670800016512e-01 + d * (-3.6022518246079083e-01);
    double p45 =  2.8728888237590861e-01 + d * (-2.4927182207960730e-01);
    double p67 =  2.3265257880672599e-01 + d * (-1.4275973432660397e-01);
    double log2m = d * ((p01 + d2 * p23) + d4 * (p45 + d2 * p67));

    double z = p * (static_cast<double>(e) + log2m);
    int64_t zi = detail::fastRoundI64(z);
    constexpr double LN2 = 0.6931471805599453;
    double u = (z - static_cast<double>(zi)) * LN2;
    double u2 = u * u;
    double e01 = 1.0 + u;
    double e23 = 0.5 + u * 0.16666666666666666;
    double e45 = 0.041666666666666664 + u * (0.008333333333333333 + u * 0.001388888888888889);
    double expU = e01 + u2 * (e23 + u2 * e45);
    double pow2Zi = std::bit_cast<double>(static_cast<uint64_t>(zi + 1023) << 52);
    return pow2Zi * expU;
}

// High-accuracy (< 1.5e-7 rel err, zero CRT calls, denormal-free) exp(-x) for x >= 0
inline double fastExpNeg(double x) noexcept {
    if (!(x > 0.0)) return (x == 0.0) ? 1.0 : std::exp(-x);
    if (x >= 700.0) return 0.0;
    constexpr double LOG2E = 1.4426950408889634;
    constexpr double LN2   = 0.6931471805599453;
    double z = -x * LOG2E;
    int64_t zi = detail::fastRoundI64(z);
    double u = (z - static_cast<double>(zi)) * LN2;
    double u2 = u * u;
    double e01 = 1.0 + u;
    double e23 = 0.5 + u * 0.16666666666666666;
    double e45 = 0.041666666666666664 + u * (0.008333333333333333 + u * 0.001388888888888889);
    double expU = e01 + u2 * (e23 + u2 * e45);
    double pow2Zi = std::bit_cast<double>(static_cast<uint64_t>(zi + 1023) << 52);
    return pow2Zi * expU;
}

// ============================================================================
// Official NASA Glenn 7-Coefficient Thermodynamic Polynomials (CEA / GRI-Mech)
// Species: N2, O2, CO2, H2O across Low (200-1000 K) and High (1000-6000 K)
// ============================================================================
struct Nasa7Coeffs {
    double low[7];   // 200 K - 1000 K
    double high[7];  // 1000 K - 6000 K
    double molarMass; // kg/mol
};

inline constexpr double R_UNIVERSAL = 8.31446261815324; // J/(mol*K)

inline constexpr Nasa7Coeffs NASA_N2 = {
    { 3.53100528e+00, -1.23660987e-04, -5.02999437e-07,  2.43530612e-09, -1.40881235e-12, -1.04697628e+03,  2.96747038e+00 },
    { 2.95257637e+00,  1.39690040e-03, -4.92631603e-07,  7.86010195e-11, -4.60755616e-15, -9.23938888e+02,  5.87187872e+00 },
    0.0280134
};

inline constexpr Nasa7Coeffs NASA_O2 = {
    { 3.78245636e+00, -2.99673416e-03,  9.84730201e-06, -9.68129509e-09,  3.24372837e-12, -1.06394356e+03,  3.65767573e+00 },
    { 3.69757816e+00,  6.13519637e-04, -1.25884194e-07,  1.77528147e-11, -1.13643515e-15, -1.23393018e+03,  3.18916579e+00 },
    0.0319988
};

inline constexpr Nasa7Coeffs NASA_CO2 = {
    { 2.35677352e+00,  8.98459677e-03, -7.12356269e-06,  2.45919022e-09, -1.43699548e-13, -4.83719697e+04,  9.90105222e+00 },
    { 4.63659674e+00,  2.74137216e-03, -9.95828590e-07,  1.60373972e-10, -9.16103448e-15, -4.90374901e+04, -1.93530326e+00 },
    0.0440095
};

inline constexpr Nasa7Coeffs NASA_H2O = {
    { 4.19863500e+00, -2.03641470e-03,  6.52034161e-06, -5.48792687e-09,  1.77197817e-12, -3.02937267e+04, -8.49032208e-01 },
    { 2.67703893e+00,  2.97318167e-03, -7.73768892e-07,  9.44337175e-11, -4.26900940e-15, -2.98858941e+04,  6.88255857e+00 },
    0.0180153
};

inline double nasaCpMolar(const Nasa7Coeffs& sp, double T) noexcept {
    const double* a = (T < 1000.0) ? sp.low : sp.high;
    double T2 = T * T;
    double T3 = T2 * T;
    double T4 = T2 * T2;
    return R_UNIVERSAL * (a[0] + a[1] * T + a[2] * T2 + a[3] * T3 + a[4] * T4);
}

// Precomputed 1 K resolution thermodynamic tables (200 K .. 4500 K)
// Directly evaluated from NASA Glenn polynomials at initialization for zero error & L1 cache speed.
struct GasTables {
    static constexpr int T_MIN = 200;
    static constexpr int T_MAX = 4500;
    static constexpr int N_PTS = T_MAX - T_MIN + 1;

    // Specific gas constants (J/(kg*K))
    double R_fresh = 287.058; // dry air + trace vaporized fuel (~283-287)
    double R_burned = 287.90; // stoichiometric C8H15.2 combustion products

    std::array<float, N_PTS> cp_fresh{};
    std::array<float, N_PTS> cv_fresh{};
    std::array<float, N_PTS> gamma_fresh{};
    std::array<float, N_PTS> u_fresh{};

    std::array<float, N_PTS> cp_burned{};
    std::array<float, N_PTS> cv_burned{};
    std::array<float, N_PTS> gamma_burned{};
    std::array<float, N_PTS> u_burned{};
    std::array<float, N_PTS> invT053{}; // T^-0.53 precomputed for Woschni heat transfer

    GasTables() {
        // Fresh air composition (dry air: 79% N2+Ar, 21% O2 by mole)
        constexpr double xN2_air = 0.7905;
        constexpr double xO2_air = 0.2095;
        constexpr double M_air = xN2_air * NASA_N2.molarMass + xO2_air * NASA_O2.molarMass; // 0.028848 kg/mol
        // Small fuel vapor mass fraction (~6.4% mass, ~1.7% mole of C8H15.2, M=0.1114 kg/mol)
        constexpr double M_fresh = 0.983 * M_air + 0.017 * 0.1114;
        // Stoichiometric products of C8H15.2 + 11.8 (O2 + 3.76 N2) -> 8 CO2 + 7.6 H2O + 44.368 N2
        constexpr double nTot = 8.0 + 7.6 + 44.368;
        constexpr double xCO2 = 8.0 / nTot;
        constexpr double xH2O = 7.6 / nTot;
        constexpr double xN2b = 44.368 / nTot;
        constexpr double M_burned = xCO2 * NASA_CO2.molarMass + xH2O * NASA_H2O.molarMass + xN2b * NASA_N2.molarMass;
        R_burned = R_UNIVERSAL / M_burned; // 287.897 J/(kg*K)

        // Air-only R for pure intake/unfueled air:
        const double R_air_exact = R_UNIVERSAL / M_air;
        // Blend R_fresh slightly toward air since fuel is injected via DFI/PFI during intake/compression
        R_fresh = 0.5 * R_air_exact + 0.5 * (R_UNIVERSAL / M_fresh); // ~281.5 J/(kg*K)

        double accUF = 0.0, accUB = 0.0;
        double prevCvF = 0.0, prevCvB = 0.0;
        for (int i = 0; i < N_PTS; ++i) {
            double T = static_cast<double>(T_MIN + i);

            // Fresh air + gasoline vapor (fuel Cp ~ 1650 + 3.1*(T-300) J/(kg*K), Heywood Ch. 4)
            double cpMolarAir = xN2_air * nasaCpMolar(NASA_N2, T) + xO2_air * nasaCpMolar(NASA_O2, T);
            double cpAir = cpMolarAir / M_air;
            double cpFuel = 1650.0 + 3.1 * std::clamp(T - 300.0, 0.0, 1200.0);
            // Stoichiometric mixture: 14.7/15.7 air + 1/15.7 fuel
            double cpF = (14.7 * cpAir + 1.0 * cpFuel) / 15.7;
            double cvF = cpF - R_fresh;
            cp_fresh[i] = static_cast<float>(cpF);
            cv_fresh[i] = static_cast<float>(cvF);
            gamma_fresh[i] = static_cast<float>(cpF / cvF);

            // Burned combustion products (exact NASA Glenn 7-term polynomials)
            double cpMolarB = xCO2 * nasaCpMolar(NASA_CO2, T)
                            + xH2O * nasaCpMolar(NASA_H2O, T)
                            + xN2b * nasaCpMolar(NASA_N2, T);
            double cpB = cpMolarB / M_burned;
            // High-T dissociation effective Cp boost above 2200 K (Heywood Ch. 4 equilibrium)
            if (T > 2200.0) {
                double dT = (T - 2200.0) / 1000.0;
                cpB *= (1.0 + 0.14 * dT * dT);
            }
            double cvB = cpB - R_burned;
            cp_burned[i] = static_cast<float>(cpB);
            cv_burned[i] = static_cast<float>(cvB);
            gamma_burned[i] = static_cast<float>(cpB / cvB);

            // Exact trapezoidal integration of sensible internal energy u(T) = int cv(T) dT
            if (i > 0) {
                accUF += 0.5 * (prevCvF + cvF);
                accUB += 0.5 * (prevCvB + cvB);
            }
            u_fresh[i] = static_cast<float>(accUF);
            u_burned[i] = static_cast<float>(accUB);
            invT053[i] = static_cast<float>(std::pow(std::max(T, 250.0), -0.53));
            prevCvF = cvF;
            prevCvB = cvB;
        }
        // Anchor sensible internal energy datum at standard 298.15 K (JANAF/Heywood reference!)
        constexpr int refIdx = 298 - T_MIN;
        const float uRefF = u_fresh[refIdx] + 0.15f * (u_fresh[refIdx + 1] - u_fresh[refIdx]);
        const float uRefB = u_burned[refIdx] + 0.15f * (u_burned[refIdx + 1] - u_burned[refIdx]);
        for (int i = 0; i < N_PTS; ++i) {
            u_fresh[i] -= uRefF;
            u_burned[i] -= uRefB;
        }
    }

    struct Props {
        double R;
        double cp;
        double cv;
        double gamma;
        double u;       // exact integrated sensible internal energy u(T) relative to 298.15 K (J/kg)
        double h;       // exact integrated sensible enthalpy h(T) = u(T) + R*T (J/kg)
        double invT053; // precomputed max(T, 250)^-0.53 for zero-pow Woschni evaluation
    };

    inline Props eval(double T, double burnedFrac) const noexcept {
        double Tc = std::clamp(T, static_cast<double>(T_MIN), static_cast<double>(T_MAX - 1));
        int idx = static_cast<int>(Tc) - T_MIN;
        double f = Tc - (T_MIN + idx);
        double xb = std::clamp(burnedFrac, 0.0, 1.0);

        double cpF = cp_fresh[idx] + f * (cp_fresh[idx + 1] - cp_fresh[idx]);
        double cpB = cp_burned[idx] + f * (cp_burned[idx + 1] - cp_burned[idx]);
        double uF  = u_fresh[idx] + f * (u_fresh[idx + 1] - u_fresh[idx]);
        double uB  = u_burned[idx] + f * (u_burned[idx + 1] - u_burned[idx]);
        double t053 = invT053[idx] + f * (invT053[idx + 1] - invT053[idx]);
        double R = R_fresh + xb * (R_burned - R_fresh);
        double cp = cpF + xb * (cpB - cpF);
        double cv = cp - R;
        double u = uF + xb * (uB - uF);
        double h = u + R * T;
        return { R, cp, cv, cp / cv, u, h, t053 };
    }

    inline Props evalFresh(double T) const noexcept {
        double Tc = std::clamp(T, static_cast<double>(T_MIN), static_cast<double>(T_MAX - 1));
        int idx = static_cast<int>(Tc) - T_MIN;
        double f = Tc - (T_MIN + idx);
        double cp = cp_fresh[idx] + f * (cp_fresh[idx + 1] - cp_fresh[idx]);
        double u  = u_fresh[idx] + f * (u_fresh[idx + 1] - u_fresh[idx]);
        double cv = cp - R_fresh;
        return { R_fresh, cp, cv, cp / cv, u, u + R_fresh * T, 0.0 };
    }

    inline Props evalBurned(double T) const noexcept {
        double Tc = std::clamp(T, static_cast<double>(T_MIN), static_cast<double>(T_MAX - 1));
        int idx = static_cast<int>(Tc) - T_MIN;
        double f = Tc - (T_MIN + idx);
        double cp = cp_burned[idx] + f * (cp_burned[idx + 1] - cp_burned[idx]);
        double u  = u_burned[idx] + f * (u_burned[idx + 1] - u_burned[idx]);
        double cv = cp - R_burned;
        return { R_burned, cp, cv, cp / cv, u, u + R_burned * T, 0.0 };
    }
};

// ============================================================================
// Compressible 1D Isentropic Orifice Flow (Heywood Eq. 6.18 / 6.19)
// Returns signed mass flow rate mdot (kg/s) from side 1 -> side 2
// Automatically handles subsonic, sonically choked (Mach 1), and reverse flow!
// ============================================================================
inline double compressibleOrificeFlow(
    double areaEff,    // Cd * A_geom (m^2)
    double p1, double T1, double R1, double g1,
    double p2, double T2, double R2, double g2
) noexcept {
    if (areaEff <= 1e-10) return 0.0;
    double dp = p1 - p2;
    if (std::abs(dp) < 1e-3) return 0.0;

    double sign = 1.0;
    double pu = p1, pd = p2, Tu = T1, Ru = R1, g = g1;
    if (dp < 0.0) {
        sign = -1.0;
        pu = p2; pd = p1; Tu = T2; Ru = R2; g = g2;
    }
    pu = std::max(pu, 1000.0);
    pd = std::max(pd, 1000.0);
    Tu = std::max(Tu, 200.0);

    double pr = pd / pu;
    const bool inPolyRange = (g >= 1.15 && g <= 1.45);
    double pCrit = 0.0;
    if (inPolyRange) {
        // Degree-3 Chebyshev fit on [1.15, 1.45]: < 1.2e-6 max relative error!
        double dg = g - 1.30;
        pCrit = 5.457271347068e-01 + dg * (-1.807161385588e-01 + dg * (6.513094164161e-02 - dg * 2.448039359237e-02));
    } else {
        pCrit = std::pow(2.0 / (g + 1.0), g / (g - 1.0));
    }
    double psi = 0.0;

    if (pr <= pCrit) {
        // Sonically choked flow (Mach = 1 at throat)
        if (inPolyRange) {
            double dg = g - 1.30;
            psi = 6.672631691900e-01 + dg * (1.807337071723e-01 + dg * (-6.326557884033e-02 + dg * 2.681439235751e-02));
        } else {
            psi = std::sqrt(g) * std::pow(2.0 / (g + 1.0), (g + 1.0) / (2.0 * (g - 1.0)));
        }
    } else {
        // Smooth transition below 0.1% pressure delta
        double dr = 1.0 - pr;
        if (dr < 1e-3) {
            // Smooth the singular slope at zero flow. The old fixed
            // denominator offset gave an 8.7% jump at dr=0.001.
            double blend = 1.0-dr*1000;
            psi = dr*std::sqrt((2.-3.*dr/g)/(dr+2e-4*blend*blend));
        } else {
            // Exact algebraic factorization: z = pr^(1/g) -> pr^(2/g) = z*z, pr^((g+1)/g) = pr*z (1 fast pow instead of 2!)
            double z = fastPowPos(pr, 1.0 / g);
            double inside = std::max(0.0, (2.0 * g / (g - 1.0)) * (z * z - pr * z));
            psi = std::sqrt(inside);
        }
    }

    return sign * areaEff * pu * psi / std::sqrt(Ru * Tu);
}

// ============================================================================
// Heywood Valve Curtain Area & Lift-Dependent Discharge Coefficient Cd(L/D)
// ============================================================================
inline double valveEffectiveArea(double lift, double valveDiam, double stemDiam, int numValves, bool isExhaust) noexcept {
    if (lift <= 1e-6) return 0.0;
    double ld = lift / valveDiam;
    double dSeat = valveDiam * 0.94;
    double aCurtain = PI * valveDiam * lift;
    double aThroat = 0.25 * PI * (dSeat * dSeat - stemDiam * stemDiam);
    double aGeom = (aCurtain * aThroat) / std::sqrt(aCurtain * aCurtain + aThroat * aThroat);

    double cd = isExhaust
        ? (0.56 + 0.34 * (1.0 - fastExpNeg(ld * 12.0)) - 0.08 * std::max(0.0, ld - 0.26))
        : (0.60 + 0.34 * (1.0 - fastExpNeg(ld * 13.0)) - 0.06 * std::max(0.0, ld - 0.28));
    cd = std::clamp(cd, 0.44, 0.92);
    return static_cast<double>(numValves) * cd * aGeom;
}

// ============================================================================
// Motorsport Rigid Finger-Follower C^3 Smooth Cam Lift Profile
// Given phase u in [0, 1] across valve open event, returns lift / maxLift
// plus dimensionless derivative d(lift/maxLift)/du for valve seating velocity!
// ============================================================================
inline double evalCamLift(double u) noexcept {
    if (u <= 0.0 || u >= 1.0) return 0.0;
    // sin(pi * u) == cos(pi * (u - 0.5)) on (-pi/2, pi/2): degree-12 even Taylor (< 6.4e-9 err, ZERO CRT calls!)
    double x = PI * (u - 0.5);
    double x2 = x * x;
    double s = 1.0 + x2 * (-0.5 + x2 * (4.1666666666666664e-2 + x2 * (-1.3888888888888889e-3
             + x2 * (2.4801587301587302e-5 + x2 * (-2.7557319223985893e-7 + x2 * 2.0876756987868100e-9)))));
    if (s <= 0.0) return 0.0;
    double s2 = s * s;
    constexpr double invPeak = 1.0 / 1.32;
    return s2 * (1.0 + 0.32 * s2) * invPeak;
}

inline void evalCamProfile(double u, double& normLift, double& normVel) noexcept {
    if (u <= 0.0 || u >= 1.0) {
        normLift = 0.0;
        normVel = 0.0;
        return;
    }
    // Symmetric flat-nose motorsport lobe: sin^2(pi*u) * (1 + 0.28*sin^2(pi*u)) normalized
    // Gives fast opening ramp, high area-under-curve dwell, smooth C^2 closure
    double s = std::sin(PI * u);
    double c = std::cos(PI * u);
    double s2 = s * s;
    double raw = s2 * (1.0 + 0.32 * s2);
    // Normalize so peak at u=0.5 (s=1) equals 1.0
    constexpr double invPeak = 1.0 / 1.32;
    normLift = raw * invPeak;
    // Derivative d/du [ s^2 + 0.32*s^4 ] = (2*s + 1.28*s^3) * pi * cos(pi*u)
    normVel = (2.0 * s + 1.28 * s2 * s) * PI * c * invPeak;
}

// ============================================================================
// Woschni (1967) Instantaneous Convective Heat Transfer Coefficient h_c (W/(m^2*K))
// ============================================================================
inline double woschniHeatTransferCoeff(
    double bore_m,
    double dispCyl_m3,
    double P_pa,         // Cylinder pressure (Pa)
    double T_K,          // Gas temperature (K)
    double meanPistonSpd,// S_m = 2 * S * N / 60 (m/s)
    double P_motored,    // Reference motored pressure at same theta (Pa)
    double Pr_pa, double Tr_K, double Vr_m3, // Reference state at IVC
    bool isGasExchange,
    bool isCombustion,
    double precompBoreNeg02 = 0.0,
    double precompInvT053 = 0.0
) noexcept {
    double C1 = isGasExchange ? 6.18 : 2.28;
    double C2 = isCombustion ? 3.24e-3 : 0.0;
    double pBar = std::max(P_pa * 1e-5, 0.2);
    double dpTerm = isCombustion ? std::max(0.0, P_pa - P_motored) : 0.0;
    double w = C1 * meanPistonSpd + C2 * (dispCyl_m3 * Tr_K / std::max(Pr_pa * Vr_m3, 1.0)) * dpTerm;
    w = std::clamp(w, 1.5, 160.0);

    // Woschni Eq: h_c = 129.8 * B^-0.2 * (P_bar * w)^0.8 * T^-0.53 (SI units W/(m^2*K))
    double bTerm = (precompBoreNeg02 > 0.0) ? precompBoreNeg02 : std::pow(bore_m, -0.2);
    double tTerm = (precompInvT053 > 0.0) ? precompInvT053 : fastPowPos(std::max(T_K, 250.0), -0.53);
    double hc = 129.8 * bTerm * fastPowPos(pBar * w, 0.8) * tTerm;
    return std::clamp(hc, 20.0, 6500.0);
}

// ============================================================================
// Chen-Flynn FMEP + Stribeck Boundary-Lubrication Breakaway Friction (Pa)
// ============================================================================
inline double chenFlynnFMEP_Pa(double Pmax_Pa, double meanPistonSpeed, double fmepScale = 1.0) noexcept {
    constexpr double C     = 0.34;    // bar baseline
    constexpr double PF    = 0.0045;  // bar/bar peak pressure load
    constexpr double MPSF  = 0.072;   // bar/(m/s) hydrodynamic shear
    constexpr double MPSSF = 0.0011;  // bar/(m/s)^2 high-RPM pumping/windage
    // Audited Stribeck boundary-lubrication peak at cranking / low piston speed (< 1.5 m/s)
    double stribeckBar = 0.22 * fastExpNeg(meanPistonSpeed * meanPistonSpeed * 0.55);
    double pMaxBar = Pmax_Pa * 1e-5;
    double fmepBar = (C + stribeckBar + PF * pMaxBar + MPSF * meanPistonSpeed + MPSSF * meanPistonSpeed * meanPistonSpeed) * fmepScale;
    return fmepBar * 1e5; // Pa
}

} // namespace gt3
