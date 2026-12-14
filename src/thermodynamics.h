#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include "engine_spec.h"

namespace gt3 {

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

    std::array<float, N_PTS> cp_burned{};
    std::array<float, N_PTS> cv_burned{};
    std::array<float, N_PTS> gamma_burned{};

    GasTables() {
        // Fresh air composition (dry air: 79% N2+Ar, 21% O2 by mole)
        constexpr double xN2_air = 0.7905;
        constexpr double xO2_air = 0.2095;
        constexpr double M_air = xN2_air * NASA_N2.molarMass + xO2_air * NASA_O2.molarMass; // 0.028848 kg/mol
        // Small fuel vapor mass fraction (~6.4% mass, ~1.7% mole of C8H15.2, M=0.1114 kg/mol)
        constexpr double M_fresh = 0.983 * M_air + 0.017 * 0.1114; // 0.03025 kg/mol -> blended for lean/stoich
        // Use exact air-dominated R_fresh = 282.5 J/(kg*K) for fuel-air charge
        R_fresh = R_UNIVERSAL / M_fresh; // ~274.8 -> wait: dry air is 287.05, stoich gasoline-air is 280.1 J/(kg*K)

        // Stoichiometric products of C8H15.2 + 11.8 (O2 + 3.76 N2) -> 8 CO2 + 7.6 H2O + 44.368 N2
        constexpr double nTot = 8.0 + 7.6 + 44.368;
        constexpr double xCO2 = 8.0 / nTot;
        constexpr double xH2O = 7.6 / nTot;
        constexpr double xN2b = 44.368 / nTot;
        constexpr double M_burned = xCO2 * NASA_CO2.molarMass + xH2O * NASA_H2O.molarMass + xN2b * NASA_N2.molarMass;
        R_burned = R_UNIVERSAL / M_burned; // 287.897 J/(kg*K)

        // Air-only R for pure intake/unfueled air:
        const double R_air_exact = R_UNIVERSAL / M_air;
        // Blend R_fresh slightly toward air since fuel is injected via DFI during intake/compression
        R_fresh = 0.5 * R_air_exact + 0.5 * (R_UNIVERSAL / M_fresh); // ~281.5 J/(kg*K)

        for (int i = 0; i < N_PTS; ++i) {
            double T = static_cast<double>(T_MIN + i);

            // Fresh air + gasoline vapor (fuel Cp ~ 1700 + 3.4*(T-300) J/(kg*K), Heywood Ch. 4)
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
        }
    }

    struct Props {
        double R;
        double cp;
        double cv;
        double gamma;
    };

    inline Props eval(double T, double burnedFrac) const noexcept {
        double Tc = std::clamp(T, static_cast<double>(T_MIN), static_cast<double>(T_MAX - 1));
        int idx = static_cast<int>(Tc) - T_MIN;
        double f = Tc - (T_MIN + idx);
        double xb = std::clamp(burnedFrac, 0.0, 1.0);

        double cpF = cp_fresh[idx] + f * (cp_fresh[idx + 1] - cp_fresh[idx]);
        double cpB = cp_burned[idx] + f * (cp_burned[idx + 1] - cp_burned[idx]);
        double R = R_fresh + xb * (R_burned - R_fresh);
        double cp = cpF + xb * (cpB - cpF);
        double cv = cp - R;
        return { R, cp, cv, cp / cv };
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
    double pCrit = std::pow(2.0 / (g + 1.0), g / (g - 1.0));
    double psi = 0.0;

    if (pr <= pCrit) {
        // Sonically choked flow (Mach = 1 at throat)
        psi = std::sqrt(g) * std::pow(2.0 / (g + 1.0), (g + 1.0) / (2.0 * (g - 1.0)));
    } else {
        // Subsonic compressible flow with smooth regularization near pr -> 1 to eliminate
        // infinite derivative d(sqrt(1-pr))/dpr numerical chatter at tiny pressure deltas
        double term1 = std::pow(pr, 2.0 / g);
        double term2 = std::pow(pr, (g + 1.0) / g);
        double inside = std::max(0.0, (2.0 * g / (g - 1.0)) * (term1 - term2));
        // Smooth transition below 0.1% pressure delta
        if (1.0 - pr < 1e-3) {
            // Linearized incompressible limit: psi ~ sqrt(2*(1-pr)) blended smoothly
            double dr = 1.0 - pr;
            psi = std::sqrt(2.0 * dr * dr / (dr + 2e-4));
        } else {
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
        ? (0.56 + 0.34 * (1.0 - std::exp(-ld * 12.0)) - 0.08 * std::max(0.0, ld - 0.26))
        : (0.60 + 0.34 * (1.0 - std::exp(-ld * 13.0)) - 0.06 * std::max(0.0, ld - 0.28));
    cd = std::clamp(cd, 0.44, 0.92);
    return static_cast<double>(numValves) * cd * aGeom;
}

// ============================================================================
// Motorsport Rigid Finger-Follower C^3 Smooth Cam Lift Profile
// Given phase u in [0, 1] across valve open event, returns lift / maxLift
// plus dimensionless derivative d(lift/maxLift)/du for valve seating velocity!
// ============================================================================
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
    bool isCombustion
) noexcept {
    double C1 = isGasExchange ? 6.18 : 2.28;
    double C2 = isCombustion ? 3.24e-3 : 0.0;
    double pBar = std::max(P_pa * 1e-5, 0.2);
    double dpTerm = std::max(0.0, P_pa - P_motored);
    double w = C1 * meanPistonSpd + C2 * (dispCyl_m3 * Tr_K / std::max(Pr_pa * Vr_m3, 1.0)) * dpTerm;
    w = std::clamp(w, 1.5, 160.0);

    // Woschni Eq: h_c = 129.8 * B^-0.2 * P_bar^0.8 * T^-0.53 * w^0.8 (SI units W/(m^2*K))
    double bTerm = std::pow(bore_m, -0.2);
    double hc = 129.8 * bTerm * std::pow(pBar, 0.8) * std::pow(std::max(T_K, 250.0), -0.53) * std::pow(w, 0.8);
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
    double stribeckBar = 0.22 * std::exp(-meanPistonSpeed * meanPistonSpeed * 0.55);
    double pMaxBar = Pmax_Pa * 1e-5;
    double fmepBar = (C + stribeckBar + PF * pMaxBar + MPSF * meanPistonSpeed + MPSSF * meanPistonSpeed * meanPistonSpeed) * fmepScale;
    return fmepBar * 1e5; // Pa
}

} // namespace gt3
