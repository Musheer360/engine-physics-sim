#pragma once
#include <algorithm>
#include "engine_spec.h"

namespace gt3 {

// Temperatures in deg C, pressure in bar and work in J. Effective thermal
// masses, damage limits and wear coefficients are estimates, not OEM data.
// Step at 1 kHz from integrated work, not a subsample of the combustion pulse.
struct MechanicalHealth {
    enum class Failure { None, Rod, Timing, Piston, Seized };
    Failure failure = Failure::None;
    double headC{}, oilC{}, skirtC{}, clutchC{}, beltC{}, starterC{};
    double intercoolerC{}, airboxC{};
    double oilBar{}, viscosity{}, clearanceUm{}, frictionScale = 1, scuff{};
    double clutchScale = 1, slipW{}, valveFloat{}, tensileN{}, valveWork{}, timingStress{};
    double knock{}, knockWork{}, beltSlip{}, beltTensionN{}, beltWear{}, charge = 1;
    double wallJ{}, frictionJ{}, slipJ{}, tireJ{}, tireW{}, starterJ{}, meanOmega{}, lastOmega{};
    double beltVelocity{}, maxPressure{}, grindIntensity{}, shockJ{};
    int ticks{}, poppedGear{}, failedGear{};
    uint16_t strippedMask{};
    std::array<double,8> synchro{}, teeth{};
    bool burned{}, snapped{}, fan{}, air{}, protectedMode{};
    float impact{}, snap{}, clunk{}, ping{};
    bool locked() const noexcept { return failure != Failure::None; }
    bool isGearStripped(int g) const noexcept {
        return g >= 1 && g <= 7 && (((strippedMask & static_cast<uint16_t>(1u << g)) != 0) || teeth[g] >= 1.0);
    }
    bool anyGearStripped() const noexcept { return strippedMask != 0; }

    void reset(const EngineConfig& c, double amb, bool warm, double omega) noexcept {
        *this = {};
        air = c.layout == EngineLayout::SingleCyl || c.layout == EngineLayout::ParallelTwin270;
        headC = warm ? (air ? 135 : 90) : amb;
        oilC = warm ? 98 : amb;
        skirtC = warm ? headC + 20 : amb;
        clutchC = warm && c.isMotorcycle ? oilC : amb;
        beltC = warm ? 60 : amb;
        starterC = amb;
        intercoolerC = amb;
        airboxC = warm ? (amb + 4.0) : amb;
        lastOmega = meanOmega = omega;
        oilBar = warm ? 1.6 : 0;
        viscosity = warm ? 11 : 150;
        clearanceUm = c.bore*1e6*0.001;
    }

    double wallK(const EngineConfig& c) const noexcept {
        // Gas-side effective temperature, calibrated to the old warm wall.
        double warm = air ? 135 : 90;
        return 273.15 + headC + (c.airCooledWallTempK-273.15-warm) *
            std::clamp((headC-25)/(warm-25), 0.0, 1.0);
    }

    void grind(const EngineConfig& c, int g, double mismatch) noexcept {
        if (g < 1 || g > c.numGears) return;
        // Equivalent input shaft inertia, reflected to the clutch.
        double joules = 0.5 * (c.isMotorcycle ? 0.0012 : 0.012) * mismatch*mismatch;
        auto& wear = synchro[g];
        if (!protectedMode) wear = std::min(1.0, wear + joules/(c.isMotorcycle ? 3200 : 12500));
        grindIntensity = std::min(1.0, std::abs(mismatch)/180) * (0.6 + 1.5*wear);
        if (wear >= 1 && !protectedMode) clunk=0.55f;
    }

    // A sudden clutch engagement puts mismatch energy into torsion of the
    // shafts and cush drive. Slow engagement dissipates it in the lining.
    void engage(const EngineConfig& c, int g, double slip, double reflectedI, double releaseRate) noexcept {
        if (protectedMode || g<=0 || g>c.numGears || releaseRate<6.5) return;
        double reducedI = c.engineInertia*reflectedI/(c.engineInertia+reflectedI);
        shockJ = 0.5*reducedI*slip*slip*std::min(1., (releaseRate-6.5)/18.5);
        // The hub damper absorbs ordinary synchronised shifts before its
        // travel limit. Shock grows only beyond that stored-energy capacity.
        double travel = 0.5*c.redlineRpm*TWO_PI/60;
        shockJ = std::max(0.,shockJ-0.5*reducedI*travel*travel);
        const double stiffness = 1.5*c.maxClutchTorque; // Nm/rad
        double peak = std::sqrt(2*stiffness*shockJ*0.055);
        double overload = std::max(0., peak/c.maxClutchTorque - 1.15);
        teeth[g] = std::min(1.,teeth[g] + 0.56*overload*overload);
        if (teeth[g] >= 1) {
            failedGear = g;
            strippedMask |= static_cast<uint16_t>(1u << g);
            clunk = 1;
        }
        else if (synchro[g] > 0.65 && peak*synchro[g] > c.maxClutchTorque) {
            poppedGear = g;
            clunk = 0.65f;
        }
    }

    void step(const EngineConfig& c, double ambient, double speed, double omega, double limit,
              double boost, double scTorque, double throttle, double dt, bool dynoCellFan = false) noexcept {
        double litres = c.displacementTotal*1000;
        double rpm = omega*60/TWO_PI;
        double rev = rpm/limit;
        double friction = frictionJ/dt;
        slipW = slipJ/dt;
        tireW += (tireJ/dt-tireW)*dt/(0.015+dt);
        tireJ=0;
        // Jacket/head and sump are coupled energy reservoirs. Wet clutch
        // shares its heat sink with the oil. Fan thermostat has hysteresis.
        if (!air) fan = headC > (fan ? 94 : 101);
        double thermostat = std::clamp((headC-82)/14, 0., 1.);
        double ua = air ? (4.5 + 7*std::sqrt(speed)) :
            (5 + thermostat*(12 + (fan ? 88 : 0) + 42*std::sqrt(speed)));
        double oilToHead = (oilC-headC)*litres*(air ? 50 : 120);
        double clutchLoss = (clutchC-(c.isMotorcycle ? oilC : ambient)) *
            (c.isMotorcycle ? 18. : 4. + 0.22*speed);
        double clutchCapacity = c.isMotorcycle ? 260 + 390*litres : 650 + 220*litres;
        double effSlipJ = protectedMode ? 0.0 : slipJ;
        clutchC += (effSlipJ-clutchLoss*dt)/clutchCapacity;
        double oilLoss = (oilC-ambient)*litres*(4 + (air ? 2.2 : 1.6)*std::sqrt(speed));
        headC += (wallJ + 0.25*frictionJ + dt*(oilToHead-ua*litres*(headC-ambient))) /
                 (litres*(air ? 12500 : 21500));
        oilC += dt*(0.75*friction - oilToHead - oilLoss + (c.isMotorcycle ? clutchLoss : 0)) /
                (2500 + 3600*litres);
        skirtC += (headC + std::clamp((wallJ/dt+friction)/litres*0.0016,0.,58.) - skirtC)*dt/6;
        // Effective expansion of a cam-ground Al skirt against the liner.
        double diam = c.bore*1e6;
        clearanceUm = diam*((air ? 0.00164 : 0.00131) +
                      11e-6*(headC-20) - 19e-6*(skirtC-20));
        viscosity = std::clamp(10.5*std::exp(0.026*(100-oilC)),1.,600.); // cSt
        double pump = std::min(5.5,1.6*std::min(rpm/c.idleRpm,4.)*viscosity/10.5);
        oilBar += (pump-oilBar)*dt/0.070;
        double filmLoss = std::clamp((4.2-viscosity)/3.2,0.,1.);
        double contact = std::clamp(0.12-clearanceUm/(diam*0.0003),0.,1.);
        double distress = contact*filmLoss;
        // Preserve already-accumulated scuffing/wear even if damage is toggled OFF;
        // protectedMode only stops new distress/scuff/burn accumulation.
        frictionScale = 1. + 0.003*std::max(0.,90-oilC) + 10*scuff + (protectedMode ? 0. : 3*distress);
        if (!protectedMode && !locked()) {
            scuff += distress * frictionJ/(litres*16000);
            if (scuff >= 1 || (scuff>0.15 && rpm<90)) { failure=Failure::Seized; impact=0.6f; }
            if (clutchC >= 420 && !burned) { burned=true; clunk=0.25f; }
        }
        clutchScale = burned ? 0.055 :
            1.-0.78*std::clamp((clutchC-(c.isMotorcycle ? 260 : 300))/(c.isMotorcycle ? 160 : 120),0.,1.);

        // Physical intercooler & under-hood airbox thermal-mass heat soak ODEs.
        double coolSpeed = dynoCellFan ? std::max(speed, 45.0) : speed;
        double bayHeatW = (headC - airboxC) * (c.isMotorcycle ? 1.8 : 4.2);
        double airboxUa = (c.isMotorcycle ? 8.0 : 5.5) + (c.isMotorcycle ? 14.0 : 12.0) * std::sqrt(coolSpeed)
                        + 8.0 * std::min(rpm / std::max(limit, 1000.0), 1.2) * (0.15 + 0.85 * throttle);
        double airboxCap = c.isMotorcycle ? 260.0 : 650.0;
        airboxC = std::clamp(airboxC + dt * (bayHeatW - airboxUa * (airboxC - ambient)) / airboxCap, ambient - 5.0, 130.0);
        if (c.hasTurbo || c.hasSupercharger) {
            double pr = (101325.0 + std::max(0.0, boost)) / 101325.0;
            double tAmbK = ambient + 273.15;
            double tCompOutC = ambient + tAmbK * (std::pow(pr, 0.2857) - 1.0) / (c.hasSupercharger ? 0.76 : 0.72);
            double mAirEst = std::max(0.0, (rpm / 120.0) * c.displacementTotal * 1.15 * pr * (0.15 + 0.85 * throttle));
            double icHeatInW = mAirEst * 1005.0 * std::max(0.0, tCompOutC - intercoolerC) * (c.hasSupercharger ? 0.62 : 0.65);
            double icBaySoakW = (headC - intercoolerC) * (c.hasSupercharger ? 36.0 : 14.0);
            double icUa = (c.hasSupercharger ? 42.0 : 32.0) + (c.hasSupercharger ? 185.0 : 210.0) * std::sqrt(coolSpeed)
                        + (fan ? 55.0 : 0.0);
            double icCap = c.hasSupercharger ? 3600.0 : 4200.0;
            intercoolerC = std::clamp(intercoolerC + dt * (icHeatInW + icBaySoakW - icUa * (intercoolerC - ambient)) / icCap,
                                      ambient - 5.0, 165.0);
        } else {
            intercoolerC = ambient;
        }

        // Mean starter losses include winding I^2R at zero shaft speed.
        // Protected mode prevents new starter overheating or battery depletion.
        double effStarterJ = protectedMode ? 0.0 : starterJ;
        starterC += (effStarterJ - dt*(starterC-ambient)*3)/(130 + 110*litres);
        double batteryJ = c.isMotorcycle ? 2.6e5 : 2.4e6;
        double altWatts = c.isMotorcycle ? 280.0 : (950.0 + 70.0 * litres);
        double altCutIn = c.idleRpm * 0.72;
        double altFrac = std::clamp((rpm - altCutIn) / std::max(c.idleRpm * 0.25, 120.0), 0.0, 1.0);
        charge = std::clamp(charge + (altWatts * altFrac * dt - 2.0 * effStarterJ) / batteryJ, 0.0, 1.0);
        wallJ = frictionJ = slipJ = starterJ = 0;
        meanOmega += (omega-meanOmega)*dt/0.012;
        double accel = (meanOmega-lastOmega)/dt;
        lastOmega = meanOmega;
        if (c.hasSupercharger) {
            // Euler-Eytelwein traction limit. Tension difference times
            // crank pulley radius transmits compressor and rotor inertia load.
            double radius = 0.084;
            double tension = 2240*std::clamp(1.-0.006*std::max(0.,beltC-98),0.34,1.);
            double traction = 2*tension*std::tanh(0.38*3.05/2);
            double demand = std::abs(scTorque + 0.024*accel)/radius;
            beltTensionN = snapped ? 0 : tension+0.5*std::min(traction,demand);
            double sliding = std::clamp(1.-traction/std::max(1.,demand),0.,0.85);
            beltSlip += ((snapped || protectedMode ? 0 : sliding)-beltSlip)*dt/0.012;
            beltVelocity = snapped ? 0 : radius*omega*beltSlip;
            double work = beltVelocity*traction*dt;
            beltC += (work + dt*(0.011*scTorque*omega + 4*(headC-beltC) -
                     (6+0.7*speed)*(beltC-ambient)))/440;
            if (!snapped && !protectedMode) {
                beltWear += work*(1+std::max(0.,beltC-120)/30)/54000;
                if (beltWear>=1) { snapped=true; snap=1; beltVelocity=beltTensionN=0; }
            }
        }
        tensileN = c.massRecip*omega*omega*c.crankRadius*(1+c.rodRatio);
        double floatLoad = std::max(0.,rev*rev/(1.075*1.075)-1.);
        valveFloat = protectedMode ? 0 : std::min(1.,floatLoad*2.4);
        timingStress = rev*rev + std::abs(accel)*0.000045;
        if (!protectedMode && !locked()) {
            // Elastic limit estimated from rated peak inertia load with a
            // safety margin. Float work counts actual cam revolutions.
            double rated = limit*TWO_PI/60;
            double strength = 1.62*c.massRecip*rated*rated*c.crankRadius*(1+c.rodRatio);
            valveWork += valveFloat*valveFloat*rpm*dt/120;
            if (rev>1.13 && timingStress > 1.72 && std::abs(accel)>1400) failure=Failure::Timing;
            else if (tensileN>strength || valveWork>3.0) failure=Failure::Rod;
            if (locked()) impact=1;
        }
        // End-gas risk proxy, gated by firing pressure. Actual fuel octane
        // and flame chemistry are unknown. Accumulate excess pressure work.
        double thermal = (headC-(air ? 195 : 120))/36 + boost/2.5e5;
        double risk = std::max(0.,thermal)*throttle*std::clamp((maxPressure-52)/55,0.,1.);
        knock = protectedMode || locked() ? 0 : std::clamp(risk+std::max(0., (maxPressure-155)/20),0.,2.);
        if (knock > 0) {
            ping = float(knock);
            knockWork += knock*knock*maxPressure*1e5*c.displacementCyl*rpm*dt/120;
            if (knockWork>1.6e6*c.displacementCyl*1000) { failure=Failure::Piston; impact=1; }
        }
        maxPressure=0;
    }
};
} // namespace gt3
