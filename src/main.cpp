#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <windowsx.h>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include "engine_physics.h"
#include "hardware_rt.h"
#include "audio_wasapi.h"
#include "renderer_d3d11.h"

using namespace gt3;

struct AppState {
    RendererD3D11 renderer;
    WasapiPhysicsAudioHost host;
    SimControls ctrl{};
    EngineConfig cachedCfg = makeEngineConfig(EngineId::PorscheGT3_992);

    const EngineConfig& getCfg() {
        if (cachedCfg.id != ctrl.engineId) cachedCfg = makeEngineConfig(ctrl.engineId);
        return cachedCfg;
    }

    void clearHeldInputs() {
        keyThrottle = false;
        keyBrake = false;
        keyClutch = false;
        keyStarter = false;
        holdingStarterBtn = false;
        bool wasCaptured = mouseDown || (hwnd && GetCapture() == hwnd);
        mouseDown = false;
        activeSlider = UiSliderId::None;
        if (wasCaptured) ReleaseCapture();
    }

    uint32_t lastSeenGearDropSeq = 0;

    bool running = true;
    bool mouseDown = false;
    bool holdingStarterBtn = false;
    UiSliderId activeSlider = UiSliderId::None;

    bool keyThrottle = false;
    bool keyBrake = false;
    bool keyClutch = false;
    bool keyStarter = false;
    bool throttleOwnedBySlider = false;
    bool brakeOwnedBySlider = false;
    bool clutchOwnedBySlider = false;

    bool isRecording = false;
    std::ofstream recFile;
    std::string recFilePath;
    int recCounter = 1;

    // Borderless Fullscreen State (F11 / Alt+Enter / Top-Bar Button)
    HWND hwnd = nullptr;
    bool isFullscreen = false;
    WINDOWPLACEMENT savedWinPlacement{};
    DWORD savedWinStyle = WS_OVERLAPPEDWINDOW;

    void toggleFullscreen() {
        if (!hwnd) return;
        if (!isFullscreen) {
            savedWinStyle = static_cast<DWORD>(GetWindowLongW(hwnd, GWL_STYLE));
            savedWinPlacement.length = sizeof(WINDOWPLACEMENT);
            GetWindowPlacement(hwnd, &savedWinPlacement);
            MONITORINFO mi{};
            mi.cbSize = sizeof(MONITORINFO);
            if (GetMonitorInfoW(MonitorFromWindow(hwnd, MONITOR_DEFAULTTOPRIMARY), &mi)) {
                SetWindowLongW(hwnd, GWL_STYLE, (savedWinStyle & ~WS_OVERLAPPEDWINDOW) | WS_POPUP);
                SetWindowPos(hwnd, HWND_TOP,
                             mi.rcMonitor.left, mi.rcMonitor.top,
                             mi.rcMonitor.right - mi.rcMonitor.left,
                             mi.rcMonitor.bottom - mi.rcMonitor.top,
                             SWP_NOOWNERZORDER | SWP_FRAMECHANGED);
                isFullscreen = true;
            }
        } else {
            SetWindowLongW(hwnd, GWL_STYLE, savedWinStyle);
            SetWindowPlacement(hwnd, &savedWinPlacement);
            SetWindowPos(hwnd, nullptr, 0, 0, 0, 0,
                         SWP_NOMOVE | SWP_NOSIZE | SWP_NOZORDER | SWP_NOOWNERZORDER | SWP_FRAMECHANGED);
            isFullscreen = false;
        }
    }

    void switchEngine(EngineId id) {
        if (ctrl.engineId == id) return;
        ctrl.engineId = id;
        ctrl.highBoostMode = false;
        ctrl.triggerShiftGrind = ctrl.triggerShiftClick = false;
        ctrl.grindGear = 0;
        // Start cleanly in Neutral with clutch released (never dump clutch into 1st at idle in RoadManual!)
        ctrl.gear = 0;
        ctrl.throttle = 0.0;
        ctrl.brake = 0.0;
        ctrl.clutch = 0.0;
        throttleOwnedBySlider = false;
        brakeOwnedBySlider = false;
        clutchOwnedBySlider = false;
        const auto& cfg = getCfg();
        ctrl.dynoHoldRpm = std::clamp(ctrl.dynoHoldRpm, 1500.0, cfg.redlineRpm * 0.85);
    }

    void toggleRecording(const std::filesystem::path& directory = "recordings") {
        if (!isRecording) {
            std::error_code ec;
            std::filesystem::create_directories(directory,ec);
            if (ec) return;
            char fname[128];
            do {
                std::snprintf(fname, sizeof(fname), "engine_sim_capture_%02d.wav", recCounter++);
            } while (std::filesystem::exists(directory / fname,ec));
            if (ec) return;
            recFilePath = (directory / fname).string();
            recFile.open(recFilePath, std::ios::binary | std::ios::trunc);
            if (recFile.is_open()) {
                char zeroHdr[44]{};
                recFile.write(zeroHdr, 44);
                host.recReadPos.store(host.recWritePos.load(std::memory_order_acquire));
                host.recordedFrames.store(0);
                host.recDroppedFrames.store(0);
                host.recording.store(true, std::memory_order_release);
                isRecording = true;
            }
        } else {
            host.stopRecording();
            host.drainRecordingToStream(recFile);
            uint64_t totalBytes = static_cast<uint64_t>(recFile.tellp());
            uint32_t dataBytes = (totalBytes > 44) ? static_cast<uint32_t>(totalBytes - 44) : 0;
            uint32_t riffSize = 36 + dataBytes;
            uint32_t sr = host.deviceSampleRate.load();
            uint16_t audioFmt = 1, numCh = 2, bits = 16, blockAlign = 4;
            uint32_t byteRate = sr * blockAlign, fmtSz = 16;
            recFile.seekp(0, std::ios::beg);
            recFile.write("RIFF", 4); recFile.write((char*)&riffSize, 4); recFile.write("WAVE", 4);
            recFile.write("fmt ", 4); recFile.write((char*)&fmtSz, 4);
            recFile.write((char*)&audioFmt, 2); recFile.write((char*)&numCh, 2);
            recFile.write((char*)&sr, 4); recFile.write((char*)&byteRate, 4);
            recFile.write((char*)&blockAlign, 2); recFile.write((char*)&bits, 2);
            recFile.write("data", 4); recFile.write((char*)&dataBytes, 4);
            recFile.close();
            isRecording = false;
        }
    }

    void tryShiftGear(int targetGear) {
        const auto& cfg = getCfg();
        targetGear = std::clamp(targetGear, 0, cfg.numGears);
        if (targetGear == ctrl.gear) return;

        // Shifting into Neutral (0) is always allowed; shifting into a drive gear in RoadManual checks clutch!
        const auto& snap = host.getLatestTelemetry();
        bool needClutch = ctrl.manualClutchRequired && (ctrl.simMode == SimMode::RoadManual)
                       && (targetGear > 0) && (snap.rpm > 120.0);
        if (needClutch && ctrl.clutch < 0.55) {
            ctrl.grindGear = targetGear;
            ctrl.triggerShiftGrind = true; // Brass synchronizer crunch + UI banner!
            return;
        }
        ctrl.gear = targetGear;
        ctrl.triggerShiftClick = true; // Crisp mechanical shift-fork snick!
    }

    void handleUiAction(UiActionId id) {
        switch (id) {
            case UiActionId::SelectGT3:      switchEngine(EngineId::PorscheGT3_992); break;
            case UiActionId::SelectSupra:    switchEngine(EngineId::ToyotaSupra_2JZ); break;
            case UiActionId::SelectHayabusa: switchEngine(EngineId::SuzukiHayabusa_G3); break;
            case UiActionId::SelectSwift:    switchEngine(EngineId::MarutiSwift_K12N); break;
            case UiActionId::SelectRE650:    switchEngine(EngineId::RoyalEnfield_650); break;
            case UiActionId::SelectSplendor: switchEngine(EngineId::HeroSplendor_100); break;
            case UiActionId::SelectHellcat:  switchEngine(EngineId::DodgeHellcat_62V8); break;
            case UiActionId::TabOverview:    renderer.activeTab = RightTab::Overview; break;
            case UiActionId::TabDyno:        renderer.activeTab = RightTab::Dyno; break;
            case UiActionId::TabCylinders:   renderer.activeTab = RightTab::Cylinders; break;
            case UiActionId::TabSound:       renderer.activeTab = RightTab::Sound; break;
            case UiActionId::ViewFull:       renderer.viewMode = 0; break;
            case UiActionId::ViewZoom:       renderer.viewMode = 1; break;
            case UiActionId::ModeFreeRev:
                ctrl.simMode = SimMode::FreeRev; ctrl.gear = 0; break;
            case UiActionId::ModeRoad:
                ctrl.simMode = SimMode::RoadManual;
                // Start safely in Neutral when entering Drive mode so user can press Clutch + select 1st (or press 1)!
                if (ctrl.gear == 0 && !ctrl.manualClutchRequired) ctrl.gear = 1;
                break;
            case UiActionId::ModeAutoDrive:
                ctrl.simMode = SimMode::AutoDrive;
                ctrl.throttle = 0.0; ctrl.brake = 0.0; ctrl.clutch = 0.0;
                throttleOwnedBySlider = false; brakeOwnedBySlider = false; clutchOwnedBySlider = false;
                ctrl.triggerAutoDrive = true;
                break;
            case UiActionId::StartAutoDrive:
                ctrl.simMode = SimMode::AutoDrive;
                ctrl.throttle = 0.0; ctrl.brake = 0.0; ctrl.clutch = 0.0;
                throttleOwnedBySlider = false; brakeOwnedBySlider = false; clutchOwnedBySlider = false;
                ctrl.triggerAutoDrive = true;
                break;
            case UiActionId::StopAutoDrive:
                ctrl.stopAutoDrive = true;
                break;
            case UiActionId::ModeDynoHold:
                ctrl.simMode = SimMode::DynoHold; ctrl.gear = 0; break;
            case UiActionId::StartDynoPull:
                if (host.getLatestTelemetry().health.locked()) break;
                renderer.activeTab = RightTab::Dyno;
                ctrl.simMode = SimMode::DynoSweep;
                ctrl.triggerDynoSweep = true;
                break;
            case UiActionId::ClearDyno:
                ctrl.clearDynoCurve = true; break;
            case UiActionId::PseAuto:  ctrl.exhMode = ExhaustValveMode::AutoDME; break;
            case UiActionId::PseOpen:  ctrl.exhMode = ExhaustValveMode::ForceOpen; break;
            case UiActionId::PseClose: ctrl.exhMode = ExhaustValveMode::ForceClose; break;
            case UiActionId::BoostStock: ctrl.highBoostMode = false; break;
            case UiActionId::BoostHigh:  ctrl.highBoostMode = true; break;
            case UiActionId::CycleExhaustOrBoost:
                if (ctrl.engineId == EngineId::ToyotaSupra_2JZ || ctrl.engineId == EngineId::DodgeHellcat_62V8) {
                    ctrl.highBoostMode = !ctrl.highBoostMode;
                } else {
                    ctrl.exhMode = static_cast<ExhaustValveMode>((static_cast<int>(ctrl.exhMode) + 1) % 3);
                }
                break;
            case UiActionId::MicExhaust:   ctrl.micPos = MicPosition::RearExhaust; break;
            case UiActionId::MicCockpit:   ctrl.micPos = MicPosition::DriverCockpit; break;
            case UiActionId::MicEngineBay: ctrl.micPos = MicPosition::EngineBayITB; break;
            case UiActionId::MicDynoCell:  ctrl.micPos = MicPosition::DynoCell; break;
            case UiActionId::ToggleIgnition: ctrl.ignitionOn = !ctrl.ignitionOn; break;
            case UiActionId::HoldStarter: holdingStarterBtn = true; break;
            case UiActionId::ToggleFinalDrive: ctrl.shortFinalDrive = !ctrl.shortFinalDrive; break;
            case UiActionId::ToggleClutchMode: ctrl.manualClutchRequired = !ctrl.manualClutchRequired; break;
            case UiActionId::ToggleDamage: ctrl.damageEnabled = !ctrl.damageEnabled; break;
            case UiActionId::ResetEnvironment:
                ctrl.envAltitudeM = 0.0;
                ctrl.envAmbientTempC = 20.0;
                ctrl.envHumidityPct = 50.0;
                ctrl.envRoadGradePct = 0.0;
                break;
            case UiActionId::ToggleRecord: toggleRecording(); break;
            case UiActionId::ToggleFullscreen: toggleFullscreen(); break;
            case UiActionId::GearDown:
                ctrl.simMode = SimMode::RoadManual;
                tryShiftGear(ctrl.gear - 1);
                break;
            case UiActionId::GearUp:
                ctrl.simMode = SimMode::RoadManual;
                tryShiftGear(ctrl.gear + 1);
                break;
            case UiActionId::ResetEngine:
                clearHeldInputs();
                ctrl.gear=ctrl.grindGear=0;
                ctrl.triggerShiftGrind=ctrl.triggerShiftClick=false;
                ctrl.throttle = 0.0; ctrl.brake = 0.0; ctrl.clutch = 0.0;
                throttleOwnedBySlider = false; brakeOwnedBySlider = false; clutchOwnedBySlider = false;
                ctrl.ignitionOn = true;
                host.requestReset(true);
                break;
            default: break;
        }
    }

    void updateSliderFromMouse(float mx) {
        if (activeSlider == UiSliderId::None) return;
        for (const auto& s : renderer.sliders) {
            if (s.id == activeSlider) {
                float t = std::clamp((mx - s.rect.x) / std::max(s.rect.w, 1.0f), 0.0f, 1.0f);
                const auto& cfg = getCfg();
                double effRed = (ctrl.highBoostMode && cfg.redlineRpmHigh > 0.0) ? cfg.redlineRpmHigh : cfg.redlineRpm;
                switch (activeSlider) {
                    case UiSliderId::Clutch:
                        if (ctrl.simMode != SimMode::AutoDrive) { ctrl.clutch = t; clutchOwnedBySlider = (t > 0.01f); }
                        break;
                    case UiSliderId::Throttle:
                        if (ctrl.simMode != SimMode::AutoDrive) { ctrl.throttle = t; throttleOwnedBySlider = (t > 0.01f); }
                        break;
                    case UiSliderId::Brake:
                        if (ctrl.simMode != SimMode::AutoDrive) { ctrl.brake = t; brakeOwnedBySlider = (t > 0.01f); }
                        break;
                    case UiSliderId::Volume:      ctrl.masterGain = t; break;
                    case UiSliderId::DynoRpm:     ctrl.dynoHoldRpm = 1200.0 + t * (effRed - 1200.0); break;
                    case UiSliderId::EnvAltitude: ctrl.envAltitudeM = std::round(t * 4000.0 / 50.0) * 50.0; break;
                    case UiSliderId::EnvTemp:     ctrl.envAmbientTempC = std::round(-10.0 + t * 55.0); break;
                    case UiSliderId::EnvHumidity: ctrl.envHumidityPct = std::round(10.0 + t * 85.0); break;
                    case UiSliderId::EnvGrade:    ctrl.envRoadGradePct = std::round((-10.0 + t * 22.0) * 2.0) * 0.5; break;
                    default: break;
                }
                break;
            }
        }
    }
};

static AppState* gApp = nullptr;

static LRESULT CALLBACK WndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    if (!gApp) return DefWindowProcW(hwnd, msg, wp, lp);
    switch (msg) {
        case WM_CLOSE:
        case WM_DESTROY:
            gApp->running = false;
            PostQuitMessage(0);
            return 0;

        case WM_GETMINMAXINFO: {
            auto* mmi = reinterpret_cast<MINMAXINFO*>(lp);
            RECT minRc{ 0, 0, 1024, 640 };
            DWORD style = static_cast<DWORD>(GetWindowLongW(hwnd, GWL_STYLE));
            if (style == 0) style = WS_OVERLAPPEDWINDOW;
            AdjustWindowRect(&minRc, style, FALSE);
            mmi->ptMinTrackSize.x = minRc.right - minRc.left;
            mmi->ptMinTrackSize.y = minRc.bottom - minRc.top;
            return 0;
        }

        case WM_SIZE:
            if (wp != SIZE_MINIMIZED) gApp->renderer.resize(LOWORD(lp), HIWORD(lp));
            return 0;

        case WM_CAPTURECHANGED:
            gApp->mouseDown = false;
            gApp->holdingStarterBtn = false;
            gApp->activeSlider = UiSliderId::None;
            return 0;

        case WM_LBUTTONDOWN: {
            float mx = static_cast<float>(GET_X_LPARAM(lp));
            float my = static_cast<float>(GET_Y_LPARAM(lp));
            gApp->mouseDown = true;
            SetCapture(hwnd);
            for (const auto& s : gApp->renderer.sliders) {
                if (s.rect.contains(mx, my)) {
                    gApp->activeSlider = s.id;
                    gApp->updateSliderFromMouse(mx);
                    return 0;
                }
            }
            for (const auto& b : gApp->renderer.buttons) {
                if (b.rect.contains(mx, my)) {
                    gApp->handleUiAction(b.id);
                    return 0;
                }
            }
            return 0;
        }

        case WM_MOUSEMOVE:
            if (gApp->mouseDown && gApp->activeSlider != UiSliderId::None) {
                gApp->updateSliderFromMouse(static_cast<float>(GET_X_LPARAM(lp)));
            }
            return 0;

        case WM_LBUTTONUP:
            gApp->mouseDown = false;
            gApp->holdingStarterBtn = false;
            gApp->activeSlider = UiSliderId::None;
            ReleaseCapture();
            return 0;

        case WM_SYSKEYDOWN: {
            bool repeat = (lp & (1 << 30)) != 0;
            bool altDown = (lp & (1 << 29)) != 0;
            if (!repeat && altDown && wp == VK_RETURN) {
                gApp->toggleFullscreen();
                return 0;
            }
            return DefWindowProcW(hwnd, msg, wp, lp);
        }

        case WM_KEYDOWN: {
            bool repeat = (lp & (1 << 30)) != 0;
            switch (wp) {
                case VK_ESCAPE:
                    if (gApp->isFullscreen) gApp->toggleFullscreen();
                    else { gApp->running = false; PostQuitMessage(0); }
                    break;
                case VK_F11: if (!repeat) gApp->toggleFullscreen(); break;
                case 'W': case VK_UP: case VK_SPACE: gApp->keyThrottle = true; break;
                case 'S': case VK_DOWN: gApp->keyBrake = true; break;
                case 'C': case VK_SHIFT: gApp->keyClutch = true; break;
                case 'I': gApp->keyStarter = true; break;
                default: break;
            }
            if (!repeat) {
                switch (wp) {
                    case VK_F1: gApp->handleUiAction(UiActionId::SelectGT3); break;
                    case VK_F2: gApp->handleUiAction(UiActionId::SelectSupra); break;
                    case VK_F3: gApp->handleUiAction(UiActionId::SelectHayabusa); break;
                    case VK_F4: gApp->handleUiAction(UiActionId::SelectSwift); break;
                    case VK_F5: gApp->handleUiAction(UiActionId::SelectRE650); break;
                    case VK_F6: gApp->handleUiAction(UiActionId::SelectSplendor); break;
                    case VK_F7: gApp->handleUiAction(UiActionId::SelectHellcat); break;
                    case 'E': gApp->handleUiAction(UiActionId::GearUp); break;
                    case 'Q': gApp->handleUiAction(UiActionId::GearDown); break;
                    case 'N': case '0': gApp->tryShiftGear(0); break;
                    case '1': case '2': case '3': case '4': case '5': case '6': {
                        gApp->ctrl.simMode = SimMode::RoadManual;
                        gApp->tryShiftGear(static_cast<int>(wp - '0'));
                        break;
                    }
                    case 'V': gApp->renderer.viewMode = 1 - gApp->renderer.viewMode; break;
                    case 'X': gApp->handleUiAction(UiActionId::CycleExhaustOrBoost); break;
                    case 'M': {
                        int m = (static_cast<int>(gApp->ctrl.micPos) + 1) % 4;
                        gApp->ctrl.micPos = static_cast<MicPosition>(m);
                        break;
                    }
                    case 'A': gApp->handleUiAction(UiActionId::ModeAutoDrive); break;
                    case VK_TAB: {
                        if (gApp->ctrl.simMode == SimMode::FreeRev) gApp->handleUiAction(UiActionId::ModeRoad);
                        else if (gApp->ctrl.simMode == SimMode::RoadManual) gApp->handleUiAction(UiActionId::ModeAutoDrive);
                        else if (gApp->ctrl.simMode == SimMode::AutoDrive) gApp->handleUiAction(UiActionId::ModeDynoHold);
                        else gApp->handleUiAction(UiActionId::ModeFreeRev);
                        break;
                    }
                    case VK_RETURN: {
                        if (gApp->ctrl.simMode == SimMode::AutoDrive) {
                            const auto& s = gApp->host.getLatestTelemetry();
                            gApp->handleUiAction(s.autoDriveRunning ? UiActionId::StopAutoDrive : UiActionId::StartAutoDrive);
                        } else {
                            gApp->handleUiAction(UiActionId::StartDynoPull);
                        }
                        break;
                    }
                    case 'D': gApp->ctrl.damageEnabled = !gApp->ctrl.damageEnabled; break;
                    case 'G': gApp->ctrl.shortFinalDrive = !gApp->ctrl.shortFinalDrive; break;
                    case 'K': gApp->ctrl.ignitionOn = !gApp->ctrl.ignitionOn; break;
                    case 'R': gApp->toggleRecording(); break;
                    case VK_BACK: gApp->handleUiAction(UiActionId::ResetEngine); break;
                    default: break;
                }
            }
            return 0;
        }

        case WM_KILLFOCUS:
            gApp->clearHeldInputs();
            return 0;

        case WM_ACTIVATE:
            if (LOWORD(wp) == WA_INACTIVE) gApp->clearHeldInputs();
            return 0;

        case WM_KEYUP:
            switch (wp) {
                case 'W': case VK_UP: case VK_SPACE: gApp->keyThrottle = false; break;
                case 'S': case VK_DOWN: gApp->keyBrake = false; break;
                case 'C': case VK_SHIFT: gApp->keyClutch = false; break;
                case 'I': gApp->keyStarter = false; break;
                default: break;
            }
            return 0;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

int main(int argc, char** argv) {
    SetProcessDPIAware();

    std::string verifyDir;
    std::string showcaseDir;
    int reqWinW = 0, reqWinH = 0;
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::strcmp(argv[i], "--verify-capture") == 0) verifyDir = argv[i + 1];
        else if (std::strcmp(argv[i], "--capture-showcase") == 0) showcaseDir = argv[i + 1];
        else if (std::strcmp(argv[i], "--size") == 0) std::sscanf(argv[i + 1], "%dx%d", &reqWinW, &reqWinH);
    }

    auto topo = detectCpuTopology();
    pinCurrentThreadToPCore(topo, 1, false);

    int screenW = GetSystemMetrics(SM_CXSCREEN);
    int screenH = GetSystemMetrics(SM_CYSCREEN);
    int winW = (reqWinW >= 1024) ? reqWinW : std::min(1760, screenW - 80);
    int winH = (reqWinH >= 640)  ? reqWinH : std::min(1040, screenH - 80);
    int winX = std::max(20, (screenW - winW) / 2);
    int winY = std::max(20, (screenH - winH) / 2);

    WNDCLASSEXW wc{};
    wc.cbSize = sizeof(wc);
    wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = WndProc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.hCursor = LoadCursorW(nullptr, reinterpret_cast<LPCWSTR>(IDC_ARROW));
    wc.lpszClassName = L"GT3PhysicsSimWndClass";
    RegisterClassExW(&wc);

    RECT rc{ 0, 0, winW, winH };
    DWORD style = WS_OVERLAPPEDWINDOW | WS_VISIBLE;
    AdjustWindowRect(&rc, style, FALSE);

    HWND hwnd = CreateWindowExW(
        0, wc.lpszClassName,
        L"1:1 Physics & Acoustic Engine Simulator — GT3 | Supra | Hayabusa | Swift | RE 650 | Splendor | Hellcat V8",
        style, winX, winY, rc.right - rc.left, rc.bottom - rc.top,
        nullptr, nullptr, wc.hInstance, nullptr
    );
    if (!hwnd) return 1;

    auto owner = std::make_unique<AppState>();
    AppState& app = *owner;
    app.hwnd = hwnd;
    gApp = &app;
    app.ctrl.engineId = EngineId::PorscheGT3_992;
    app.ctrl.simMode = SimMode::FreeRev;
    app.ctrl.exhMode = ExhaustValveMode::ForceOpen;
    app.ctrl.micPos = MicPosition::RearExhaust;
    app.ctrl.masterGain = 0.85f;
    app.ctrl.envFromControls = true;

    if (!app.renderer.init(hwnd, winW, winH)) return 1;

    app.host.setControls(app.ctrl);
    app.host.start(topo);

    printf("===========================================================================\n");
    printf("  1:1 Multi-Engine Physics & Acoustic Simulator Ready (7 Engines)\n");
    printf("  Global  : Porsche GT3 | Supra 2JZ | Hayabusa 1340 | Dodge Hellcat 6.2L V8\n");
    printf("  India   : Maruti Swift K12N | Royal Enfield 650 | Hero Splendor Plus 97.2cc\n");
    printf("  Hardware: %d Logical CPUs (%d P-Cores) | %s (D3D11 + 4x MSAA)\n",
           topo.totalLogical, topo.pCoreCount, app.renderer.gpuAdapterName.c_str());
    printf("===========================================================================\n");

    auto prevTime = std::chrono::steady_clock::now();
    auto startTime = prevTime;
    float fpsSmooth = 60.0f;
    int verifyStage = 0;
    int measuredFrames=0;
    double measureStart=0, measureCpu=0;
    bool verified=false, capturesOk=true;

    if (!verifyDir.empty()) {
        std::filesystem::create_directories(verifyDir);
        // Stage 0: Maruti Swift K12N (Eco DBW 18ms + slow 7.2/s slew) idling, then stomp pedal -> capture mid-lag!
        app.ctrl.engineId = EngineId::MarutiSwift_K12N;
        app.ctrl.highBoostMode = false;
        app.ctrl.simMode = SimMode::FreeRev;
        app.ctrl.throttle = 0.0;
        app.throttleOwnedBySlider = true;
        app.renderer.activeTab = RightTab::Overview;
        app.renderer.viewMode = 0;
    }

    MSG msg{};
    while (app.running) {
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) app.running = false;
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
        if (!app.running) break;

        auto now = std::chrono::steady_clock::now();
        float dt = std::clamp(std::chrono::duration<float>(now - prevTime).count(), 0.001f, 0.05f);
        prevTime = now;
        fpsSmooth += 0.10f * ((1.0f / dt) - fpsSmooth);

        const auto& cfgNow = app.getCfg();
        if (app.activeSlider != UiSliderId::Throttle) {
            if (app.keyThrottle) {
                app.throttleOwnedBySlider = false;
                // Crisp brisk foot-stomp / wrist-snap pedal stroke (no dead slow-start; real DBW/butterfly/plenum physics handles lag!):
                //   - Immediate 1.15x tip-in off 0%, tapering smoothly to 0.85x into the floor stop (mean 1.00x = exact pedalTravelOpenSec)
                double p = std::clamp(app.ctrl.throttle, 0.0, 1.0);
                double speedFactor = 1.15 - 0.30 * p;
                app.ctrl.throttle = std::min(1.0, p + (dt / std::max(cfgNow.pedalTravelOpenSec, 0.04)) * speedFactor);
            } else if (!app.throttleOwnedBySlider) {
                // Crisp pre-loaded return-spring pedal snapback
                double p = std::clamp(app.ctrl.throttle, 0.0, 1.0);
                double closeFactor = 1.00 + 0.35 * p;
                app.ctrl.throttle = std::max(0.0, p - (dt / std::max(cfgNow.pedalTravelCloseSec, 0.04)) * closeFactor);
            }
        }
        if (app.activeSlider != UiSliderId::Brake) {
            if (app.keyBrake) {
                app.brakeOwnedBySlider = false;
                app.ctrl.brake = std::min(1.0, app.ctrl.brake + dt * 6.0);
            } else if (!app.brakeOwnedBySlider) {
                app.ctrl.brake = std::max(0.0, app.ctrl.brake - dt * 8.0);
            }
        }
        if (app.activeSlider != UiSliderId::Clutch) {
            if (app.keyClutch) {
                app.clutchOwnedBySlider = false;
                app.ctrl.clutch = std::min(1.0, app.ctrl.clutch + dt * 9.5);
            } else if (!app.clutchOwnedBySlider) {
                // Smooth progressive bite release (~220ms) so keyboard clutch launches feel natural & controllable!
                app.ctrl.clutch = std::max(0.0, app.ctrl.clutch - dt * 4.5);
            }
        }
        app.ctrl.starterHeld = app.keyStarter || app.holdingStarterBtn;

        app.host.setControls(app.ctrl);
        app.ctrl.triggerDynoSweep = false;
        app.ctrl.clearDynoCurve = false;
        app.ctrl.triggerAutoDrive = false;
        app.ctrl.stopAutoDrive = false;
        app.ctrl.triggerShiftGrind = false;
        app.ctrl.triggerShiftClick = false;

        if (app.isRecording) {
            app.host.drainRecordingToStream(app.recFile);
            if (!app.host.recording.load() || !app.recFile) app.toggleRecording();
        }

        const auto& snap = app.host.getLatestTelemetry();
        // Sync UI commanded gear when physics pops out or strips a gear so HUD N and ctrl.gear ALWAYS agree!
        if (snap.gearDropSeq != app.lastSeenGearDropSeq) {
            app.lastSeenGearDropSeq = snap.gearDropSeq;
            app.ctrl.gear = snap.gear;
        }

        app.renderer.renderFrame(
            snap, app.host.scopeRing, app.ctrl, dt, fpsSmooth,
            app.isRecording, app.isFullscreen, app.host.deviceSampleRate.load(), app.host.audioReady.load() ? app.host.bufferFrames.load() : 0
        );

        // Optional UI/Cutaway Showcase Capture (--capture-showcase DIR --size 1280x720)
        if (!showcaseDir.empty()) {
            static int scStage = 0;
            double t = std::chrono::duration<double>(now - startTime).count();
            if (scStage == 0) {
                std::filesystem::create_directories(showcaseDir);
                app.ctrl.engineId = EngineId::PorscheGT3_992;
                app.ctrl.simMode = SimMode::FreeRev;
                app.renderer.activeTab = RightTab::Overview;
                app.renderer.viewMode = 0;
                scStage = 1;
            } else if (scStage == 1 && t > 1.0) {
                app.renderer.captureBackbufferBMP((showcaseDir + "/ui_1280x720_overview.bmp").c_str());
                // Switch to SOUND tab showing new Environment sliders on Hellcat Redeye
                app.ctrl.engineId = EngineId::DodgeHellcat_62V8;
                app.ctrl.highBoostMode = true;
                app.ctrl.envAltitudeM = 1600.0;
                app.ctrl.envAmbientTempC = 32.0;
                app.ctrl.envHumidityPct = 65.0;
                app.ctrl.envRoadGradePct = 4.5;
                app.renderer.activeTab = RightTab::Sound;
                scStage = 2;
            } else if (scStage == 2 && t > 2.2) {
                app.renderer.captureBackbufferBMP((showcaseDir + "/ui_sound_env_redeye.bmp").c_str());
                // Launch GT3 through 1st -> 2nd -> 3rd then money-shift 3 -> 1 to showcase fractured conrod cutaway!
                app.ctrl.envAltitudeM = 0.0; app.ctrl.envAmbientTempC = 20.0;
                app.ctrl.envHumidityPct = 50.0; app.ctrl.envRoadGradePct = 0.0;
                app.ctrl.engineId = EngineId::PorscheGT3_992;
                app.ctrl.highBoostMode = false;
                app.ctrl.simMode = SimMode::RoadManual;
                app.ctrl.manualClutchRequired = false;
                app.ctrl.gear = 1;
                app.ctrl.clutch = 0.55;
                app.ctrl.throttle = 1.0;
                app.throttleOwnedBySlider = true;
                app.clutchOwnedBySlider = true;
                app.renderer.activeTab = RightTab::Overview;
                app.renderer.viewMode = 0;
                scStage = 3;
            } else if (scStage == 3 && t > 2.65) {
                app.ctrl.clutch = 0.0;
                if (app.ctrl.gear == 1 && snap.vehicleSpeedKmh > 66.0) app.ctrl.gear = 2;
                else if (app.ctrl.gear == 2 && snap.vehicleSpeedKmh > 108.0) app.ctrl.gear = 3;
                else if ((app.ctrl.gear == 3 && snap.vehicleSpeedKmh > 132.0) || t > 11.5) {
                    // Money-shift 3rd -> 1st at >132 km/h -> instant mechanical overrev & fractured conrod!
                    app.ctrl.gear = 1;
                    app.ctrl.throttle = 0.0;
                    scStage = 4;
                }
            } else if (scStage == 4 && (snap.health.locked() || t > 14.5)) {
                app.renderer.captureBackbufferBMP((showcaseDir + "/ui_damaged_rod_cutaway.bmp").c_str());
                app.running = false;
            }
        }

        // Automated Visual Verification Capture Sequence (Dual-Layer Pedal vs Physical Butterfly Plate!)
        if (!verifyDir.empty()) {
            double t = std::chrono::duration<double>(now - startTime).count();
            if ((t>1. && verifyStage<4) || (t>5.4 && verifyStage>=4)) {
                if (!measuredFrames) measureStart=t;
                ++measuredFrames;
                measureCpu+=snap.physicsCpuLoadPct;
            }
            if (verifyStage == 0 && t > 1.15) {
                // Sudden 0 -> 100% pedal stomp on Swift K12N Eco DBW
                app.ctrl.throttle = 1.0;
                app.toggleRecording(verifyDir);
                verifyStage = 1;
            } else if (verifyStage == 1 && ((snap.throttleCmd > 0.90 && snap.throttleActual >= 0.32 && snap.throttleActual <= 0.74) || t > 1.75)) {
                std::string p = verifyDir + "/throttle_swift_lag.bmp";
                capturesOk &= app.renderer.captureBackbufferBMP(p.c_str());
                printf("[VERIFY 1/3] Swift K12N Mid-Opening DBW Lag: PED=%.0f%% PLT=%.0f%% RPM=%.0f FPS=%.1f\n",
                       snap.throttleCmd * 100.0, snap.throttleActual * 100.0, snap.rpm, fpsSmooth);
                verifyStage = 2;
                // Stage 2: Hellcat 6.2L V8 @ 55% partial pedal (shows OEM progressive p^1.40 pedal-to-plate map!)
                app.ctrl.engineId = EngineId::DodgeHellcat_62V8;
                app.ctrl.simMode = SimMode::DynoHold;
                app.ctrl.dynoHoldRpm = 4200.0;
                app.ctrl.throttle = 0.55;
            } else if (verifyStage == 2 && t > 3.2) {
                std::string p = verifyDir + "/throttle_hellcat_prog.bmp";
                capturesOk &= app.renderer.captureBackbufferBMP(p.c_str());
                printf("[VERIFY 2/3] Hellcat 6.2L Partial Pedal Progression: PED=%.0f%% PLT=%.0f%% RPM=%.0f Boost=%.2fb FPS=%.1f\n",
                       snap.throttleCmd * 100.0, snap.throttleActual * 100.0, snap.rpm, snap.turboBoostBar, fpsSmooth);
                verifyStage = 3;
                // Stage 3: Supra 2JZ (Mechanical Cable) @ 100% WOT settled!
                app.ctrl.engineId = EngineId::ToyotaSupra_2JZ;
                app.ctrl.simMode = SimMode::DynoHold;
                app.ctrl.dynoHoldRpm = 6200.0;
                app.ctrl.throttle = 1.0;
            } else if (verifyStage == 3 && t > 5.0) {
                std::string p = verifyDir + "/throttle_supra_cable.bmp";
                capturesOk &= app.renderer.captureBackbufferBMP(p.c_str());
                printf("[VERIFY 3/3] Supra 2JZ Mechanical Cable WOT: PED=%.0f%% PLT=%.0f%% RPM=%.0f Boost=%.2fb FPS=%.1f\n",
                       snap.throttleCmd * 100.0, snap.throttleActual * 100.0, snap.rpm, snap.turboBoostBar, fpsSmooth);
                printf("[LIVE] %.1f FPS over %.2f s | mean callback %.1f%% | underruns %llu | %s\n",
                    (measuredFrames-1)/std::max(0.001,t-measureStart),t-measureStart,
                    measureCpu/std::max(1,measuredFrames),(unsigned long long)app.host.underrunCount.load(),
                    app.host.deviceStatus.load());
                if (app.isRecording) app.toggleRecording();
                auto frames=app.host.recordedFrames.load();
                bool wavOk = frames>0 && !app.host.recDroppedFrames.load() &&
                    std::filesystem::file_size(app.recFilePath)==44+4*frames;
                printf("[REC] frames=%llu dropped=%llu sizeOK=%d rate=%u\n",
                    (unsigned long long)frames,(unsigned long long)app.host.recDroppedFrames.load(),
                    int(wavOk),app.host.deviceSampleRate.load());
                capturesOk &= wavOk;
                measureCpu=0;
                measuredFrames=0;
                // Abuse verification exercises the same staged controls as the UI.
                app.ctrl.engineId = EngineId::DodgeHellcat_62V8;
                app.ctrl.simMode = SimMode::RoadManual;
                app.ctrl.gear = 4;
                app.ctrl.clutch=1;
                app.ctrl.brake=1;
                app.clutchOwnedBySlider=app.brakeOwnedBySlider=true;
                verifyStage = 4;
            } else if (verifyStage==4 && t>6.2) {
                app.ctrl.clutch=0.515;
                verifyStage=5;
            } else if (verifyStage==5 && (snap.health.burned || t>14)) {
                std::string p=verifyDir+"/clutch_warning.bmp";
                capturesOk &= app.renderer.captureBackbufferBMP(p.c_str());
                printf("[DAMAGE] %.1f C burned=%d FPS=%.1f CPU=%.1f%% underruns=%llu\n",
                    snap.health.clutchC,int(snap.health.burned),fpsSmooth,snap.physicsCpuLoadPct,
                    (unsigned long long)app.host.underrunCount.load());
                double fps=(measuredFrames-1)/std::max(0.001,t-measureStart);
                printf("[LIVE V8] %.1f FPS over %.2f s | mean callback %.1f%%\n",
                    fps,t-measureStart,measureCpu/std::max(1,measuredFrames));
                verified=capturesOk && snap.health.burned && app.host.audioReady.load() &&
                    !app.host.underrunCount.load() && fps>=60;
                app.running=false;
            }
        }
    }

    app.host.stop();
    if (app.isRecording) app.toggleRecording();
    app.renderer.shutdown();
    gApp = nullptr;
    return !verifyDir.empty() && !verified ? 1 : 0;
}
