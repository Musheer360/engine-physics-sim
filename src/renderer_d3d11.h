#pragma once
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <d3d11.h>
#include <dxgi.h>
#include <d3dcompiler.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include "engine_physics.h"
#include "hardware_rt.h"
#include "procedural_font.h"
#include "mat_modes.h"
#include "engine_visualizer.h"

namespace gt3 {

enum class RightTab : int {
    Overview  = 0, // Clean, beginner-friendly Hero Gauges + Live Sound Preview
    Dyno      = 1, // Spacious Full-Height Live Dyno Graph + Start Pull button
    Cylinders = 2, // Spacious P-V Loop + All-Cylinder P-Theta traces
    Sound     = 3  // Spacious Oscilloscope + Log FFT + Mic & Exhaust/Boost Tuning
};

enum class UiActionId : int {
    None = 0,
    SelectGT3,
    SelectSupra,
    SelectHayabusa,
    SelectSwift,
    SelectRE650,
    SelectSplendor,
    SelectHellcat,
    SelectSVJ,
    TabOverview,
    TabDyno,
    TabCylinders,
    TabSound,
    ViewFull,
    ViewZoom,
    ModeFreeRev,
    ModeRoad,
    ModeAutoDrive,
    ModeDynoHold,
    StartAutoDrive,
    StopAutoDrive,
    StartDynoPull,
    ClearDyno,
    PseAuto,
    PseOpen,
    PseClose,
    CycleExhaustOrBoost,
    BoostStock,
    BoostHigh,
    MicExhaust,
    MicCockpit,
    MicEngineBay,
    MicDynoCell,
    ToggleIgnition,
    HoldStarter,
    ToggleFinalDrive,
    ToggleClutchMode,
    ToggleDamage,
    ResetEnvironment,
    ToggleRecord,
    ToggleFullscreen,
    GearDown,
    GearUp,
    ResetEngine
};

enum class UiSliderId : int {
    None = 0,
    Clutch,
    Throttle,
    Brake,
    Volume,
    DynoRpm,
    EnvAltitude,
    EnvTemp,
    EnvHumidity,
    EnvGrade
};

struct UiButtonHit {
    UiRect rect;
    UiActionId id;
};

struct UiSliderHit {
    UiRect rect;
    UiSliderId id;
};

// ============================================================================
// Clean, Spacious, User-Friendly Direct3D 11 Hardware-Accelerated Renderer
// 100% Procedural (ZERO static images, meshes, or fonts!)
// Supports all 3 engines: Porsche 992 GT3 (Boxer-6), Supra 2JZ-GTE (TT I6),
// and Suzuki Hayabusa Gen 3 (11,000 RPM I4)!
// ============================================================================
class RendererD3D11 {
public:
    friend class EngineVisualizer<RendererD3D11>;
    struct VertexGeom {
        float x, y;
        float u, v;
        float r, g, b, a;
        float mode; // 0=UI, 1=BrushedAl, 2=ForgedTi, 3=CombustionFlame, 4=GlowingHeaderWave
        float aux;
    };

    struct VertexText {
        float x, y;
        float u, v;
        float r, g, b, a;
    };

    struct alignas(16) FrameCB {
        float screenW;
        float screenH;
        float timeSec;
        float pad;
    };

    ID3D11Device*             device = nullptr;
    ID3D11DeviceContext*      ctx = nullptr;
    IDXGISwapChain*           swapChain = nullptr;
    ID3D11RenderTargetView*   rtv = nullptr;
    ID3D11BlendState*         blendState = nullptr;
    ID3D11RasterizerState*    rastState = nullptr;
    ID3D11Buffer*             cbFrame = nullptr;

    ID3D11VertexShader*       vsGeom = nullptr;
    ID3D11PixelShader*        psGeom = nullptr;
    ID3D11InputLayout*        ilGeom = nullptr;
    ID3D11Buffer*             vbGeom = nullptr;
    static constexpr size_t   MAX_GEOM_VERTS = 260000;

    ID3D11VertexShader*       vsText = nullptr;
    ID3D11PixelShader*        psText = nullptr;
    ID3D11InputLayout*        ilText = nullptr;
    ID3D11Buffer*             vbText = nullptr;
    ID3D11Texture2D*          fontTex = nullptr;
    ID3D11ShaderResourceView* fontSrv = nullptr;
    ID3D11SamplerState*       fontSampler = nullptr;
    static constexpr size_t   MAX_TEXT_VERTS = 65536;

    std::vector<VertexGeom>   geomVerts;
    std::vector<VertexText>   textVerts;
    std::vector<UiButtonHit>  buttons;
    std::vector<UiSliderHit>  sliders;

    int width = 1680;
    int height = 1000;
    int viewMode = 0; // 0 = Full Engine, 1 = Cylinder Zoom
    RightTab activeTab = RightTab::Overview;
    std::string gpuAdapterName = "Intel Xe-LPG";
    float animTime = 0.0f;

    float scopeMono[2048]{};
    float fftDb[1024]{};
    float fftSmooth[1024]{};
    EngineConfig cachedCfg{};
    bool cachedCfgValid = false;

    ~RendererD3D11() { shutdown(); }

    bool init(HWND hwnd, int w, int h) {
        width = std::max(w, 960);
        height = std::max(h, 640);

        DXGI_SWAP_CHAIN_DESC scd{};
        scd.BufferCount = 2;
        scd.BufferDesc.Width = static_cast<UINT>(width);
        scd.BufferDesc.Height = static_cast<UINT>(height);
        scd.BufferDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        scd.BufferDesc.RefreshRate.Numerator = 60;
        scd.BufferDesc.RefreshRate.Denominator = 1;
        scd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
        scd.OutputWindow = hwnd;
        scd.SampleDesc.Count = 4;
        scd.SampleDesc.Quality = 0;
        scd.Windowed = TRUE;
        scd.SwapEffect = DXGI_SWAP_EFFECT_DISCARD;

        D3D_FEATURE_LEVEL levels[] = { D3D_FEATURE_LEVEL_11_1, D3D_FEATURE_LEVEL_11_0 };
        D3D_FEATURE_LEVEL createdLevel{};
        HRESULT hr = D3D11CreateDeviceAndSwapChain(
            nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0,
            levels, 2, D3D11_SDK_VERSION, &scd, &swapChain, &device, &createdLevel, &ctx
        );
        if (FAILED(hr)) {
            scd.SampleDesc.Count = 1;
            hr = D3D11CreateDeviceAndSwapChain(
                nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0,
                levels, 2, D3D11_SDK_VERSION, &scd, &swapChain, &device, &createdLevel, &ctx
            );
            if (FAILED(hr)) return false;
        }

        IDXGIDevice* dxgiDev = nullptr;
        if (SUCCEEDED(device->QueryInterface(__uuidof(IDXGIDevice), (void**)&dxgiDev))) {
            IDXGIAdapter* adapter = nullptr;
            if (SUCCEEDED(dxgiDev->GetAdapter(&adapter))) {
                DXGI_ADAPTER_DESC desc{};
                adapter->GetDesc(&desc);
                char nameBuf[128]{};
                WideCharToMultiByte(CP_UTF8, 0, desc.Description, -1, nameBuf, sizeof(nameBuf), nullptr, nullptr);
                gpuAdapterName = nameBuf;
                // Disable DXGI default Alt+Enter exclusive takeover so our smooth borderless fullscreen owns F11 & Alt+Enter!
                IDXGIFactory* factory = nullptr;
                if (SUCCEEDED(adapter->GetParent(__uuidof(IDXGIFactory), (void**)&factory))) {
                    factory->MakeWindowAssociation(hwnd, DXGI_MWA_NO_ALT_ENTER);
                    factory->Release();
                }
                adapter->Release();
            }
            dxgiDev->Release();
        }

        if (!createRenderTarget()) return false;
        if (!createShadersAndStates()) return false;
        if (!createFontAtlasTexture()) return false;

        geomVerts.reserve(65536);
        textVerts.reserve(24576);
        for (int i = 0; i < 1024; ++i) fftSmooth[i] = -95.0f;
        return true;
    }

    void resize(int w, int h) {
        if (!swapChain || w <= 64 || h <= 64) return;
        if (w == width && h == height) return;
        width = w; height = h;
        ctx->OMSetRenderTargets(0, nullptr, nullptr);
        if (rtv) { rtv->Release(); rtv = nullptr; }
        swapChain->ResizeBuffers(0, static_cast<UINT>(w), static_cast<UINT>(h), DXGI_FORMAT_UNKNOWN, 0);
        createRenderTarget();
    }

    void shutdown() {
        auto rel = [](auto*& p) { if (p) { p->Release(); p = nullptr; } };
        rel(fontSampler); rel(fontSrv); rel(fontTex);
        rel(vbText); rel(ilText); rel(psText); rel(vsText);
        rel(vbGeom); rel(ilGeom); rel(psGeom); rel(vsGeom);
        rel(cbFrame); rel(rastState); rel(blendState);
        rel(rtv); rel(swapChain); rel(ctx); rel(device);
    }

    bool captureBackbufferBMP(const char* filepath) {
        if (!swapChain || !device || !ctx) return false;
        ID3D11Texture2D* backBuf = nullptr;
        if (FAILED(swapChain->GetBuffer(0, __uuidof(ID3D11Texture2D), (void**)&backBuf))) return false;
        D3D11_TEXTURE2D_DESC bd{};
        backBuf->GetDesc(&bd);

        ID3D11Texture2D* resolved = backBuf;
        bool needRel = false;
        if (bd.SampleDesc.Count > 1) {
            D3D11_TEXTURE2D_DESC rd = bd;
            rd.SampleDesc.Count = 1; rd.SampleDesc.Quality = 0;
            rd.Usage = D3D11_USAGE_DEFAULT; rd.BindFlags = 0;
            if (FAILED(device->CreateTexture2D(&rd, nullptr, &resolved))) { backBuf->Release(); return false; }
            ctx->ResolveSubresource(resolved, 0, backBuf, 0, bd.Format);
            needRel = true;
        }
        D3D11_TEXTURE2D_DESC sd = bd;
        sd.SampleDesc.Count = 1; sd.SampleDesc.Quality = 0;
        sd.Usage = D3D11_USAGE_STAGING; sd.BindFlags = 0; sd.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        ID3D11Texture2D* staging = nullptr;
        if (FAILED(device->CreateTexture2D(&sd, nullptr, &staging))) {
            if (needRel) resolved->Release(); backBuf->Release(); return false;
        }
        ctx->CopyResource(staging, resolved);

        D3D11_MAPPED_SUBRESOURCE mapped{};
        bool ok = false;
        if (SUCCEEDED(ctx->Map(staging, 0, D3D11_MAP_READ, 0, &mapped))) {
            int W = static_cast<int>(sd.Width), H = static_cast<int>(sd.Height);
            int rowStride = ((W * 3 + 3) / 4) * 4;
            uint32_t imgSize = static_cast<uint32_t>(rowStride * H);
            uint32_t fileSize = 54 + imgSize;
            FILE* fp = std::fopen(filepath, "wb");
            if (fp) {
                uint8_t hdr[54]{};
                hdr[0] = 'B'; hdr[1] = 'M';
                std::memcpy(&hdr[2], &fileSize, 4);
                uint32_t off = 54, bih = 40;
                std::memcpy(&hdr[10], &off, 4); std::memcpy(&hdr[14], &bih, 4);
                std::memcpy(&hdr[18], &W, 4); std::memcpy(&hdr[22], &H, 4);
                uint16_t pl = 1, bpp = 24;
                std::memcpy(&hdr[26], &pl, 2); std::memcpy(&hdr[28], &bpp, 2);
                std::memcpy(&hdr[34], &imgSize, 4);
                std::fwrite(hdr, 1, 54, fp);
                std::vector<uint8_t> row(rowStride, 0);
                for (int y = H - 1; y >= 0; --y) {
                    const uint8_t* src = reinterpret_cast<const uint8_t*>(mapped.pData) + y * mapped.RowPitch;
                    for (int x = 0; x < W; ++x) {
                        row[x * 3 + 0] = src[x * 4 + 2];
                        row[x * 3 + 1] = src[x * 4 + 1];
                        row[x * 3 + 2] = src[x * 4 + 0];
                    }
                    std::fwrite(row.data(), 1, rowStride, fp);
                }
                std::fclose(fp);
                ok = true;
            }
            ctx->Unmap(staging, 0);
        }
        staging->Release();
        if (needRel) resolved->Release();
        backBuf->Release();
        return ok;
    }

    static Color4 engineAccent(EngineId id) noexcept {
        switch (id) {
            case EngineId::ToyotaSupra_2JZ:   return { 1.00f, 0.34f, 0.16f, 1.0f }; // Supra Twin-Turbo Crimson-Orange
            case EngineId::SuzukiHayabusa_G3: return { 0.22f, 0.72f, 1.00f, 1.0f }; // Hayabusa Electric Cobalt
            case EngineId::MarutiSwift_K12N:  return { 0.18f, 0.90f, 0.62f, 1.0f }; // Swift K12N Indian Emerald-Teal
            case EngineId::RoyalEnfield_650:  return { 0.95f, 0.56f, 0.20f, 1.0f }; // Royal Enfield 650 Heritage Copper
            case EngineId::HeroSplendor_100:  return { 0.94f, 0.26f, 0.38f, 1.0f }; // Hero Splendor Iconic Crimson-Red
            case EngineId::DodgeHellcat_62V8:        return { 0.74f, 0.36f, 1.00f, 1.0f }; // Dodge SRT Plum Crazy Violet!
            case EngineId::LamborghiniAventador_SVJ: return { 0.62f, 0.98f, 0.18f, 1.0f }; // Lamborghini Verde Mantis Lime!
            case EngineId::PorscheGT3_992:
            default:                                 return { 0.98f, 0.80f, 0.14f, 1.0f }; // Porsche Racing Yellow
        }
    }

    // ========================================================================
    // Main Frame Render Entry Point (Spacious, Clean, Beginner-Friendly Layout)
    // ========================================================================
    void renderFrame(
        const TelemetrySnapshot& snap,
        const AudioScopeRing<8192>& audioRing,
        const SimControls& ctrl,
        float dtSec,
        float fps,
        bool isRecording,
        bool isFullscreen,
        uint32_t audioSr,
        uint32_t audioBufFrames
    ) {
        animTime += dtSec;
        geomVerts.clear();
        textVerts.clear();
        buttons.clear();
        sliders.clear();

        audioRing.copyLatestMono(scopeMono, 2048);
        computeMagnitudeSpectrumDB(scopeMono, fftDb, 2048);
        for (int i = 0; i < 1024; ++i) {
            float target = std::clamp(fftDb[i], -96.0f, 0.0f);
            fftSmooth[i] += (target > fftSmooth[i] ? 0.55f : 0.16f) * (target - fftSmooth[i]);
        }

        if (!cachedCfgValid || cachedCfg.id != snap.engineId) {
            cachedCfg = makeEngineConfig(snap.engineId);
            cachedCfgValid = true;
        }
        const EngineConfig& cfg = cachedCfg;
        const Color4 accent = engineAccent(snap.engineId);

        const float W = static_cast<float>(width);
        const float H = static_cast<float>(height);
        const float pad = 12.0f;
        const float topH = 58.0f;
        const float botH = std::clamp(H * 0.235f, 210.0f, 245.0f);
        const float midY = topH + pad;
        const float midH = H - topH - botH - pad * 3.0f;
        const float leftW = std::floor((W - pad * 3.0f) * 0.625f);
        const float rightX = pad * 2.0f + leftW;
        const float rightW = W - rightX - pad;

        // 1. Clean Top Engine Selector & Master Controls Bar
        drawTopNavBar({ 0, 0, W, topH }, snap, ctrl, accent, fps, isRecording, isFullscreen, audioSr, audioBufFrames);

        // 2. Left Spacious 1:1 Engine Mechanical + Exhaust/Turbo Visualizer
        drawEngineVisualizer({ pad, midY, leftW, midH }, snap, cfg, accent);

        // 3. Right Spacious Tabbed Telemetry Panel (ONE clean view at a time!)
        drawRightTabbedPanel({ rightX, midY, rightW, midH }, snap, ctrl, cfg, accent);

        // 4. Clean Spacious Bottom Driver Console
        drawBottomDriverConsole({ pad, midY + midH + pad, W - pad * 2.0f, botH }, snap, ctrl, cfg, accent);

        flushD3D11();
    }

private:
    bool createRenderTarget() {
        ID3D11Texture2D* backBuf = nullptr;
        if (FAILED(swapChain->GetBuffer(0, __uuidof(ID3D11Texture2D), (void**)&backBuf))) return false;
        HRESULT hr = device->CreateRenderTargetView(backBuf, nullptr, &rtv);
        backBuf->Release();
        return SUCCEEDED(hr);
    }

    bool createShadersAndStates() {
        static const char* HLSL_GEOM = R"(
cbuffer FrameCB : register(b0) { float screenW; float screenH; float timeSec; float pad; };
struct VSIn { float2 pos:POSITION; float2 uv:TEXCOORD0; float4 col:COLOR0; float mode:TEXCOORD1; float aux:TEXCOORD2; };
struct PSIn { float4 pos:SV_POSITION; float2 uv:TEXCOORD0; float4 col:COLOR0; float mode:TEXCOORD1; float aux:TEXCOORD2; };
PSIn VS_Geom(VSIn i) {
    PSIn o;
    o.pos = float4((i.pos.x / screenW) * 2.0 - 1.0, 1.0 - (i.pos.y / screenH) * 2.0, 0.0, 1.0);
    o.uv = i.uv; o.col = i.col; o.mode = i.mode; o.aux = i.aux;
    return o;
}
float hash21(float2 p) {
    p = frac(p * float2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return frac(p.x * p.y);
}
float vnoise(float2 p) {
    float2 i = floor(p), f = frac(p);
    f = f * f * (3.0 - 2.0 * f);
    float a = hash21(i), b = hash21(i + float2(1, 0));
    float c = hash21(i + float2(0, 1)), d = hash21(i + float2(1, 1));
    return lerp(lerp(a, b, f.x), lerp(c, d, f.x), f.y);
}
float fbm3(float2 p) {
    float v = 0.0;
    v += 0.55 * vnoise(p); p *= 2.05;
    v += 0.30 * vnoise(p + 13.7); p *= 2.03;
    v += 0.15 * vnoise(p + 31.2);
    return v;
}
float3 studioEnv(float3 N) {
    // 3-point automotive studio softbox environment reflection
    float3 Lkey = normalize(float3(-0.35, -0.68, 0.64));
    float3 Lrim = normalize(float3( 0.62,  0.30, 0.72));
    float3 V    = float3(0.0, 0.0, 1.0);
    float3 Hkey = normalize(Lkey + V);
    float3 Hrim = normalize(Lrim + V);
    float diff  = saturate(dot(N, Lkey)) * 0.72 + saturate(dot(N, Lrim)) * 0.25 + 0.18;
    float spec1 = pow(saturate(dot(N, Hkey)), 28.0) * 0.68;
    float spec2 = pow(saturate(dot(N, Hrim)), 14.0) * 0.26;
    float glint = pow(saturate(dot(N, Hkey)), 110.0) * 0.55;
    float3 R    = reflect(-V, N);
    float strip = smoothstep(0.35, 0.85, -R.y) * 0.34;
    return float3(diff, diff, diff) + spec1 * float3(0.95, 0.97, 1.0) + spec2 * float3(0.65, 0.80, 1.0) + glint + strip;
}
float3 blackbodyMetal(float tempK) {
    float t = saturate((tempK - 700.0) / 520.0);
    float3 darkRed  = float3(0.62, 0.03, 0.01);
    float3 brightOr = float3(1.00, 0.36, 0.03);
    float3 yellowHt = float3(1.00, 0.88, 0.42);
    float3 glow = lerp(darkRed, brightOr, saturate(t * 1.65));
    glow = lerp(glow, yellowHt, saturate((t - 0.52) * 2.2));
    return glow * (t * t * 1.85);
}
float4 PS_Geom(PSIn i) : SV_TARGET {
    int m = (int)(i.mode + 0.5);
    if (m == 0) return i.col;

    // Mode 1: Low-Key Architectural CAD Section-Cut Wall (matte slate + ultra-subtle 45-deg drafting hatch!)
    if (m == 1) {
        float h = smoothstep(0.82, 0.96, abs(sin((i.pos.x + i.pos.y) * 0.42)));
        float3 rgb = i.col.rgb * (0.94 + 0.14 * h);
        return float4(saturate(rgb), i.col.a);
    }

    // Mode 2: Refined Satin Matte Metal (ultra-clean low-key 12% tonal depth — zero harsh chrome glare!)
    if (m == 2) {
        float ny = clamp((i.uv.y * 2.0 - 1.0) * 0.85, -0.92, 0.92);
        float nz = sqrt(max(0.16, 1.0 - ny * ny));
        float shade = 0.84 + 0.18 * nz - 0.06 * ny;
        return float4(saturate(i.col.rgb * shade), i.col.a);
    }

    // Mode 3: Low-Key Deep Matte Cylinder Bore + Subtle Concave Depth + Soft Combustion Bounce
    if (m == 3) {
        float ny = clamp((i.uv.y * 2.0 - 1.0) * 0.85, -0.92, 0.92);
        float nz = sqrt(max(0.12, 1.0 - ny * ny));
        float3 base = i.col.rgb * (0.72 + 0.30 * nz);
        float3 bounce = float3(0.96, 0.46, 0.14) * i.aux * (0.14 + 0.24 * nz);
        return float4(saturate(base + bounce), i.col.a);
    }

    // Mode 4: Clean Translucent Volumetric Combustion Pulse & Intake Charge Mist (Ange-inspired, refined!)
    if (m == 4) {
        float tempN = saturate(i.col.r);
        float xb    = saturate(i.col.g);
        float spk   = saturate(i.col.b);
        float mist  = saturate(i.col.a);
        float2 p = float2(i.uv.x * 2.4, i.uv.y * 2.8);
        float turb = fbm3(p + float2(-i.aux * 0.45, i.aux * 0.18));

        // Smooth expansion radius from spark plug at head (0.06, 0.5)
        float2 dSpk = float2((i.uv.x - 0.07) * 1.05, (i.uv.y - 0.5) * 1.15);
        float rSpk = length(dSpk);

        // Clean subtle ice-blue intake charge fill (#77CEE0)
        float3 freshCol = float3(0.18, 0.54, 0.72) * (0.48 + 0.34 * turb + 0.42 * mist);

        // Clean warm Ange-orange (#F4802A) -> soft cream-gold (#FFE89E) combustion expansion!
        float flameMask = saturate((xb * 1.38 + 0.14) - rSpk * 0.48 + (turb - 0.5) * 0.28);
        float core = saturate(tempN * 1.15 + (turb - 0.5) * 0.22);
        float3 angeOrange = float3(0.96, 0.46, 0.14);
        float3 warmGold   = float3(0.99, 0.78, 0.30);
        float3 brightCore = float3(1.00, 0.94, 0.74);
        float3 flame = lerp(angeOrange, warmGold, saturate(core * 1.4));
        flame = lerp(flame, brightCore, saturate((core - 0.62) * 2.4));

        float burnMix = saturate(flameMask * (xb * 1.25 + tempN * 0.40));
        float3 gasCol = lerp(freshCol, flame, burnMix);
        // Clean electric-white ignition flash right at electrode
        float sparkKern = exp(-rSpk * rSpk * 24.0) * spk;
        gasCol = lerp(gasCol, float3(0.95, 0.99, 1.0), saturate(sparkKern * 1.4));
        // Clean crisp dark fade along cylinder walls for silhouette legibility
        float wallEdge = smoothstep(0.0, 0.08, min(i.uv.y, 1.0 - i.uv.y));
        float alpha = lerp(0.42 + 0.30 * mist, 0.86, burnMix) * (0.65 + 0.35 * wallEdge);
        return float4(saturate(gasCol), saturate(alpha + sparkKern * 0.4));
    }

    // Mode 5: Clean Low-Key Silhouette Cutaway Pipe + Live Acoustic Wave Core + Subtle Ember Glow!
    if (m == 5) {
        float edgeDist = abs(i.uv.y * 2.0 - 1.0); // 0 center .. 1 outer wall
        float wallMask = smoothstep(0.64, 0.76, edgeDist);
        float3 thermal = blackbodyMetal(i.aux) * 0.58;
        float3 pipeWall = float3(0.24, 0.28, 0.34) + thermal;
        float3 waveCore = i.col.rgb * (0.82 + 0.18 * (1.0 - edgeDist)) + thermal * 0.45;
        float3 rgb = lerp(waveCore, pipeWall, wallMask);
        return float4(saturate(rgb), i.col.a);
    }

    // Mode 6: Ultra-Clean Low-Key Silhouette Two-Stage Logarithmic Snail Turbocharger + Swept Impeller!
    // uv in [-1, 1], col.r = hotGlow [0..1], col.g = speedBlur [0..1], aux = shaftAngleRad
    if (m == 6) {
        float2 p = i.uv;
        float rad = length(p);
        float ang = atan2(p.y, p.x);
        float hotGlow = saturate(i.col.r);
        float blur    = saturate(i.col.g);

        float angWrap = frac((ang + 1.5707963) / 6.2831853);
        float rOuter = 0.62 + 0.22 * angWrap;
        float rInner = 0.46;

        // Offset glowing ember-orange exhaust turbine scroll silhouette peeking behind-right!
        float2 pHot = p - float2(0.15, 0.11);
        float radHot = length(pHot);
        float rHotOuter = 0.76;

        if (rad > rOuter) {
            if (radHot > rHotOuter) discard;
            float edgeAA = smoothstep(rHotOuter, rHotOuter - 0.025, radHot);
            // Crisp #0E1012 knockout gap between front compressor snail and back exhaust turbine!
            float gapKO = smoothstep(rOuter, rOuter + 0.045, rad);
            float3 hotMatte = lerp(float3(0.28, 0.24, 0.24), float3(0.96, 0.36, 0.12), hotGlow * 0.88);
            float3 col = lerp(float3(0.055, 0.063, 0.071), hotMatte, gapKO);
            return float4(saturate(col), edgeAA);
        }

        // Front Matte Slate-Silver Logarithmic Compressor Snail Silhouette
        if (rad > rInner) {
            float edgeAA = smoothstep(rOuter, rOuter - 0.025, rad);
            float tTube = (rad - rInner) / max(rOuter - rInner, 0.01);
            // Subtle architectural matte shading across snail volute (no glare!)
            float3 snailCol = float3(0.56, 0.61, 0.68) * (0.86 + 0.18 * sin(tTube * 3.14159));
            // Crisp dark knockout ring along inner shroud lip
            if (tTube < 0.10) snailCol = float3(0.055, 0.063, 0.071);
            // Clean architectural fastener dots on scroll perimeter
            float boltAng = frac(angWrap * 8.0) - 0.5;
            float boltDist = length(float2(boltAng * 0.36, tTube - 0.78));
            if (boltDist < 0.065) snailCol = float3(0.055, 0.063, 0.071);
            return float4(saturate(snailCol), edgeAA);
        }

        // Inner Deep Charcoal Shroud Cavity (#0E1012) + Crisp Swept 10-Blade Impeller Silhouette!
        float rNorm = rad / rInner;
        float3 bgCavity = float3(0.055, 0.063, 0.071) + float3(0.95, 0.34, 0.08) * (hotGlow * 0.22 * (1.0 - rNorm * 0.5));

        // Center crisp matte billet nose cone + dark hex center cutout
        if (rNorm < 0.25) {
            float3 nut = (rNorm < 0.11) ? float3(0.055, 0.063, 0.071) : float3(0.92, 0.94, 0.97);
            return float4(nut, 1.0);
        }

        float sweptAng = ang - i.aux - rNorm * 0.85;
        float bladePhase = frac(sweptAng * (10.0 / 6.2831853));
        float sharpBlade = smoothstep(0.10, 0.20, bladePhase) * smoothstep(0.52, 0.34, bladePhase);
        float bladeMask = lerp(sharpBlade, 0.42 + 0.24 * sharpBlade, blur * 0.72);
        float3 bladeCol = float3(0.84, 0.90, 0.96) * (0.82 + 0.18 * rNorm);
        float3 rgb = lerp(bgCavity, bladeCol, bladeMask);
        return float4(saturate(rgb), 1.0);
    }

    // Mode 7: Clean Soft Radial Glow (Spark flash, subtle combustion & BOV halo)
    if (m == 7) {
        float2 d = i.uv * 2.0 - 1.0;
        float r2 = dot(d, d);
        float glow = exp(-r2 * 4.8) * smoothstep(1.0, 0.25, sqrt(r2));
        return float4(i.col.rgb, i.col.a * glow);
    }

    // Mode 8: Minimalist Architectural Intercooler / Coolant Passage Fin Grid
    if (m == 8) {
        float fins = 0.76 + 0.24 * sin(i.pos.x * 1.25);
        return float4(saturate(i.col.rgb * fins), i.col.a);
    }

    // Mode 9: Low-Key Subtle Carbon Weave (matte dark charcoal twill for plenums & SRAD airbox!)
    if (m == 9) {
        float2 cell = floor(i.pos.xy * 0.34);
        float diag  = frac((cell.x + cell.y) * 0.25);
        float isH   = step(diag, 0.49);
        float3 rgb  = i.col.rgb * lerp(0.88, 1.14, isH);
        return float4(saturate(rgb), i.col.a);
    }

    // Mode 10: Clean Seamless Matte Forged Silhouette (zero facet seams!)
    if (m == 10) {
        float2 p = i.uv * 2.0 - 1.0;
        float rad = length(p);
        float rim = smoothstep(0.88, 0.96, rad);
        float3 rgb = lerp(i.col.rgb, i.col.rgb * 1.18, rim);
        return float4(saturate(rgb), i.col.a);
    }
    return i.col;
}
)";
        static const char* HLSL_TEXT = R"(
cbuffer FrameCB : register(b0) { float screenW; float screenH; float timeSec; float pad; };
Texture2D<float> fontTex : register(t0);
SamplerState fontSamp : register(s0);
struct VSIn { float2 pos:POSITION; float2 uv:TEXCOORD0; float4 col:COLOR0; };
struct PSIn { float4 pos:SV_POSITION; float2 uv:TEXCOORD0; float4 col:COLOR0; };
PSIn VS_Text(VSIn i) {
    PSIn o;
    o.pos = float4((i.pos.x / screenW) * 2.0 - 1.0, 1.0 - (i.pos.y / screenH) * 2.0, 0.0, 1.0);
    o.uv = i.uv; o.col = i.col;
    return o;
}
float4 PS_Text(PSIn i) : SV_TARGET {
    float mask = fontTex.Sample(fontSamp, i.uv);
    return float4(i.col.rgb, i.col.a * mask);
}
)";
        auto compile = [](const char* src, const char* entry, const char* target, ID3DBlob** blob) -> bool {
            ID3DBlob* err = nullptr;
            HRESULT hr = D3DCompile(src, std::strlen(src), nullptr, nullptr, nullptr,
                                    entry, target, D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, blob, &err);
            if (FAILED(hr)) {
                if (err) { std::fprintf(stderr, "HLSL Error (%s): %s\n", entry, (const char*)err->GetBufferPointer()); err->Release(); }
                return false;
            }
            if (err) err->Release();
            return true;
        };

        ID3DBlob *vsb = nullptr, *psb = nullptr;
        if (!compile(HLSL_GEOM, "VS_Geom", "vs_5_0", &vsb)) return false;
        if (!compile(HLSL_GEOM, "PS_Geom", "ps_5_0", &psb)) { vsb->Release(); return false; }
        device->CreateVertexShader(vsb->GetBufferPointer(), vsb->GetBufferSize(), nullptr, &vsGeom);
        device->CreatePixelShader(psb->GetBufferPointer(), psb->GetBufferSize(), nullptr, &psGeom);
        D3D11_INPUT_ELEMENT_DESC gl[] = {
            { "POSITION", 0, DXGI_FORMAT_R32G32_FLOAT,       0, 0,  D3D11_INPUT_PER_VERTEX_DATA, 0 },
            { "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,       0, 8,  D3D11_INPUT_PER_VERTEX_DATA, 0 },
            { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 16, D3D11_INPUT_PER_VERTEX_DATA, 0 },
            { "TEXCOORD", 1, DXGI_FORMAT_R32_FLOAT,          0, 32, D3D11_INPUT_PER_VERTEX_DATA, 0 },
            { "TEXCOORD", 2, DXGI_FORMAT_R32_FLOAT,          0, 36, D3D11_INPUT_PER_VERTEX_DATA, 0 }
        };
        device->CreateInputLayout(gl, 5, vsb->GetBufferPointer(), vsb->GetBufferSize(), &ilGeom);
        vsb->Release(); psb->Release();

        if (!compile(HLSL_TEXT, "VS_Text", "vs_5_0", &vsb)) return false;
        if (!compile(HLSL_TEXT, "PS_Text", "ps_5_0", &psb)) { vsb->Release(); return false; }
        device->CreateVertexShader(vsb->GetBufferPointer(), vsb->GetBufferSize(), nullptr, &vsText);
        device->CreatePixelShader(psb->GetBufferPointer(), psb->GetBufferSize(), nullptr, &psText);
        D3D11_INPUT_ELEMENT_DESC tl[] = {
            { "POSITION", 0, DXGI_FORMAT_R32G32_FLOAT,       0, 0,  D3D11_INPUT_PER_VERTEX_DATA, 0 },
            { "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,       0, 8,  D3D11_INPUT_PER_VERTEX_DATA, 0 },
            { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 16, D3D11_INPUT_PER_VERTEX_DATA, 0 }
        };
        device->CreateInputLayout(tl, 3, vsb->GetBufferPointer(), vsb->GetBufferSize(), &ilText);
        vsb->Release(); psb->Release();

        D3D11_BUFFER_DESC cbd{};
        cbd.ByteWidth = sizeof(FrameCB); cbd.Usage = D3D11_USAGE_DYNAMIC;
        cbd.BindFlags = D3D11_BIND_CONSTANT_BUFFER; cbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        device->CreateBuffer(&cbd, nullptr, &cbFrame);

        D3D11_BUFFER_DESC vbd{};
        vbd.ByteWidth = static_cast<UINT>(MAX_GEOM_VERTS * sizeof(VertexGeom));
        vbd.Usage = D3D11_USAGE_DYNAMIC; vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER; vbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        device->CreateBuffer(&vbd, nullptr, &vbGeom);
        vbd.ByteWidth = static_cast<UINT>(MAX_TEXT_VERTS * sizeof(VertexText));
        device->CreateBuffer(&vbd, nullptr, &vbText);

        D3D11_BLEND_DESC bld{};
        bld.RenderTarget[0].BlendEnable = TRUE;
        bld.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA;
        bld.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
        bld.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
        bld.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
        bld.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_INV_SRC_ALPHA;
        bld.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
        bld.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
        device->CreateBlendState(&bld, &blendState);

        D3D11_RASTERIZER_DESC rd{};
        rd.FillMode = D3D11_FILL_SOLID; rd.CullMode = D3D11_CULL_NONE;
        rd.MultisampleEnable = TRUE; rd.AntialiasedLineEnable = TRUE;
        device->CreateRasterizerState(&rd, &rastState);
        return true;
    }

    bool createFontAtlasTexture() {
        auto pixels = ProceduralFontAtlas::buildR8Atlas();
        D3D11_TEXTURE2D_DESC td{};
        td.Width = ProceduralFontAtlas::ATLAS_W; td.Height = ProceduralFontAtlas::ATLAS_H;
        td.MipLevels = 1; td.ArraySize = 1; td.Format = DXGI_FORMAT_R8_UNORM;
        td.SampleDesc.Count = 1; td.Usage = D3D11_USAGE_IMMUTABLE; td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        D3D11_SUBRESOURCE_DATA initData{ pixels.data(), static_cast<UINT>(ProceduralFontAtlas::ATLAS_W), 0 };
        if (FAILED(device->CreateTexture2D(&td, &initData, &fontTex))) return false;
        if (FAILED(device->CreateShaderResourceView(fontTex, nullptr, &fontSrv))) return false;

        D3D11_SAMPLER_DESC sd{};
        sd.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
        sd.AddressU = sd.AddressV = sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
        device->CreateSamplerState(&sd, &fontSampler);
        return true;
    }

    void flushD3D11() {
        D3D11_VIEWPORT vp{ 0.0f, 0.0f, static_cast<float>(width), static_cast<float>(height), 0.0f, 1.0f };
        ctx->RSSetViewports(1, &vp);
        ctx->OMSetRenderTargets(1, &rtv, nullptr);

        float bg[4] = { 0.045f, 0.051f, 0.059f, 1.0f }; // Ange-inspired deep velvet matte charcoal (#0C0D0F)
        ctx->ClearRenderTargetView(rtv, bg);

        float bf[4] = { 0, 0, 0, 0 };
        ctx->OMSetBlendState(blendState, bf, 0xFFFFFFFF);
        ctx->RSSetState(rastState);

        D3D11_MAPPED_SUBRESOURCE m{};
        if (SUCCEEDED(ctx->Map(cbFrame, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
            auto* cb = reinterpret_cast<FrameCB*>(m.pData);
            cb->screenW = static_cast<float>(width); cb->screenH = static_cast<float>(height);
            cb->timeSec = animTime; cb->pad = 0.0f;
            ctx->Unmap(cbFrame, 0);
        }
        ctx->VSSetConstantBuffers(0, 1, &cbFrame);
        ctx->PSSetConstantBuffers(0, 1, &cbFrame);

        size_t gCount = std::min(geomVerts.size(), MAX_GEOM_VERTS);
        if (gCount >= 3) {
            if (SUCCEEDED(ctx->Map(vbGeom, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                std::memcpy(m.pData, geomVerts.data(), gCount * sizeof(VertexGeom));
                ctx->Unmap(vbGeom, 0);
            }
            UINT stride = sizeof(VertexGeom), off = 0;
            ctx->IASetInputLayout(ilGeom);
            ctx->IASetVertexBuffers(0, 1, &vbGeom, &stride, &off);
            ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
            ctx->VSSetShader(vsGeom, nullptr, 0); ctx->PSSetShader(psGeom, nullptr, 0);
            ctx->Draw(static_cast<UINT>(gCount), 0);
        }

        size_t tCount = std::min(textVerts.size(), MAX_TEXT_VERTS);
        if (tCount >= 3) {
            if (SUCCEEDED(ctx->Map(vbText, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                std::memcpy(m.pData, textVerts.data(), tCount * sizeof(VertexText));
                ctx->Unmap(vbText, 0);
            }
            UINT stride = sizeof(VertexText), off = 0;
            ctx->IASetInputLayout(ilText);
            ctx->IASetVertexBuffers(0, 1, &vbText, &stride, &off);
            ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
            ctx->VSSetShader(vsText, nullptr, 0); ctx->PSSetShader(psText, nullptr, 0);
            ctx->PSSetShaderResources(0, 1, &fontSrv);
            ctx->PSSetSamplers(0, 1, &fontSampler);
            ctx->Draw(static_cast<UINT>(tCount), 0);
        }
        swapChain->Present(1, 0);
    }

    // ========================================================================
    // Clean Primitives
    // ========================================================================
    inline void pushTri(const VertexGeom& a, const VertexGeom& b, const VertexGeom& c) {
        if (geomVerts.size() + 3 <= MAX_GEOM_VERTS) {
            geomVerts.push_back(a); geomVerts.push_back(b); geomVerts.push_back(c);
        }
    }

    void addRect(float x, float y, float w, float h, Color4 c, float mode = 0.0f, float aux = 0.0f,
                 float u0 = 0.0f, float v0 = 0.0f, float u1 = 1.0f, float v1 = 1.0f) {
        VertexGeom v00{ x, y, u0, v0, c.r, c.g, c.b, c.a, mode, aux };
        VertexGeom v10{ x + w, y, u1, v0, c.r, c.g, c.b, c.a, mode, aux };
        VertexGeom v11{ x + w, y + h, u1, v1, c.r, c.g, c.b, c.a, mode, aux };
        VertexGeom v01{ x, y + h, u0, v1, c.r, c.g, c.b, c.a, mode, aux };
        pushTri(v00, v10, v11); pushTri(v00, v11, v01);
    }

    void addRectOutline(float x, float y, float w, float h, float t, Color4 c) {
        addRect(x, y, w, t, c); addRect(x, y + h - t, w, t, c);
        addRect(x, y, t, h, c); addRect(x + w - t, y, t, h, c);
    }

    void addCard(UiRect r, Color4 bg = { 0.068f, 0.080f, 0.106f, 0.98f }, Color4 border = { 0.16f, 0.20f, 0.28f, 1.0f }) {
        addRect(r.x, r.y, r.w, r.h, bg);
        addRectOutline(r.x, r.y, r.w, r.h, 1.0f, border);
    }

    void addLine(float x0, float y0, float x1, float y1, float thick, Color4 c, float mode = 0.0f, float aux = 0.0f) {
        float dx = x1 - x0, dy = y1 - y0;
        float len = std::sqrt(dx * dx + dy * dy);
        if (len < 1e-4f) return;
        float nx = (-dy / len) * (thick * 0.5f), ny = (dx / len) * (thick * 0.5f);
        VertexGeom a{ x0 + nx, y0 + ny, 0, 0, c.r, c.g, c.b, c.a, mode, aux };
        VertexGeom b{ x1 + nx, y1 + ny, 1, 0, c.r, c.g, c.b, c.a, mode, aux };
        VertexGeom d{ x1 - nx, y1 - ny, 1, 1, c.r, c.g, c.b, c.a, mode, aux };
        VertexGeom e{ x0 - nx, y0 - ny, 0, 1, c.r, c.g, c.b, c.a, mode, aux };
        pushTri(a, b, d); pushTri(a, d, e);
    }

    void addCircle(float cx, float cy, float r, Color4 c, int segs = 28, float mode = 0.0f, float aux = 0.0f) {
        VertexGeom ctr{ cx, cy, 0.5f, 0.5f, c.r, c.g, c.b, c.a, mode, aux };
        for (int i = 0; i < segs; ++i) {
            float a0 = static_cast<float>(TWO_PI * i / segs), a1 = static_cast<float>(TWO_PI * (i + 1) / segs);
            VertexGeom p0{ cx + r * std::cos(a0), cy + r * std::sin(a0), 0.5f + 0.5f * std::cos(a0), 0.5f + 0.5f * std::sin(a0), c.r, c.g, c.b, c.a, mode, aux };
            VertexGeom p1{ cx + r * std::cos(a1), cy + r * std::sin(a1), 0.5f + 0.5f * std::cos(a1), 0.5f + 0.5f * std::sin(a1), c.r, c.g, c.b, c.a, mode, aux };
            pushTri(ctr, p0, p1);
        }
    }

    void addRingArc(float cx, float cy, float rIn, float rOut, float startRad, float endRad, Color4 c, int segs = 40) {
        for (int i = 0; i < segs; ++i) {
            float t0 = static_cast<float>(i) / segs, t1 = static_cast<float>(i + 1) / segs;
            float a0 = startRad + t0 * (endRad - startRad), a1 = startRad + t1 * (endRad - startRad);
            float c0 = std::cos(a0), s0 = std::sin(a0), c1 = std::cos(a1), s1 = std::sin(a1);
            VertexGeom i0{ cx + rIn * c0, cy + rIn * s0, t0, 0, c.r, c.g, c.b, c.a, 0, 0 };
            VertexGeom o0{ cx + rOut * c0, cy + rOut * s0, t0, 1, c.r, c.g, c.b, c.a, 0, 0 };
            VertexGeom o1{ cx + rOut * c1, cy + rOut * s1, t1, 1, c.r, c.g, c.b, c.a, 0, 0 };
            VertexGeom i1{ cx + rIn * c1, cy + rIn * s1, t1, 0, c.r, c.g, c.b, c.a, 0, 0 };
            pushTri(i0, o0, o1); pushTri(i0, o1, i1);
        }
    }

    void addText(float x, float y, const char* str, float scale, Color4 c) {
        if (!str) return;
        float cw = ProceduralFontAtlas::BASE_CHAR_W * scale;
        float ch = ProceduralFontAtlas::BASE_CHAR_H * scale;
        float invAtlasW = 1.0f / static_cast<float>(ProceduralFontAtlas::ATLAS_W);
        float px = std::floor(x), py = std::floor(y);
        for (const char* p = str; *p; ++p) {
            int ci = static_cast<int>(static_cast<unsigned char>(*p)) - ProceduralFontAtlas::FIRST_CHAR;
            if (ci < 0 || ci >= ProceduralFontAtlas::NUM_CHARS) ci = 0;
            float u0 = (ci * ProceduralFontAtlas::CELL_W + 0.5f) * invAtlasW;
            float u1 = ((ci + 1) * ProceduralFontAtlas::CELL_W - 0.5f) * invAtlasW;
            if (textVerts.size() + 6 <= MAX_TEXT_VERTS) {
                VertexText a{ px, py, u0, 0, c.r, c.g, c.b, c.a };
                VertexText b{ px + cw, py, u1, 0, c.r, c.g, c.b, c.a };
                VertexText d{ px + cw, py + ch, u1, 1, c.r, c.g, c.b, c.a };
                VertexText e{ px, py + ch, u0, 1, c.r, c.g, c.b, c.a };
                textVerts.push_back(a); textVerts.push_back(b); textVerts.push_back(d);
                textVerts.push_back(a); textVerts.push_back(d); textVerts.push_back(e);
            }
            px += cw;
        }
    }
    void addTextCentered(float cx, float y, const char* str, float scale, Color4 c) {
        addText(cx - static_cast<float>(std::strlen(str)) * ProceduralFontAtlas::BASE_CHAR_W * scale * 0.5f, y, str, scale, c);
    }
    void addTextRight(float rx, float y, const char* str, float scale, Color4 c) {
        addText(rx - static_cast<float>(std::strlen(str)) * ProceduralFontAtlas::BASE_CHAR_W * scale, y, str, scale, c);
    }

    void addButton(UiRect r, const char* label, UiActionId id, bool active, Color4 activeCol, float textScale = 1.05f) {
        Color4 bg = active ? Color4{ activeCol.r * 0.22f, activeCol.g * 0.22f, activeCol.b * 0.22f, 1.0f }
                           : Color4{ 0.095f, 0.112f, 0.148f, 1.0f };
        Color4 bd = active ? activeCol : Color4{ 0.20f, 0.24f, 0.32f, 1.0f };
        Color4 tc = active ? Color4{ 1.0f, 1.0f, 1.0f, 1.0f } : Color4{ 0.78f, 0.83f, 0.90f, 1.0f };
        addRect(r.x, r.y, r.w, r.h, bg);
        addRectOutline(r.x, r.y, r.w, r.h, active ? 1.8f : 1.0f, bd);
        if (active) addRect(r.x + 1.0f, r.y + r.h - 3.0f, r.w - 2.0f, 2.5f, activeCol);
        float maxW = std::max(12.0f, r.w - 10.0f);
        float len = static_cast<float>(label ? std::strlen(label) : 0);
        float fitScale = (len > 0.0f) ? std::min(textScale, maxW / (len * ProceduralFontAtlas::BASE_CHAR_W)) : textScale;
        fitScale = std::max(0.58f, fitScale);
        addTextCentered(r.x + r.w * 0.5f, r.y + (r.h - ProceduralFontAtlas::BASE_CHAR_H * fitScale) * 0.5f, label, fitScale, tc);
        buttons.push_back({ r, id });
    }

    void addSlider(UiRect r, const char* label, float val01, const char* valTxt, UiSliderId id, Color4 fillCol,
                   float textScale = 1.05f, float actualVal01 = -1.0f) {
        addRect(r.x, r.y, r.w, r.h, { 0.072f, 0.086f, 0.115f, 1.0f });
        addRectOutline(r.x, r.y, r.w, r.h, 1.0f, { 0.22f, 0.26f, 0.35f, 1.0f });
        float innerW = r.w - 4.0f;
        if (actualVal01 >= 0.0f) {
            // Dual-Layer Throttle Visualization:
            //   1. Translucent driver pedal target bar + crisp leading-edge tick
            //   2. Solid bright physical butterfly plate opening bar tracking with real DBW/cable lag & curve!
            float pedW = std::clamp(val01, 0.0f, 1.0f) * innerW;
            float pltW = std::clamp(actualVal01, 0.0f, 1.0f) * innerW;
            if (pedW > 1.0f) {
                addRect(r.x + 2.0f, r.y + 2.0f, pedW, r.h - 4.0f, { fillCol.r, fillCol.g, fillCol.b, 0.26f });
                addRect(r.x + 2.0f + pedW - 2.0f, r.y + 2.0f, 2.0f, r.h - 4.0f, { 0.85f, 1.0f, 0.90f, 0.88f });
            }
            if (pltW > 1.0f) {
                addRect(r.x + 2.0f, r.y + 5.0f, pltW, r.h - 10.0f, { fillCol.r, fillCol.g, fillCol.b, 0.84f });
            }
        } else {
            float fw = std::clamp(val01, 0.0f, 1.0f) * innerW;
            if (fw > 1.0f) addRect(r.x + 2.0f, r.y + 2.0f, fw, r.h - 4.0f, { fillCol.r, fillCol.g, fillCol.b, 0.72f });
        }
        float pad = (r.w < 130.0f) ? 6.0f : 10.0f;
        float totalChars = static_cast<float>((label ? std::strlen(label) : 0) + (valTxt ? std::strlen(valTxt) : 0));
        float availW = std::max(16.0f, r.w - pad * 2.0f - 8.0f);
        float fitScale = (totalChars > 0.0f)
            ? std::min(textScale, availW / (totalChars * ProceduralFontAtlas::BASE_CHAR_W))
            : textScale;
        fitScale = std::max(0.56f, fitScale);
        float ty = r.y + (r.h - ProceduralFontAtlas::BASE_CHAR_H * fitScale) * 0.5f;
        addText(r.x + pad, ty, label, fitScale, { 0.95f, 0.97f, 1.0f, 1.0f });
        addTextRight(r.x + r.w - pad, ty, valTxt, fitScale, { 1.0f, 1.0f, 1.0f, 1.0f });
        sliders.push_back({ r, id });
    }

    static Color4 pressureWaveColor(float pPa, float scalePa) noexcept {
        float n = std::clamp(pPa / scalePa, -1.0f, 1.0f);
        if (n >= 0.0f) return { 0.22f + 0.78f * n, 0.30f + 0.55f * n, 0.18f + 0.14f * n * n, 0.95f };
        float m = -n;
        return { 0.08f, 0.34f + 0.56f * m, 0.55f + 0.45f * m, 0.95f };
    }

    // ========================================================================
    // 1. CLEAN TOP NAVIGATION & ENGINE SELECTOR BAR
    // ========================================================================
    void drawTopNavBar(UiRect r, const TelemetrySnapshot& snap, const SimControls& ctrl, Color4 accent,
                       float fps, bool isRec, bool isFullscreen, uint32_t sr, uint32_t bufF) {
        addRect(r.x, r.y, r.w, r.h, { 0.052f, 0.062f, 0.084f, 1.0f });
        addRect(r.x, r.y + r.h - 2.0f, r.w, 2.0f, accent);

        // Right side FIRST so left engine tabs dynamically size to available space with ZERO overlap!
        bool compact = (r.w < 1340.0f);
        float rx = r.w - 12.0f;
        char statTxt[64];
        std::snprintf(statTxt, sizeof(statTxt), "%.0f FPS | CPU %.0f%%", fps, snap.physicsCpuLoadPct);
        float statScale = compact ? 0.84f : 0.92f;
        addTextRight(rx, 13.0f, statTxt, statScale, { 0.52f, 0.88f, 0.72f, 1.0f });
        char audTxt[64];
        std::snprintf(audTxt, sizeof(audTxt), bufF ? "WASAPI %.1fk/%uF" : "SILENT %.1fk/%uF", sr / 1000., bufF);
        float audScale = compact ? 0.76f : 0.82f;
        addTextRight(rx, 30.0f, audTxt, audScale, { 0.54f, 0.62f, 0.72f, 1.0f });

        float statBlockW = compact ? 114.0f : 138.0f;
        float btnGap = compact ? 4.0f : 7.0f;
        float fsW  = compact ? 58.0f : 82.0f;
        float recW = compact ? 54.0f : 78.0f;
        float volW = compact ? 80.0f : 110.0f;

        float fsX  = rx - statBlockW - fsW;
        float recX = fsX - btnGap - recW;
        float volX = recX - btnGap - volW;

        addButton({ fsX, 12.0f, fsW, 32.0f }, isFullscreen ? (compact ? "WIN" : "WIN [F11]") : (compact ? "FULL" : "FULL [F11]"),
                  UiActionId::ToggleFullscreen, isFullscreen, accent, compact ? 0.80f : 0.90f);
        addButton({ recX, 12.0f, recW, 32.0f }, isRec ? (compact ? "STOP" : "STOP REC") : (compact ? "REC" : "REC WAV"),
                  UiActionId::ToggleRecord, isRec, { 1.0f, 0.26f, 0.26f, 1.0f }, compact ? 0.82f : 0.92f);
        char vStr[16]; std::snprintf(vStr, sizeof(vStr), "%3.0f%%", ctrl.masterGain * 100.0f);
        addSlider({ volX, 12.0f, volW, 32.0f }, "VOL", ctrl.masterGain, vStr, UiSliderId::Volume, { 0.28f, 0.76f, 1.0f, 1.0f }, compact ? 0.82f : 0.92f);

        // 8 Clean Engine Selector Cards dynamically sized strictly left of VOL (zero overlap @ 1280x720 & 1440x860!)
        struct EngTab { EngineId id; UiActionId act; const char* title; const char* shortTitle; const char* sub; Color4 col; };
        EngTab tabs[8] = {
            { EngineId::PorscheGT3_992,           UiActionId::SelectGT3,      "F1 GT3 992",    "F1 GT3",     "4.0L F6 | 9.0k",  engineAccent(EngineId::PorscheGT3_992) },
            { EngineId::ToyotaSupra_2JZ,          UiActionId::SelectSupra,    "F2 SUPRA 2JZ",  "F2 SUPRA",   "3.0L TT | 6.8k",  engineAccent(EngineId::ToyotaSupra_2JZ) },
            { EngineId::SuzukiHayabusa_G3,        UiActionId::SelectHayabusa, "F3 HAYABUSA",   "F3 BUSA",    "1.34L I4 | 11k",  engineAccent(EngineId::SuzukiHayabusa_G3) },
            { EngineId::MarutiSwift_K12N,         UiActionId::SelectSwift,    "F4 SWIFT K12N", "F4 SWIFT",   "1.2L I4 | 6.2k",  engineAccent(EngineId::MarutiSwift_K12N) },
            { EngineId::RoyalEnfield_650,         UiActionId::SelectRE650,    "F5 RE 650",     "F5 RE 650",  "648cc T2 | 7.5k", engineAccent(EngineId::RoyalEnfield_650) },
            { EngineId::HeroSplendor_100,         UiActionId::SelectSplendor, "F6 SPLENDOR",   "F6 SPLEND",  "97cc 1C | 8.8k",  engineAccent(EngineId::HeroSplendor_100) },
            { EngineId::DodgeHellcat_62V8,        UiActionId::SelectHellcat,  "F7 HELLCAT V8", "F7 HLCAT",   "6.2L SC | 6.2k",  engineAccent(EngineId::DodgeHellcat_62V8) },
            { EngineId::LamborghiniAventador_SVJ, UiActionId::SelectSVJ,      "F8 SVJ V12",    "F8 SVJ",     "6.5L V12 | 8.7k", engineAccent(EngineId::LamborghiniAventador_SVJ) }
        };
        float tx = 8.0f;
        float gapX = compact ? 4.0f : 5.0f;
        float availTabsW = std::max(360.0f, (volX - 8.0f) - tx);
        float tabW = std::min(182.0f, (availTabsW - gapX * 7.0f) / 8.0f);
        for (const auto& t : tabs) {
            bool active = (snap.engineId == t.id);
            UiRect br{ tx, 8.0f, tabW, r.h - 16.0f };
            Color4 bg = active ? Color4{ t.col.r * 0.20f, t.col.g * 0.20f, t.col.b * 0.20f, 1.0f }
                               : Color4{ 0.080f, 0.094f, 0.124f, 1.0f };
            addRect(br.x, br.y, br.w, br.h, bg);
            addRectOutline(br.x, br.y, br.w, br.h, active ? 1.8f : 1.0f, active ? t.col : Color4{ 0.18f, 0.22f, 0.30f, 1.0f });
            if (active) addRect(br.x, br.y, 4.0f, br.h, t.col);
            const char* lbl = (tabW < 104.0f) ? t.shortTitle : t.title;
            float innerPad = (tabW < 110.0f) ? 6.0f : 7.0f;
            float maxTextW = std::max(20.0f, br.w - innerPad * 2.0f);
            float tScale = std::clamp(maxTextW / (std::max(1.0f, static_cast<float>(std::strlen(lbl))) * ProceduralFontAtlas::BASE_CHAR_W), 0.54f, 0.86f);
            float sScale = std::clamp(maxTextW / (std::max(1.0f, static_cast<float>(std::strlen(t.sub))) * ProceduralFontAtlas::BASE_CHAR_W), 0.50f, 0.72f);
            addText(br.x + innerPad, br.y + 6.0f, lbl, tScale, active ? t.col : Color4{ 0.85f, 0.89f, 0.94f, 1.0f });
            addText(br.x + innerPad, br.y + 24.0f, t.sub, sScale, { 0.58f, 0.66f, 0.78f, 1.0f });
            buttons.push_back({ br, t.act });
            tx += tabW + gapX;
        }
    }

    // ========================================================================
    // 2. LEFT SPACIOUS 1:1 ENGINE VISUALIZER (ADAPTS TO BOXER-6 / I6 TURBO / I4)
    // ========================================================================
    void drawEngineVisualizer(UiRect r, const TelemetrySnapshot& snap, const EngineConfig& cfg, Color4 accent) {
        addCard(r);

        // Clean Header Bar with Engine Full Name & View Switcher Pill
        addRect(r.x + 1.0f, r.y + 1.0f, r.w - 2.0f, 44.0f, { 0.088f, 0.104f, 0.138f, 1.0f });
        addRect(r.x + 1.0f, r.y + 1.0f, 4.0f, 44.0f, accent);
        addText(r.x + 16.0f, r.y + 8.0f, cfg.fullName, 1.25f, { 0.96f, 0.98f, 1.0f, 1.0f });
        const char* subLine = (cfg.hasSupercharger && snap.highBoostMode)
            ? "6.2L Cross-Plane V8 | 2.70L Redeye Twin-Screw | 6,500 RPM"
            : cfg.subtitle;
        addText(r.x + 16.0f, r.y + 26.0f, subLine, 0.92f, { 0.62f, 0.70f, 0.82f, 1.0f });

        // Simple 2-button View Switcher on Top Right
        float bw = 112.0f;
        addButton({ r.x + r.w - bw * 2.0f - 18.0f, r.y + 8.0f, bw, 28.0f }, "FULL ENGINE", UiActionId::ViewFull, viewMode == 0, accent, 0.92f);
        addButton({ r.x + r.w - bw - 12.0f,        r.y + 8.0f, bw, 28.0f }, "CYL ZOOM",    UiActionId::ViewZoom, viewMode == 1, accent, 0.92f);

        // Keep the damage readout visible in both views and on every tab, with strict alert priority!
        const auto& h = snap.health;
        using Failure = MechanicalHealth::Failure;
        char strippedList[32] = "";
        int sLen = 0;
        for (int g = 1; g <= cfg.numGears; ++g) {
            if (h.isGearStripped(g)) {
                sLen += std::snprintf(strippedList + sLen, sizeof(strippedList) - sLen, "%sG%d", sLen ? "," : "", g);
            }
        }
        char strippedAlert[48] = "";
        if (sLen > 0) std::snprintf(strippedAlert, sizeof(strippedAlert), "%s STRIPPED", strippedList);

        const char* alert = nullptr;
        if (h.failure == Failure::Rod) alert = "ROD / VALVE IMPACT - LOCKED";
        else if (h.failure == Failure::Timing) alert = "TIMING DRIVE FAILURE";
        else if (h.failure == Failure::Seized) alert = "THERMAL SEIZURE";
        else if (h.failure == Failure::Piston) alert = "PISTON FAILURE";
        else if (h.knock > 0.01) alert = "KNOCK - LIFT";
        else if (h.valveFloat > 0.01) alert = "VALVE FLOAT";
        else if (h.scuff > 0 || h.oilC > 138 || h.headC > (h.air ? 180 : 116)) alert = "OVERHEAT";
        else if (h.burned) alert = "CLUTCH BURNED";
        else if (h.clutchScale < 0.98) alert = "CLUTCH FADE";
        else if (h.snapped) alert = "BELT BROKEN";
        else if (h.beltSlip > 0.02) alert = "BELT SLIP";
        else if (sLen > 0) alert = strippedAlert;
        else if (h.poppedGear) alert = "GEAR POP-OUT";
        else if (h.starterC > 135 || h.charge < 0.2) alert = "STARTER / BATTERY";
        else if (snap.rpm > cfg.idleRpm && h.oilBar < 0.6) alert = "LOW OIL PRESSURE";
        auto worst = std::max_element(h.synchro.begin(), h.synchro.end());
        if (!alert && *worst > 0.50) alert = "SYNCHRO WEAR";

        Color4 status = alert ? Color4{ 1.f, 0.43f, 0.24f, 1.f } : Color4{ 0.54f, 0.86f, 0.74f, 1.f };
        float line = r.y + r.h - 42.0f;
        addRect(r.x + 2.0f, line - 3.0f, r.w - 4.0f, 43.0f, { 0.042f, 0.052f, 0.073f, 1.f });

        char readout[192];
        bool showStarter = (h.starterC > 35.0 || snap.starterActive);
        if (showStarter) {
            std::snprintf(readout, sizeof(readout), "%s %.0fC | OIL %.0fC %.1fb | CLUTCH %.0fC | GAP %.0fUM | BAT %.0f%% STRT %.0fC",
                          h.air ? "HEAD" : "COOL", h.headC, h.oilC, h.oilBar, h.clutchC, h.clearanceUm, h.charge * 100.0, h.starterC);
        } else {
            std::snprintf(readout, sizeof(readout), "%s %.0fC | OIL %.0fC %.1fb | CLUTCH %.0fC | GAP %.0fUM | BAT %.0f%%",
                          h.air ? "HEAD" : "COOL", h.headC, h.oilC, h.oilBar, h.clutchC, h.clearanceUm, h.charge * 100.0);
        }
        float row1Scale = std::clamp((r.w - 28.0f) / (std::max(1.0f, static_cast<float>(std::strlen(readout))) * ProceduralFontAtlas::BASE_CHAR_W), 0.62f, 0.88f);
        addText(r.x + 12.0f, line + 1.0f, readout, row1Scale, status);

        // Clickable [D] DMG ON / OFF / SAFE button on bottom-left of engine status bar
        const char* dmgLbl = !snap.damageEnabled ? "[D] DMG:OFF" : h.protectedMode ? "[D] DMG:SAFE" : "[D] DMG:ON";
        Color4 dmgCol = !snap.damageEnabled ? Color4{ 0.48f, 0.56f, 0.68f, 1.0f }
                      : h.protectedMode     ? Color4{ 0.36f, 0.78f, 1.00f, 1.0f }
                                            : Color4{ 1.00f, 0.56f, 0.22f, 1.0f };
        float dmgBtnW = 94.0f;
        addButton({ r.x + 10.0f, line + 18.0f, dmgBtnW, 19.0f }, dmgLbl, UiActionId::ToggleDamage, snap.damageEnabled && !h.protectedMode, dmgCol, 0.72f);

        char sync[48] = "OK";
        if (sLen > 0)       std::snprintf(sync, sizeof(sync), "%s STRIP", strippedList);
        else if (*worst > 0) std::snprintf(sync, sizeof(sync), "G%d %.0f%%", int(worst - h.synchro.begin()), *worst * 100.0);

        std::snprintf(readout, sizeof(readout), "SYNC %s | IAT %.0fC | CAT %.0fC", sync, snap.intakeC, snap.catC);
        char beltInfo[48] = "";
        const char* rightAlert = alert;
        if (!rightAlert && cfg.hasSupercharger) {
            std::snprintf(beltInfo, sizeof(beltInfo), "BELT %.0fC %.0f%%", h.beltC, 100.0 * h.beltWear);
            rightAlert = beltInfo;
        }
        float leftInfoX = r.x + 12.0f + dmgBtnW + 8.0f;
        float rightAlertW = rightAlert ? (static_cast<float>(std::strlen(rightAlert)) * ProceduralFontAtlas::BASE_CHAR_W * 0.80f + 18.0f) : 12.0f;
        float availMidW = std::max(80.0f, (r.x + r.w - rightAlertW) - leftInfoX);
        float row2Scale = std::clamp(availMidW / (std::max(1.0f, static_cast<float>(std::strlen(readout))) * ProceduralFontAtlas::BASE_CHAR_W), 0.58f, 0.80f);
        addText(leftInfoX, line + 21.0f, readout, row2Scale, { 0.67f, 0.75f, 0.85f, 1.f });
        if (rightAlert) addTextRight(r.x + r.w - 12.0f, line + 21.0f, rightAlert, 0.80f, status);
        UiRect stage{ r.x + 12.0f, r.y + 52.0f, r.w - 24.0f, r.h - 104.0f };
        if (viewMode == 1) {
            if (cfg.layout == EngineLayout::FlatBoxer6)
                EngineVisualizer<RendererD3D11>::drawZoomedBoxerPair(*this, stage, snap, cfg, accent, animTime);
            else if (cfg.layout == EngineLayout::V8Supercharged)
                EngineVisualizer<RendererD3D11>::drawZoomedV8Pair(*this, stage, snap, cfg, accent, animTime);
            else if (cfg.layout == EngineLayout::V12_60Deg)
                EngineVisualizer<RendererD3D11>::drawZoomedV12Pair(*this, stage, snap, cfg, accent, animTime);
            else
                EngineVisualizer<RendererD3D11>::drawZoomedInlineCylinder(*this, stage, snap, cfg, accent, animTime);
        } else {
            if (cfg.layout == EngineLayout::FlatBoxer6)
                EngineVisualizer<RendererD3D11>::drawFullBoxer6(*this, stage, snap, cfg, animTime);
            else if (cfg.layout == EngineLayout::V8Supercharged)
                EngineVisualizer<RendererD3D11>::drawFullV8Supercharged(*this, stage, snap, cfg, accent, animTime);
            else if (cfg.layout == EngineLayout::V12_60Deg)
                EngineVisualizer<RendererD3D11>::drawFullV12_60Deg(*this, stage, snap, cfg, accent, animTime);
            else
                EngineVisualizer<RendererD3D11>::drawFullInlineEngine(*this, stage, snap, cfg, accent, animTime);
        }
    }

    // ========================================================================
    // 3. RIGHT SPACIOUS TABBED TELEMETRY PANEL (4 CLEAN TABS)
    // ========================================================================
    void drawRightTabbedPanel(UiRect r, const TelemetrySnapshot& snap, const SimControls& ctrl,
                              const EngineConfig& cfg, Color4 accent) {
        addCard(r);

        // 4 Big, Clear Tabs along the Top
        float tabH = 40.0f;
        float tabW = (r.w - 2.0f) * 0.25f;
        const char* names[4] = { "OVERVIEW", "DYNO", "CYLINDERS", "SOUND" };
        UiActionId acts[4]   = { UiActionId::TabOverview, UiActionId::TabDyno, UiActionId::TabCylinders, UiActionId::TabSound };
        for (int i = 0; i < 4; ++i) {
            bool sel = (static_cast<int>(activeTab) == i);
            UiRect tr{ r.x + 1.0f + i * tabW, r.y + 1.0f, tabW, tabH };
            addRect(tr.x, tr.y, tr.w, tr.h, sel ? Color4{ 0.11f, 0.135f, 0.18f, 1.0f } : Color4{ 0.06f, 0.072f, 0.096f, 1.0f });
            if (sel) addRect(tr.x, tr.y + tr.h - 3.0f, tr.w, 3.0f, accent);
            addTextCentered(tr.x + tr.w * 0.5f, tr.y + 13.0f, names[i], 1.05f, sel ? accent : Color4{ 0.64f, 0.70f, 0.80f, 1.0f });
            buttons.push_back({ tr, acts[i] });
        }
        addLine(r.x, r.y + tabH + 1.0f, r.x + r.w, r.y + tabH + 1.0f, 1.0f, { 0.18f, 0.22f, 0.30f, 1.0f });

        UiRect body{ r.x + 14.0f, r.y + tabH + 14.0f, r.w - 28.0f, r.h - tabH - 28.0f };
        switch (activeTab) {
            case RightTab::Overview:  drawTabOverview(body, snap, cfg, accent); break;
            case RightTab::Dyno:      drawTabDyno(body, snap, cfg, accent); break;
            case RightTab::Cylinders: drawTabCylinders(body, snap, cfg, accent); break;
            case RightTab::Sound:     drawTabSound(body, snap, ctrl, cfg, accent); break;
        }
    }

    // --- Tab 0: OVERVIEW (Clean Hero Cards + Live Sound Strip — Easy to Understand!) ---
    void drawTabOverview(UiRect r, const TelemetrySnapshot& snap, const EngineConfig& cfg, Color4 accent) {
        float gap = 12.0f;
        float halfW = (r.w - gap) * 0.5f;
        float heroH = 112.0f;

        // Hero Card 1: HORSEPOWER
        UiRect cHP{ r.x, r.y, halfW, heroH };
        addCard(cHP, { 0.055f, 0.066f, 0.090f, 1.0f });
        addRect(cHP.x, cHP.y, cHP.w, 3.0f, accent);
        addText(cHP.x + 14.0f, cHP.y + 12.0f, "HORSEPOWER", 0.98f, { 0.64f, 0.72f, 0.84f, 1.0f });
        char buf[48];
        bool smallEng = (cfg.dynoGraphMaxY <= 24.0);
        if (smallEng) std::snprintf(buf, sizeof(buf), "%5.1f PS", std::max(0.0, snap.powerPS));
        else          std::snprintf(buf, sizeof(buf), "%5.0f PS", std::max(0.0, snap.powerPS));
        addText(cHP.x + 14.0f, cHP.y + 36.0f, buf, 2.25f, accent);
        if (smallEng) std::snprintf(buf, sizeof(buf), "%.1f BHP  /  %.1f kW", std::max(0.0, snap.powerBHP), std::max(0.0, snap.powerKW));
        else          std::snprintf(buf, sizeof(buf), "%.0f BHP  /  %.0f kW", std::max(0.0, snap.powerBHP), std::max(0.0, snap.powerKW));
        addText(cHP.x + 14.0f, cHP.y + 72.0f, buf, 0.92f, { 0.72f, 0.78f, 0.88f, 1.0f });
        float hpFrac = std::clamp(static_cast<float>(snap.powerPS / cfg.dynoGraphMaxY), 0.0f, 1.0f);
        addRect(cHP.x + 14.0f, cHP.y + heroH - 16.0f, cHP.w - 28.0f, 7.0f, { 0.12f, 0.15f, 0.20f, 1.0f });
        addRect(cHP.x + 14.0f, cHP.y + heroH - 16.0f, (cHP.w - 28.0f) * hpFrac, 7.0f, accent);

        // Hero Card 2: TORQUE
        UiRect cTQ{ r.x + halfW + gap, r.y, halfW, heroH };
        Color4 tqCol{ 0.28f, 0.86f, 1.00f, 1.0f };
        addCard(cTQ, { 0.055f, 0.066f, 0.090f, 1.0f });
        addRect(cTQ.x, cTQ.y, cTQ.w, 3.0f, tqCol);
        addText(cTQ.x + 14.0f, cTQ.y + 12.0f, "TORQUE", 0.98f, { 0.64f, 0.72f, 0.84f, 1.0f });
        if (smallEng) std::snprintf(buf, sizeof(buf), "%5.1f Nm", std::max(0.0, snap.torqueNm));
        else          std::snprintf(buf, sizeof(buf), "%5.0f Nm", std::max(0.0, snap.torqueNm));
        addText(cTQ.x + 14.0f, cTQ.y + 36.0f, buf, 2.25f, tqCol);
        if (smallEng) std::snprintf(buf, sizeof(buf), "%.1f lb-ft  |  PEAK %.0fb", std::max(0.0, snap.torqueNm * 0.73756), snap.peakCylPressBar);
        else          std::snprintf(buf, sizeof(buf), "%.0f lb-ft  |  PEAK %.0fb", std::max(0.0, snap.torqueNm * 0.73756), snap.peakCylPressBar);
        addText(cTQ.x + 14.0f, cTQ.y + 72.0f, buf, 0.92f, { 0.72f, 0.78f, 0.88f, 1.0f });
        float tqFrac = std::clamp(static_cast<float>(snap.torqueNm / cfg.dynoGraphMaxY), 0.0f, 1.0f);
        addRect(cTQ.x + 14.0f, cTQ.y + heroH - 16.0f, cTQ.w - 28.0f, 7.0f, { 0.12f, 0.15f, 0.20f, 1.0f });
        addRect(cTQ.x + 14.0f, cTQ.y + heroH - 16.0f, (cTQ.w - 28.0f) * tqFrac, 7.0f, tqCol);

        // 2x2 Spacious Live Sensor Cards
        float sy = r.y + heroH + gap;
        float cardH = 74.0f;
        auto drawStat = [&](int col, int row, const char* title, const char* big, const char* sub, Color4 vCol) {
            UiRect cr{ r.x + col * (halfW + gap), sy + row * (cardH + gap), halfW, cardH };
            addCard(cr, { 0.055f, 0.066f, 0.090f, 1.0f });
            addText(cr.x + 14.0f, cr.y + 10.0f, title, 0.88f, { 0.58f, 0.66f, 0.78f, 1.0f });
            addText(cr.x + 14.0f, cr.y + 28.0f, big, 1.55f, vCol);
            addText(cr.x + 14.0f, cr.y + 53.0f, sub, 0.86f, { 0.62f, 0.70f, 0.80f, 1.0f });
        };

        char s1[96], s2[96];
        if (cfg.hasSupercharger) {
            std::snprintf(s1, sizeof(s1), "%+.2f BAR", snap.turboBoostBar);
            std::snprintf(s2, sizeof(s2), "%+.1f PSI  |  %.1fk ROTOR", snap.turboBoostBar * 14.5038, snap.turboRpm * 0.001);
            drawStat(0, 0, "SUPERCHARGER", s1, s2, accent);
        } else if (cfg.hasTurbo) {
            std::snprintf(s1, sizeof(s1), "%+.2f BAR", snap.turboBoostBar);
            std::snprintf(s2, sizeof(s2), "%+.1f PSI  |  %.0fk RPM", snap.turboBoostBar * 14.5038, snap.turboRpm * 0.001);
            drawStat(0, 0, "TURBO BOOST", s1, s2, { 1.0f, 0.44f, 0.18f, 1.0f });
        } else {
            std::snprintf(s1, sizeof(s1), "%+.1f kPa", snap.manifoldPressKpa);
            std::snprintf(s2, sizeof(s2), "THROTTLE: %.0f%% OPEN", snap.throttleActual * 100.0);
            drawStat(0, 0, "INTAKE MANIFOLD", s1, s2, { 0.42f, 0.84f, 1.0f, 1.0f });
        }
        std::snprintf(s1, sizeof(s1), "%.0f C", snap.meanExhaustTempC);
        std::snprintf(s2, sizeof(s2), "HEADER METAL: %.0f C", snap.maxHeaderWallTempC);
        drawStat(1, 0, "EXHAUST TEMP", s1, s2, { 1.0f, 0.50f, 0.20f, 1.0f });

        std::snprintf(s1, sizeof(s1), "%.2f : 1", snap.afr);
        std::snprintf(s2, sizeof(s2), "VOL EFFICIENCY: %.0f%%", snap.volEfficiency);
        drawStat(0, 1, "AIR-FUEL RATIO", s1, s2, { 0.36f, 0.94f, 0.64f, 1.0f });

        std::snprintf(s1, sizeof(s1), "%.1f~ BTDC", snap.sparkAdvanceDeg);
        if (cfg.hasVarioCam) std::snprintf(s2, sizeof(s2), "VARIOCAM: %+.0f~ / %+.0f~", snap.varioCamInDeg, snap.varioCamExDeg);
        else                 std::snprintf(s2, sizeof(s2), "CR %.1f:1  |  %s", cfg.compressionRatio, cfg.firingOrderStr);
        drawStat(1, 1, "IGNITION SPARK", s1, s2, { 0.78f, 0.68f, 1.0f, 1.0f });

        // Bottom Clean Live Computed Audio Strip (Waveform + Frequency Bars)
        float ay = sy + (cardH + gap) * 2.0f;
        float ah = (r.y + r.h) - ay;
        if (ah > 70.0f) {
            UiRect ar{ r.x, ay, r.w, ah };
            addCard(ar, { 0.048f, 0.056f, 0.076f, 1.0f });
            double fundHz = (cfg.numCylinders * 0.5) * (snap.rpm / 60.0);
            std::snprintf(s1, sizeof(s1), "LIVE COMPUTED SOUND  (48 KHZ)   |   FIRING NOTE: %.1f HZ", fundHz);
            addText(ar.x + 12.0f, ar.y + 10.0f, s1, 0.90f, { 0.42f, 0.94f, 0.66f, 1.0f });

            UiRect waveR{ ar.x + 12.0f, ar.y + 30.0f, (ar.w - 34.0f) * 0.46f, ar.h - 42.0f };
            UiRect fftR { waveR.x + waveR.w + 10.0f, ar.y + 30.0f, (ar.w - 34.0f) * 0.54f, ar.h - 42.0f };
            drawWaveformMini(waveR);
            drawFftMini(fftR, snap, cfg);
        }
    }

    // --- Tab 1: DYNO (Full-Height Spacious Live Dyno Pull Graph!) ---
    void drawTabDyno(UiRect r, const TelemetrySnapshot& snap, const EngineConfig& cfg, Color4 accent) {
        float btnAreaH = 88.0f;
        UiRect graphR{ r.x, r.y, r.w, r.h - btnAreaH - 12.0f };
        addCard(graphR, { 0.045f, 0.054f, 0.072f, 1.0f });

        float px = graphR.x + 48.0f, py = graphR.y + 30.0f;
        float pw = graphR.w - 64.0f, ph = graphR.h - 56.0f;

        const char* dynoHdr = (graphR.w < 520.0f) ? "LIVE DYNO VS STOCK" : "LIVE DYNO VS STOCK REFERENCE";
        const char* dynoLeg = "GOLD=PS  CYAN=NM  (DIM=STOCK)";
        float dynoNeedW = (static_cast<float>(std::strlen(dynoHdr)) * 0.94f + static_cast<float>(std::strlen(dynoLeg)) * 0.80f) * ProceduralFontAtlas::BASE_CHAR_W;
        float dynoFit = std::clamp((graphR.w - 40.0f) / std::max(1.0f, dynoNeedW), 0.62f, 1.0f);
        addText(graphR.x + 14.0f, graphR.y + 9.0f, dynoHdr, 0.94f * dynoFit, accent);
        addTextRight(graphR.x + graphR.w - 14.0f, graphR.y + 9.0f, dynoLeg, 0.80f * dynoFit, { 0.64f, 0.72f, 0.84f, 1.0f });

        // Auto-expand Y-axis cleanly if Stage-2 High Boost Supra exceeds stock dynoGraphMaxY!
        double maxGraphY = cfg.dynoGraphMaxY;
        for (int i = 0; i < TelemetrySnapshot::DYNO_BINS; ++i) {
            if (snap.dynoValid[i]) {
                maxGraphY = std::max(maxGraphY, static_cast<double>(std::max(snap.dynoTorqueNm[i], snap.dynoPowerPS[i])) * 1.08);
            }
        }
        double stepY = (maxGraphY <= 20.0) ? 4.0 : (maxGraphY <= 100.0) ? 16.0 : 40.0;
        maxGraphY = std::ceil(maxGraphY / stepY) * stepY;

        for (int g = 0; g <= 4; ++g) {
            float gy = py + ph * g / 4.0f;
            addLine(px, gy, px + pw, gy, 1.0f, { 0.14f, 0.17f, 0.24f, 1.0f });
            char yl[16]; std::snprintf(yl, sizeof(yl), "%.0f", maxGraphY * (4 - g) / 4.0);
            addTextRight(px - 8.0f, gy - 5.0f, yl, 0.86f, { 0.62f, 0.68f, 0.78f, 1.0f });
        }

        double maxRpm = (snap.redlineRpm > 0.0) ? snap.redlineRpm : cfg.redlineRpm;
        auto rpmX = [&](double rpm) -> float {
            return px + static_cast<float>(std::clamp((rpm - 1000.0) / (maxRpm - 1000.0), 0.0, 1.0)) * pw;
        };
        auto valY = [&](double val) -> float {
            return py + ph - static_cast<float>(std::clamp(val / maxGraphY, 0.0, 1.0)) * ph;
        };

        // Factory Reference Curves
        for (size_t i = 0; i + 1 < cfg.factoryDynoRef.size(); ++i) {
            const auto& a = cfg.factoryDynoRef[i], &b = cfg.factoryDynoRef[i + 1];
            addLine(rpmX(a.rpm), valY(a.torqueNm), rpmX(b.rpm), valY(b.torqueNm), 1.6f, { 0.28f, 0.76f, 0.98f, 0.42f });
            addLine(rpmX(a.rpm), valY(a.powerPS),  rpmX(b.rpm), valY(b.powerPS),  1.6f, { 0.98f, 0.80f, 0.16f, 0.42f });
        }

        // Live Computed Sweep Curve + Recorded Peak Tracker
        float peakPS = 0.0f, peakNm = 0.0f;
        for (int i = 0; i < TelemetrySnapshot::DYNO_BINS; ++i) {
            if (snap.dynoValid[i]) {
                peakPS = std::max(peakPS, snap.dynoPowerPS[i]);
                peakNm = std::max(peakNm, snap.dynoTorqueNm[i]);
            }
            if (i + 1 < TelemetrySnapshot::DYNO_BINS && snap.dynoValid[i] && snap.dynoValid[i + 1]) {
                double r0 = 1000.0 + i * 200.0, r1 = r0 + 200.0;
                addLine(rpmX(r0), valY(snap.dynoTorqueNm[i]), rpmX(r1), valY(snap.dynoTorqueNm[i + 1]), 2.8f, { 0.28f, 0.90f, 1.0f, 1.0f });
                addLine(rpmX(r0), valY(snap.dynoPowerPS[i]),  rpmX(r1), valY(snap.dynoPowerPS[i + 1]),  2.8f, { 1.0f, 0.84f, 0.18f, 1.0f });
            }
        }

        // Live Cursor
        float cx = rpmX(snap.rpm);
        addLine(cx, py, cx, py + ph, 1.2f, { 1, 1, 1, 0.35f });
        addCircle(cx, valY(std::max(0.0, snap.torqueNm)), 5.0f, { 0.28f, 0.90f, 1.0f, 1.0f }, 16);
        addCircle(cx, valY(std::max(0.0, snap.powerPS)),  5.0f, { 1.0f, 0.84f, 0.18f, 1.0f }, 16);

        // X Axis ticks
        for (int k = 1; k <= static_cast<int>(maxRpm / 1000.0); k += 2) {
            char xl[12]; std::snprintf(xl, sizeof(xl), "%dk", k);
            addTextCentered(rpmX(k * 1000.0), py + ph + 8.0f, xl, 0.86f, { 0.62f, 0.68f, 0.78f, 1.0f });
        }

        // Big Friendly Dyno Action Controls Below Graph
        float by = graphR.y + graphR.h + 12.0f;
        char pkTxt[80];
        if (peakPS > 1.0f) std::snprintf(pkTxt, sizeof(pkTxt), "RECORDED PEAK:   %.1f PS   |   %.1f NM", peakPS, peakNm);
        else               std::snprintf(pkTxt, sizeof(pkTxt), "CLICK BELOW TO RUN AN AUTOMATIC FULL-THROTTLE DYNO PULL");
        addTextCentered(r.x + r.w * 0.5f, by + 4.0f, pkTxt, 0.96f, { 0.84f, 0.90f, 0.98f, 1.0f });

        float pullW = r.w * 0.72f;
        bool engLocked = snap.health.locked();
        const char* pullLbl = engLocked
            ? "ENGINE LOCKED - RESET [BKSP]"
            : (snap.dynoSweepRunning ? "RUNNING WOT DYNO PULL..." : "START AUTOMATED DYNO PULL [ENTER]");
        Color4 pullCol = engLocked ? Color4{ 1.0f, 0.30f, 0.22f, 1.0f } : Color4{ 0.20f, 0.94f, 0.52f, 1.0f };
        addButton({ r.x, by + 30.0f, pullW, 46.0f }, pullLbl,
                  UiActionId::StartDynoPull, snap.dynoSweepRunning || engLocked, pullCol, 1.06f);
        addButton({ r.x + pullW + 10.0f, by + 30.0f, r.w - pullW - 10.0f, 46.0f },
                  "CLEAR", UiActionId::ClearDyno, false, accent, 1.05f);
    }

    // --- Tab 2: CYLINDERS (Spacious P-V Loop + All-Cylinder P-Theta!) ---
    void drawTabCylinders(UiRect r, const TelemetrySnapshot& snap, const EngineConfig& cfg, Color4 accent) {
        float gap = 12.0f;
        float halfH = (r.h - gap) * 0.5f;

        // Top: Spacious P-V Indicator Diagram
        UiRect pvR{ r.x, r.y, r.w, halfH };
        addCard(pvR, { 0.045f, 0.054f, 0.072f, 1.0f });
        const char* pvTitle = (pvR.w < 520.0f) ? "P-V LOOP (CYL #1)" : "P-V THERMODYNAMIC LOOP (CYL #1)";
        char stats[96];
        std::snprintf(stats, sizeof(stats), "IMEP %.1fb | BMEP %.1fb | VE %.0f%%", snap.imepBar, snap.bmepBar, snap.volEfficiency);
        float pvNeedW = (static_cast<float>(std::strlen(pvTitle)) * 0.94f + static_cast<float>(std::strlen(stats)) * 0.84f) * ProceduralFontAtlas::BASE_CHAR_W;
        float pvFit = std::clamp((pvR.w - 36.0f) / std::max(1.0f, pvNeedW), 0.58f, 1.0f);
        addText(pvR.x + 12.0f, pvR.y + 9.0f, pvTitle, 0.94f * pvFit, { 0.30f, 0.86f, 1.0f, 1.0f });
        addTextRight(pvR.x + pvR.w - 12.0f, pvR.y + 9.0f, stats, 0.84f * pvFit, { 0.68f, 0.84f, 0.96f, 1.0f });

        float px = pvR.x + 46.0f, py = pvR.y + 30.0f, pw = pvR.w - 60.0f, ph = pvR.h - 52.0f;
        for (int g = 0; g <= 4; ++g) addLine(px, py + ph * g / 4.0f, px + pw, py + ph * g / 4.0f, 1.0f, { 0.13f, 0.16f, 0.22f, 1.0f });

        float maxP = std::max(30.0f, static_cast<float>(snap.peakCylPressBar) * 1.15f);
        float minV = static_cast<float>(cfg.clearanceVol * 1e6 * 0.92);
        float maxV = static_cast<float>((cfg.clearanceVol + cfg.displacementCyl) * 1e6 * 1.02);
        auto mapPV = [&](float v, float p, float& ox, float& oy) {
            ox = px + std::clamp((v - minV) / std::max(maxV - minV, 1.0f), 0.0f, 1.0f) * pw;
            oy = py + ph - std::clamp(p / maxP, 0.0f, 1.0f) * ph;
        };
        for (int b = 0; b < TelemetrySnapshot::TRACE_BINS; ++b) {
            int bn = (b + 1) % TelemetrySnapshot::TRACE_BINS;
            float x0, y0, x1, y1; mapPV(snap.pvVolCC[b], snap.pvPressBar[b], x0, y0); mapPV(snap.pvVolCC[bn], snap.pvPressBar[bn], x1, y1);
            Color4 col = (b < 90) ? Color4{ 1.0f, 0.56f, 0.14f, 1.0f } : (b >= 270) ? Color4{ 0.28f, 0.86f, 1.0f, 1.0f } : Color4{ 0.45f, 0.56f, 0.72f, 0.85f };
            addLine(x0, y0, x1, y1, 2.2f, col);
        }
        char lb[24]; std::snprintf(lb, sizeof(lb), "%.0fb", maxP);
        addTextRight(px - 6.0f, py, lb, 0.86f, { 0.64f, 0.70f, 0.80f, 1.0f });
        addTextRight(px - 6.0f, py + ph - 10.0f, "0b", 0.86f, { 0.64f, 0.70f, 0.80f, 1.0f });
        std::snprintf(lb, sizeof(lb), "%.0fcc (TDC)", cfg.clearanceVol * 1e6); addText(px, py + ph + 6.0f, lb, 0.84f, { 0.60f, 0.68f, 0.78f, 1.0f });
        std::snprintf(lb, sizeof(lb), "%.0fcc (BDC)", (cfg.clearanceVol + cfg.displacementCyl) * 1e6); addTextRight(px + pw, py + ph + 6.0f, lb, 0.84f, { 0.60f, 0.68f, 0.78f, 1.0f });

        // Bottom: Spacious All-Cylinder P-Theta Trace
        UiRect ptR{ r.x, r.y + halfH + gap, r.w, halfH };
        addCard(ptR, { 0.045f, 0.054f, 0.072f, 1.0f });
        const char* ptTitle = (ptR.w < 540.0f) ? "CYL PRESSURE VS CA" : "CYLINDER PRESSURE VS CRANK ANGLE";
        std::snprintf(stats, sizeof(stats), "PMAX %.0fb | %s", snap.peakCylPressBar, cfg.firingOrderStr);
        float ptNeedW = (static_cast<float>(std::strlen(ptTitle)) * 0.92f + static_cast<float>(std::strlen(stats)) * 0.82f) * ProceduralFontAtlas::BASE_CHAR_W;
        float ptFit = std::clamp((ptR.w - 36.0f) / std::max(1.0f, ptNeedW), 0.54f, 1.0f);
        addText(ptR.x + 12.0f, ptR.y + 9.0f, ptTitle, 0.92f * ptFit, accent);
        addTextRight(ptR.x + ptR.w - 12.0f, ptR.y + 9.0f, stats, 0.82f * ptFit, { 1.0f, 0.72f, 0.36f, 1.0f });

        px = ptR.x + 46.0f; py = ptR.y + 30.0f; pw = ptR.w - 60.0f; ph = ptR.h - 52.0f;
        static constexpr Color4 cCols[MAX_CYLINDERS] = {
            { 1.00f, 0.80f, 0.16f, 1.0f }, { 0.28f, 0.86f, 1.00f, 0.9f }, { 0.36f, 0.94f, 0.56f, 0.9f },
            { 1.00f, 0.44f, 0.20f, 0.9f }, { 0.86f, 0.48f, 1.00f, 0.9f }, { 1.00f, 0.34f, 0.60f, 0.9f },
            { 0.52f, 0.72f, 1.00f, 0.9f }, { 0.96f, 0.92f, 0.44f, 0.9f }, { 0.62f, 0.98f, 0.26f, 0.9f },
            { 0.24f, 0.94f, 0.84f, 0.9f }, { 1.00f, 0.62f, 0.36f, 0.9f }, { 0.76f, 0.64f, 1.00f, 0.9f }
        };
        for (int c = 0; c < cfg.numCylinders; ++c) {
            int shift = static_cast<int>(cfg.firingOffsetDeg[c] * 0.5);
            for (int b = 0; b < TelemetrySnapshot::TRACE_BINS - 2; b += 2) {
                int s0 = (b - shift + TelemetrySnapshot::TRACE_BINS) % TelemetrySnapshot::TRACE_BINS;
                int s1 = (b + 2 - shift + TelemetrySnapshot::TRACE_BINS) % TelemetrySnapshot::TRACE_BINS;
                float x0 = px + (b / 360.0f) * pw, x1 = px + ((b + 2) / 360.0f) * pw;
                float y0 = py + ph - std::clamp(snap.pThetaBar[c][s0] / maxP, 0.0f, 1.0f) * ph;
                float y1 = py + ph - std::clamp(snap.pThetaBar[c][s1] / maxP, 0.0f, 1.0f) * ph;
                addLine(x0, y0, x1, y1, (c == 0) ? 2.2f : 1.5f, cCols[c]);
            }
        }
        float curX = px + static_cast<float>(snap.crankAngleRad / FOUR_PI) * pw;
        addLine(curX, py, curX, py + ph, 1.5f, { 1, 1, 1, 0.75f });
        addText(px, py + ph + 6.0f, "0~", 0.84f, { 0.60f, 0.68f, 0.78f, 1.0f });
        addTextCentered(px + pw * 0.5f, py + ph + 6.0f, "360~", 0.84f, { 0.60f, 0.68f, 0.78f, 1.0f });
        addTextRight(px + pw, py + ph + 6.0f, "720~ CA", 0.84f, { 0.60f, 0.68f, 0.78f, 1.0f });
    }

    // --- Tab 3: SOUND & ENVIRONMENT (Oscilloscope + FFT + Mic/Exhaust/Boost + Live ISA Atmosphere!) ---
    void drawTabSound(UiRect r, const TelemetrySnapshot& snap, const SimControls& ctrl,
                      const EngineConfig& cfg, Color4 accent) {
        float gap = 10.0f;
        bool tight = (r.h < 460.0f);
        float micBtnH = tight ? 26.0f : 30.0f;
        float exhBtnH = tight ? 28.0f : 34.0f;
        float envSlH  = tight ? 26.0f : 30.0f;
        float controlsH = (16.0f + micBtnH * 2.0f + 6.0f + 10.0f)
                        + (16.0f + exhBtnH + 10.0f)
                        + (20.0f + envSlH * 2.0f + 6.0f);
        float topH = std::max(108.0f, r.h - controlsH - gap);

        // Top: Spacious Waveform & FFT
        UiRect scopeCard{ r.x, r.y, r.w, topH };
        addCard(scopeCard, { 0.045f, 0.054f, 0.072f, 1.0f });
        double fundHz = (cfg.numCylinders * 0.5) * (snap.rpm / 60.0);
        char hdr[80];
        std::snprintf(hdr, sizeof(hdr), "REAL-TIME 48 KHZ SOUND   |   %.1fX FIRING NOTE: %.1f HZ", cfg.numCylinders * 0.5, fundHz);
        addText(scopeCard.x + 12.0f, scopeCard.y + 8.0f, hdr, 0.90f, { 0.36f, 0.96f, 0.64f, 1.0f });

        float innerH = (topH - 38.0f) * 0.5f;
        drawWaveformMini({ scopeCard.x + 12.0f, scopeCard.y + 26.0f, scopeCard.w - 24.0f, std::max(28.0f, innerH - 3.0f) });
        drawFftMini({ scopeCard.x + 12.0f, scopeCard.y + 29.0f + innerH, scopeCard.w - 24.0f, std::max(28.0f, innerH - 3.0f) }, snap, cfg);

        // Middle: Clean Plain-English Audio & Tuning Selectors
        float cy = r.y + topH + gap;
        addText(r.x, cy, "MICROPHONE POSITION [M]", 0.90f, { 0.74f, 0.82f, 0.92f, 1.0f });
        cy += 16.0f;
        float b2 = (r.w - 10.0f) * 0.5f;
        Color4 micCol{ 0.28f, 0.92f, 0.64f, 1.0f };
        addButton({ r.x,           cy, b2, micBtnH }, "BEHIND EXHAUST", UiActionId::MicExhaust,   ctrl.micPos == MicPosition::RearExhaust,   micCol, 0.92f);
        addButton({ r.x + b2 + 10, cy, b2, micBtnH }, "DRIVER SEAT",    UiActionId::MicCockpit,   ctrl.micPos == MicPosition::DriverCockpit, micCol, 0.92f);
        cy += micBtnH + 6.0f;
        addButton({ r.x,           cy, b2, micBtnH }, "ENGINE BAY",     UiActionId::MicEngineBay, ctrl.micPos == MicPosition::EngineBayITB,  micCol, 0.92f);
        addButton({ r.x + b2 + 10, cy, b2, micBtnH }, "DYNO ROOM",      UiActionId::MicDynoCell,  ctrl.micPos == MicPosition::DynoCell,      micCol, 0.92f);
        cy += micBtnH + 10.0f;

        if (cfg.hasSupercharger) {
            addText(r.x, cy, "SUPERCHARGER PULLEY [X]", 0.90f, accent);
            cy += 16.0f;
            addButton({ r.x,           cy, b2, exhBtnH }, "STOCK (11.6 PSI)",  UiActionId::BoostStock, !ctrl.highBoostMode, { 0.35f, 0.82f, 1.0f, 1.0f }, 0.92f);
            addButton({ r.x + b2 + 10, cy, b2, exhBtnH }, "REDEYE (14.9 PSI)", UiActionId::BoostHigh,   ctrl.highBoostMode, accent, 0.92f);
        } else if (cfg.hasTurbo) {
            addText(r.x, cy, "TWIN-TURBO BOOST MAP [X]", 0.90f, { 1.0f, 0.64f, 0.32f, 1.0f });
            cy += 16.0f;
            addButton({ r.x,           cy, b2, exhBtnH }, "STOCK (0.78 BAR)",    UiActionId::BoostStock, !ctrl.highBoostMode, { 0.35f, 0.82f, 1.0f, 1.0f }, 0.92f);
            addButton({ r.x + b2 + 10, cy, b2, exhBtnH }, "STAGE-2 (1.28 BAR)",  UiActionId::BoostHigh,   ctrl.highBoostMode, { 1.0f, 0.34f, 0.16f, 1.0f }, 0.92f);
        } else if (cfg.hasActiveExhaust) {
            addText(r.x, cy, "SPORT EXHAUST VALVE [X]", 0.90f, { 1.0f, 0.68f, 0.30f, 1.0f });
            cy += 16.0f;
            float b3 = (r.w - 16.0f) / 3.0f;
            addButton({ r.x,                 cy, b3, exhBtnH }, "AUTO",        UiActionId::PseAuto,  ctrl.exhMode == ExhaustValveMode::AutoDME,    accent, 0.94f);
            addButton({ r.x + b3 + 8.0f,     cy, b3, exhBtnH }, "LOUD / OPEN", UiActionId::PseOpen,  ctrl.exhMode == ExhaustValveMode::ForceOpen,  { 1.0f, 0.36f, 0.16f, 1.0f }, 0.94f);
            addButton({ r.x + (b3 + 8.0f)*2, cy, b3, exhBtnH }, "QUIET",       UiActionId::PseClose, ctrl.exhMode == ExhaustValveMode::ForceClose, { 0.36f, 0.78f, 1.0f, 1.0f }, 0.94f);
        } else {
            addText(r.x, cy, "EXHAUST ARCHITECTURE", 0.90f, { 0.65f, 0.75f, 0.88f, 1.0f });
            cy += 16.0f;
            const char* fixLbl = (cfg.fixedExhaustValveOpen > 0.5f) ? "FIXED FREE-FLOW SPORT CANISTERS" : "FIXED OEM BAFFLED SILENCER";
            addButton({ r.x, cy, r.w, exhBtnH }, fixLbl, UiActionId::None, false, { 0.36f, 0.78f, 1.0f, 1.0f }, 0.88f);
        }
        cy += exhBtnH + 10.0f;

        // Bottom: Live Atmospheric & Road-Grade Controls (wired directly to EnvironmentState!)
        addText(r.x, cy + 2.0f, "ENVIRONMENT (ATMOSPHERE & ROAD GRADE)", 0.88f, { 0.58f, 0.84f, 1.0f, 1.0f });
        addButton({ r.x + r.w - 86.0f, cy - 2.0f, 86.0f, 18.0f }, "ISA RESET", UiActionId::ResetEnvironment, false, { 0.36f, 0.78f, 1.0f, 1.0f }, 0.74f);
        cy += 20.0f;

        char eStr[32];
        float alt01  = static_cast<float>(std::clamp(ctrl.envAltitudeM / 4000.0, 0.0, 1.0));
        float tmp01  = static_cast<float>(std::clamp((ctrl.envAmbientTempC + 10.0) / 55.0, 0.0, 1.0));
        float hum01  = static_cast<float>(std::clamp((ctrl.envHumidityPct - 10.0) / 85.0, 0.0, 1.0));
        float grd01  = static_cast<float>(std::clamp((ctrl.envRoadGradePct + 10.0) / 22.0, 0.0, 1.0));

        std::snprintf(eStr, sizeof(eStr), "%.0f M", ctrl.envAltitudeM);
        addSlider({ r.x,           cy, b2, envSlH }, "ALTITUDE", alt01, eStr, UiSliderId::EnvAltitude, { 0.36f, 0.78f, 1.00f, 1.0f }, 0.86f);
        std::snprintf(eStr, sizeof(eStr), "%+.0f C", ctrl.envAmbientTempC);
        addSlider({ r.x + b2 + 10, cy, b2, envSlH }, "AMBIENT",  tmp01, eStr, UiSliderId::EnvTemp,     { 0.98f, 0.62f, 0.24f, 1.0f }, 0.86f);
        cy += envSlH + 6.0f;

        std::snprintf(eStr, sizeof(eStr), "%.0f%% RH", ctrl.envHumidityPct);
        addSlider({ r.x,           cy, b2, envSlH }, "HUMIDITY", hum01, eStr, UiSliderId::EnvHumidity, { 0.30f, 0.88f, 0.74f, 1.0f }, 0.86f);
        std::snprintf(eStr, sizeof(eStr), "%+.1f%%", ctrl.envRoadGradePct);
        addSlider({ r.x + b2 + 10, cy, b2, envSlH }, "GRADE",    grd01, eStr, UiSliderId::EnvGrade,    { 0.78f, 0.56f, 1.00f, 1.0f }, 0.86f);
    }

    void drawWaveformMini(UiRect r) {
        addRect(r.x, r.y, r.w, r.h, { 0.032f, 0.038f, 0.052f, 1.0f });
        addLine(r.x, r.y + r.h * 0.5f, r.x + r.w, r.y + r.h * 0.5f, 1.0f, { 0.14f, 0.18f, 0.24f, 1.0f });
        int trig = 512;
        float peakW = 0.05f;
        for (int i = 512; i < 1200; ++i) peakW = std::max(peakW, std::abs(scopeMono[i]));
        for (int i = 512; i < 1200; ++i) { if (scopeMono[i - 1] <= 0.0f && scopeMono[i] > 0.0f) { trig = i; break; } }
        float gain = std::clamp(0.75f / peakW, 1.0f, 10.0f);
        constexpr int N = 260;
        for (int i = 0; i < N - 1; ++i) {
            float x0 = r.x + (i / static_cast<float>(N - 1)) * r.w;
            float x1 = r.x + ((i + 1) / static_cast<float>(N - 1)) * r.w;
            float y0 = r.y + r.h * (0.5f - 0.44f * std::clamp(scopeMono[trig + i] * gain, -1.0f, 1.0f));
            float y1 = r.y + r.h * (0.5f - 0.44f * std::clamp(scopeMono[trig + i + 1] * gain, -1.0f, 1.0f));
            addLine(x0, y0, x1, y1, 1.7f, { 0.30f, 0.96f, 0.64f, 1.0f });
        }
    }

    void drawFftMini(UiRect r, const TelemetrySnapshot& snap, const EngineConfig& cfg) {
        addRect(r.x, r.y, r.w, r.h, { 0.032f, 0.038f, 0.052f, 1.0f });
        const float fMinLog = std::log10(30.0f), fMaxLog = std::log10(12000.0f);
        auto freqX = [&](float hz) -> float {
            return r.x + ((std::log10(std::clamp(hz, 30.0f, 12000.0f)) - fMinLog) / (fMaxLog - fMinLog)) * r.w;
        };
        float ord = cfg.numCylinders * 0.5f;
        float f1 = static_cast<float>(ord * snap.rpm / 60.0);
        if (f1 >= 30.0f && f1 <= 12000.0f) {
            float x1 = freqX(f1);
            addLine(x1, r.y, x1, r.y + r.h, 1.4f, { 0.98f, 0.80f, 0.14f, 0.70f });
            char m[10]; std::snprintf(m, sizeof(m), (cfg.numCylinders & 1) ? "%.1fX" : "%.0fX", ord);
            addText(x1 + 3.0f, r.y + 3.0f, m, 0.82f, { 0.98f, 0.80f, 0.14f, 1.0f });
        }
        constexpr int BINS = 64;
        for (int b = 0; b < BINS; ++b) {
            float t0 = b / static_cast<float>(BINS), t1 = (b + 1) / static_cast<float>(BINS);
            float hz0 = std::pow(10.0f, fMinLog + t0 * (fMaxLog - fMinLog));
            float hz1 = std::pow(10.0f, fMinLog + t1 * (fMaxLog - fMinLog));
            int k0 = std::clamp(static_cast<int>(hz0 * 2048.0f / 48000.0f), 1, 1022);
            int k1 = std::clamp(static_cast<int>(hz1 * 2048.0f / 48000.0f), k0, 1023);
            float mx = -96.0f; for (int k = k0; k <= k1; ++k) mx = std::max(mx, fftSmooth[k]);
            float norm = std::clamp((mx + 84.0f) / 76.0f, 0.0f, 1.0f);
            float bh = norm * r.h;
            addRect(r.x + t0 * r.w, r.y + r.h - bh, std::max(2.0f, r.w / BINS - 1.0f), bh,
                    { 0.16f + 0.84f * norm, 0.90f - 0.35f * norm, 0.56f * (1.0f - norm), 0.84f });
        }
    }

    // ========================================================================
    // 4. CLEAN, SPACIOUS BOTTOM DRIVER CONSOLE
    // ========================================================================
    void drawBottomDriverConsole(UiRect r, const TelemetrySnapshot& snap, const SimControls& ctrl,
                                 const EngineConfig& cfg, Color4 accent) {
        addCard(r);

        // --- LEFT: Big Auto-Scaled Analog Tachometer (10k GT3 / 8k Supra / 12k Hayabusa!) ---
        float tachDiam = std::min(r.h - 22.0f, 212.0f);
        float tachR = tachDiam * 0.5f;
        float tcx = r.x + tachR + 28.0f;
        float tcy = r.y + r.h * 0.54f;

        double effRed = (snap.redlineRpm > 0.0) ? snap.redlineRpm : cfg.redlineRpm;
        // Progressive Shift Lights
        constexpr int NUM_LEDS = 10;
        float ledSpan = tachR * 1.45f;
        for (int i = 0; i < NUM_LEDS; ++i) {
            float lx = tcx - ledSpan * 0.5f + (i / static_cast<float>(NUM_LEDS - 1)) * ledSpan;
            double thresh = effRed * (0.74 + 0.024 * i);
            bool lit = snap.rpm >= thresh;
            if (snap.rpm >= effRed * 0.985 && std::sin(animTime * 28.0f) < 0.0f) lit = false;
            Color4 onC = (i < 4) ? Color4{ 0.18f, 0.94f, 0.36f, 1.0f } : (i < 7) ? Color4{ 0.98f, 0.78f, 0.10f, 1.0f }
                       : (i < 9) ? Color4{ 1.00f, 0.22f, 0.18f, 1.0f } : Color4{ 0.25f, 0.78f, 1.00f, 1.0f };
            addCircle(lx, r.y + 12.0f, 4.4f, lit ? onC : Color4{ 0.16f, 0.18f, 0.24f, 1.0f }, 12);
        }

        addCircle(tcx, tcy, tachR, { 0.22f, 0.26f, 0.34f, 1.0f }, 56, 1.0f);
        addCircle(tcx, tcy, tachR - 4.0f, { 0.045f, 0.052f, 0.068f, 1.0f }, 56);

        const float startAng = static_cast<float>(135.0 * DEG2RAD);
        const float sweepAng = static_cast<float>(270.0 * DEG2RAD);
        auto rpmToAng = [&](double rpm) -> float {
            return startAng + static_cast<float>(std::clamp(rpm / cfg.tachMaxRpm, 0.0, 1.0)) * sweepAng;
        };

        addRingArc(tcx, tcy, tachR - 14.0f, tachR - 7.0f, rpmToAng(0.0), rpmToAng(effRed * 0.92), { 0.20f, 0.24f, 0.32f, 1.0f }, 36);
        addRingArc(tcx, tcy, tachR - 15.0f, tachR - 7.0f, rpmToAng(effRed * 0.92), rpmToAng(effRed), accent, 12);
        addRingArc(tcx, tcy, tachR - 16.0f, tachR - 6.0f, rpmToAng(effRed), rpmToAng(cfg.tachMaxRpm), { 1.0f, 0.20f, 0.16f, 1.0f }, 14);

        int maxK = static_cast<int>(std::round(cfg.tachMaxRpm / 1000.0));
        for (int k = 0; k <= maxK; ++k) {
            float ang = rpmToAng(k * 1000.0);
            float ca = std::cos(ang), sa = std::sin(ang);
            bool inRed = (k * 1000.0 >= effRed);
            Color4 tc = inRed ? Color4{ 1.0f, 0.28f, 0.22f, 1.0f } : Color4{ 0.90f, 0.93f, 0.98f, 1.0f };
            addLine(tcx + ca * (tachR - 17.0f), tcy + sa * (tachR - 17.0f), tcx + ca * (tachR - 7.0f), tcy + sa * (tachR - 7.0f), 2.2f, tc);
            char num[4]; std::snprintf(num, sizeof(num), "%d", k);
            addTextCentered(tcx + ca * (tachR - 29.0f), tcy + sa * (tachR - 29.0f) - 5.0f, num, 0.95f, tc);
        }

        char rpmTxt[16]; std::snprintf(rpmTxt, sizeof(rpmTxt), "%5.0f", snap.rpm);
        addTextCentered(tcx, tcy - 26.0f, cfg.shortName, 0.80f, accent);
        addTextCentered(tcx, tcy + 14.0f, rpmTxt, 1.48f, { 0.96f, 0.98f, 1.0f, 1.0f });
        char gearTxt[8]; if (snap.gear == 0) std::snprintf(gearTxt, sizeof(gearTxt), "N"); else std::snprintf(gearTxt, sizeof(gearTxt), "%d", snap.gear);
        addTextCentered(tcx, tcy + 36.0f, gearTxt, 1.90f, snap.revLimiterActive ? Color4{ 1.0f, 0.22f, 0.18f, 1.0f } : accent);
        char spdTxt[24]; std::snprintf(spdTxt, sizeof(spdTxt), "%.0f KM/H", snap.vehicleSpeedKmh);
        addTextCentered(tcx, tcy + 62.0f, spdTxt, 0.95f, { 0.62f, 0.88f, 1.0f, 1.0f });

        float nAng = rpmToAng(snap.rpm);
        addLine(tcx - std::cos(nAng) * 14.0f, tcy - std::sin(nAng) * 14.0f,
                tcx + std::cos(nAng) * (tachR - 12.0f), tcy + std::sin(nAng) * (tachR - 12.0f), 3.4f, accent);
        addCircle(tcx, tcy, 8.0f, { 0.18f, 0.20f, 0.26f, 1.0f }, 16);
        addCircle(tcx, tcy, 3.8f, accent, 12);

        // --- CENTER: Big Friendly Interactive Pedals & Drive Mode Strip ---
        float midX = tcx + tachR + 32.0f;
        float rightW = std::clamp(r.w * 0.25f, 300.0f, 400.0f);
        float midW = (r.x + r.w - rightW - 28.0f) - midX;
        float cy = r.y + 18.0f;

        // Row 1: Authentic 3-Pedal Interactive Strip (CLUTCH [C/SHIFT] | BRAKE [S] | THROTTLE [W/SPACE])
        // In AutoDrive mode, displays live computer-driven clutch/brake/throttle pedal choreography!
        bool showAutoPedals = (ctrl.simMode == SimMode::AutoDrive);
        double dispClutch   = showAutoPedals ? snap.clutchPos   : ctrl.clutch;
        double dispBrake    = showAutoPedals ? snap.brakeCmd    : ctrl.brake;
        double dispThrottle = showAutoPedals ? snap.throttleCmd : ctrl.throttle;

        float cluW = midW * 0.27f, brkW = midW * 0.22f, thrW = midW - cluW - brkW - 20.0f;
        char vStr[24];
        std::snprintf(vStr, sizeof(vStr), "%3.0f%%", dispClutch * 100.0);
        Color4 cluCol = (dispClutch >= 0.55) ? Color4{ 0.36f, 0.78f, 1.00f, 1.0f } : Color4{ 0.44f, 0.50f, 0.96f, 1.0f };
        const char* cluLbl = showAutoPedals ? (cluW < 135.0f ? "AUTO CLU" : "AUTO CLUTCH")
                                            : (cluW < 155.0f ? "CLUTCH [C]" : "CLUTCH [C/SHIFT]");
        addSlider({ midX, cy, cluW, 44.0f }, cluLbl, static_cast<float>(dispClutch), vStr,
                  UiSliderId::Clutch, cluCol, 1.00f);
        std::snprintf(vStr, sizeof(vStr), "%3.0f%%", dispBrake * 100.0);
        const char* brkLbl = showAutoPedals ? (brkW < 125.0f ? "AUTO BRK" : "AUTO BRAKE") : "BRAKE [S]";
        addSlider({ midX + cluW + 10.0f, cy, brkW, 44.0f }, brkLbl, static_cast<float>(dispBrake), vStr,
                  UiSliderId::Brake, { 0.98f, 0.28f, 0.24f, 1.0f }, 1.00f);
        char thrTxt[32];
        double pltPct = std::clamp(snap.throttleActual, 0.0, 1.0) * 100.0;
        double pedPct = std::clamp(dispThrottle, 0.0, 1.0) * 100.0;
        bool narrowThr = (thrW < 275.0f);
        if (std::abs(dispThrottle - snap.throttleActual) > 0.035) {
            if (narrowThr) std::snprintf(thrTxt, sizeof(thrTxt), "%.0f/%.0f%%", pedPct, pltPct);
            else           std::snprintf(thrTxt, sizeof(thrTxt), "PED %3.0f%% / PLT %2.0f%%", pedPct, pltPct);
        } else {
            if (narrowThr) std::snprintf(thrTxt, sizeof(thrTxt), "%3.0f%% %s", pedPct, cfg.isDriveByWire ? "DBW" : "CBL");
            else           std::snprintf(thrTxt, sizeof(thrTxt), "%3.0f%% [%s]", pedPct, cfg.isDriveByWire ? "DBW" : "CABLE");
        }
        const char* thrLbl = showAutoPedals ? (narrowThr ? "AUTO THR" : "AUTO THROTTLE")
                                            : (narrowThr ? "THR [W]" : "THROTTLE [W/SPC]");
        addSlider({ midX + cluW + brkW + 20.0f, cy, thrW, 44.0f }, thrLbl,
                  static_cast<float>(dispThrottle), thrTxt,
                  UiSliderId::Throttle, { 0.18f, 0.88f, 0.44f, 1.0f }, 0.98f, static_cast<float>(snap.throttleActual));
        cy += 58.0f;

        // Row 2: Clean 4-Mode Drive Selector
        float mW = (midW - 30.0f) * 0.25f;
        char driveLbl[20];
        std::snprintf(driveLbl, sizeof(driveLbl), "DRIVE %d-SPD", cfg.numGears);
        addButton({ midX,                  cy, mW, 38.0f }, "FREE REV",   UiActionId::ModeFreeRev,   ctrl.simMode == SimMode::FreeRev,    accent, 0.96f);
        addButton({ midX + (mW + 10.0f)*1, cy, mW, 38.0f }, driveLbl,     UiActionId::ModeRoad,      ctrl.simMode == SimMode::RoadManual, accent, 0.96f);
        addButton({ midX + (mW + 10.0f)*2, cy, mW, 38.0f }, "AUTO DRIVE", UiActionId::ModeAutoDrive, ctrl.simMode == SimMode::AutoDrive,  accent, 0.96f);
        addButton({ midX + (mW + 10.0f)*3, cy, mW, 38.0f }, "DYNO HOLD",  UiActionId::ModeDynoHold,  ctrl.simMode == SimMode::DynoHold,   accent, 0.96f);
        cy += 52.0f;

        // Row 3: Contextual Clean Control Row (Zero clutter!)
        if (ctrl.simMode == SimMode::RoadManual) {
            float gw = (midW - 24.0f) * 0.25f;
            addButton({ midX,                 cy, gw, 38.0f }, "< SHIFT DN [Q]", UiActionId::GearDown, false, accent, 0.94f);
            addButton({ midX + (gw + 8.0f)*1, cy, gw, 38.0f }, "SHIFT UP [E] >", UiActionId::GearUp,   false, accent, 0.94f);
            const char* cluModeLbl = cfg.gearbox.hasAutomatedClutch
                ? "ISR: PADDLE AUTO"
                : (ctrl.manualClutchRequired ? "CLUTCH: MANUAL" : "CLUTCH: AUTO");
            addButton({ midX + (gw + 8.0f)*2, cy, gw, 38.0f }, cluModeLbl, UiActionId::ToggleClutchMode,
                      cfg.gearbox.hasAutomatedClutch || ctrl.manualClutchRequired, { 0.44f, 0.56f, 1.0f, 1.0f }, 0.92f);
            char fdLbl[32];
            std::snprintf(fdLbl, sizeof(fdLbl), "DIFF: %.2f [G]", ctrl.shortFinalDrive ? cfg.finalDriveAlt : cfg.finalDriveStd);
            addButton({ midX + (gw + 8.0f)*3, cy, gw, 38.0f }, fdLbl, UiActionId::ToggleFinalDrive, ctrl.shortFinalDrive, { 0.38f, 0.80f, 1.0f, 1.0f }, 0.92f);

            // Live Clutch Status / Synchro Grind Feedback Banner right below Row 3
            if (snap.shiftGrindLevel > 0.05f) {
                addTextCentered(midX + midW * 0.5f, cy + 43.0f,
                                "SYNCHRO GRIND! HOLD CLUTCH [C / SHIFT] OR DRAG CLUTCH PEDAL TO SHIFT GEARS",
                                0.88f, { 1.00f, 0.42f, 0.22f, 1.0f });
            } else if (cfg.gearbox.hasAutomatedClutch) {
                addTextCentered(midX + midW * 0.5f, cy + 43.0f,
                                "GRAZIANO 7-SPD ISR - PRESS [E / Q / 1-7] FOR CLUTCHLESS 50MS PADDLE SHIFTS",
                                0.82f, { 0.36f, 0.92f, 0.72f, 1.0f });
            } else if (ctrl.manualClutchRequired) {
                char hintBuf[112];
                if (ctrl.clutch >= 0.55) {
                    std::snprintf(hintBuf, sizeof(hintBuf), "CLUTCH DISENGAGED - PRESS [E/Q/1-%d] TO SHIFT GEARS, THEN RELEASE TO LAUNCH", cfg.numGears);
                } else if (cfg.gearbox.hasQuickshifter) {
                    std::snprintf(hintBuf, sizeof(hintBuf), "HOLD [C/SHIFT] FOR N->1 LAUNCH  |  S.I.R.S. QUICKSHIFTER ACTIVE ROLLING [E/Q]");
                } else {
                    std::snprintf(hintBuf, sizeof(hintBuf), "HOLD [C/SHIFT] OR DRAG CLUTCH >55%% TO SHIFT GEARS (OR CLICK CLUTCH: AUTO)");
                }
                addTextCentered(midX + midW * 0.5f, cy + 43.0f, hintBuf, 0.82f,
                                (ctrl.clutch >= 0.55) ? Color4{ 0.36f, 0.92f, 0.72f, 1.0f } : Color4{ 0.62f, 0.70f, 0.82f, 1.0f });
            }
        } else if (ctrl.simMode == SimMode::AutoDrive) {
            float btnW = (midW - 10.0f) * 0.68f;
            float diffW = midW - btnW - 10.0f;
            if (snap.autoDriveRunning) {
                addButton({ midX, cy, btnW, 38.0f }, "STOP & DOWNSHIFT TO NEUTRAL [ENTER]", UiActionId::StopAutoDrive,
                          true, { 1.00f, 0.44f, 0.18f, 1.0f }, 0.96f);
            } else {
                char startLbl[64];
                std::snprintf(startLbl, sizeof(startLbl), "START AUTO DRIVE  (N -> %d -> HOLD -> N) [ENTER]", cfg.numGears);
                addButton({ midX, cy, btnW, 38.0f }, startLbl, UiActionId::StartAutoDrive,
                          false, { 0.22f, 0.94f, 0.52f, 1.0f }, 0.94f);
            }
            char fdLbl[32];
            std::snprintf(fdLbl, sizeof(fdLbl), "DIFF: %.2f [G]", ctrl.shortFinalDrive ? cfg.finalDriveAlt : cfg.finalDriveStd);
            addButton({ midX + btnW + 10.0f, cy, diffW, 38.0f }, fdLbl, UiActionId::ToggleFinalDrive, ctrl.shortFinalDrive, { 0.38f, 0.80f, 1.0f, 1.0f }, 0.92f);

            // Live Auto Drive Phase Telemetry Banner
            char stBuf[112];
            Color4 stCol{ 0.64f, 0.74f, 0.86f, 1.0f };
            switch (snap.autoDrivePhase) {
                case AutoDrivePhase::ColdOff:
                    std::snprintf(stBuf, sizeof(stBuf), "STEP 1: ENGINE OFF (0 RPM) - PREPARING KEY IGNITION");
                    stCol = { 0.72f, 0.78f, 0.88f, 1.0f };
                    break;
                case AutoDrivePhase::IgnitionOn:
                    std::snprintf(stBuf, sizeof(stBuf), "STEP 2: IGNITION ON - FUEL PUMP & ECU PRIMING (0 RPM)");
                    stCol = { 0.24f, 0.94f, 0.52f, 1.0f };
                    break;
                case AutoDrivePhase::Cranking:
                    std::snprintf(stBuf, sizeof(stBuf), "STEP 3: HOLDING 12V STARTER - CRANKING ENGINE PAST COMPRESSION...");
                    stCol = { 0.98f, 0.76f, 0.16f, 1.0f };
                    break;
                case AutoDrivePhase::WarmIdle:
                    std::snprintf(stBuf, sizeof(stBuf), "STEP 4: ENGINE FIRED UP! WARMING & SETTLING AT NEUTRAL IDLE...");
                    stCol = { 0.36f, 0.92f, 0.72f, 1.0f };
                    break;
                case AutoDrivePhase::NeutralRev:
                    std::snprintf(stBuf, sizeof(stBuf), "STEP 5: NEUTRAL REV SHOWCASE - BLIPPING THROTTLE & LIFT-OFF DECEL");
                    stCol = { 1.00f, 0.68f, 0.18f, 1.0f };
                    break;
                case AutoDrivePhase::PostRevIdle:
                    std::snprintf(stBuf, sizeof(stBuf), "STEP 6: SETTLING BACK AT NEUTRAL IDLE BEFORE LAUNCH...");
                    stCol = { 0.36f, 0.92f, 0.72f, 1.0f };
                    break;
                case AutoDrivePhase::LaunchPrep:
                    std::snprintf(stBuf, sizeof(stBuf), "LAUNCH PREP - CLUTCH IN, SELECTING 1ST GEAR & BUILDING LAUNCH RPM");
                    stCol = { 0.98f, 0.80f, 0.18f, 1.0f };
                    break;
                case AutoDrivePhase::Launching:
                    std::snprintf(stBuf, sizeof(stBuf), "LAUNCHING - PROGRESSIVE CLUTCH BITE SLIP IN 1ST GEAR");
                    stCol = { 0.24f, 0.94f, 0.56f, 1.0f };
                    break;
                case AutoDrivePhase::Accelerating:
                    std::snprintf(stBuf, sizeof(stBuf), "FULL THROTTLE PULL - GEAR %d / %d  (%.0f KM/H)  AUTO SHIFTING UP", snap.gear, cfg.numGears, snap.vehicleSpeedKmh);
                    stCol = { 0.24f, 0.94f, 0.56f, 1.0f };
                    break;
                case AutoDrivePhase::ShiftUp:
                    std::snprintf(stBuf, sizeof(stBuf), "UPSHIFTING -> GEAR %d  (CLUTCH IN + THROTTLE LIFT + SHIFT FORK)", snap.gear);
                    stCol = { 0.36f, 0.82f, 1.00f, 1.0f };
                    break;
                case AutoDrivePhase::TopGearHold:
                    std::snprintf(stBuf, sizeof(stBuf), "TOP GEAR (%d) HOLD @ %.0f KM/H  -  %.1fS REMAINING BEFORE DOWNSHIFTS", cfg.numGears, snap.vehicleSpeedKmh, snap.autoDriveHoldRemainSec);
                    stCol = accent;
                    break;
                case AutoDrivePhase::Braking:
                    std::snprintf(stBuf, sizeof(stBuf), "BRAKING & ENGINE DECEL - GEAR %d  (%.0f KM/H)  DOWNSHIFTING TO NEUTRAL", snap.gear, snap.vehicleSpeedKmh);
                    stCol = { 1.00f, 0.46f, 0.24f, 1.0f };
                    break;
                case AutoDrivePhase::ShiftDown:
                    std::snprintf(stBuf, sizeof(stBuf), "HEEL-TOE DOWNSHIFT -> GEAR %d  (CLUTCH + BRAKE + REV-MATCH BLIP)", snap.gear);
                    stCol = { 1.00f, 0.66f, 0.20f, 1.0f };
                    break;
                case AutoDrivePhase::Stopping:
                    std::snprintf(stBuf, sizeof(stBuf), "CLUTCH IN -> NEUTRAL  -  BRAKING SMOOTHLY TO 0 KM/H");
                    stCol = { 0.36f, 0.82f, 1.00f, 1.0f };
                    break;
                default:
                    if (snap.autoDriveCompleted) {
                        std::snprintf(stBuf, sizeof(stBuf), "AUTO DRIVE COMPLETE - IDLING IN NEUTRAL (CLICK START OR PRESS ENTER TO RUN AGAIN)");
                        stCol = { 0.36f, 0.92f, 0.72f, 1.0f };
                    } else {
                        std::snprintf(stBuf, sizeof(stBuf), "READY IN NEUTRAL - CLICK START FOR FULL N -> %d -> 4S HOLD -> N AUTO DRIVE", cfg.numGears);
                    }
                    break;
            }
            addTextCentered(midX + midW * 0.5f, cy + 43.0f, stBuf, 0.84f, stCol);
        } else if (ctrl.simMode == SimMode::DynoHold) {
            std::snprintf(vStr, sizeof(vStr), "%.0f RPM", ctrl.dynoHoldRpm);
            float t = static_cast<float>((ctrl.dynoHoldRpm - 1200.0) / std::max(effRed - 1200.0, 1000.0));
            addSlider({ midX, cy, midW, 38.0f }, "HOLD ENGINE SPEED AT TARGET RPM", t, vStr, UiSliderId::DynoRpm, accent, 1.02f);
        } else {
            addRect(midX, cy, midW, 38.0f, { 0.055f, 0.066f, 0.090f, 1.0f });
            addRectOutline(midX, cy, midW, 38.0f, 1.0f, { 0.16f, 0.20f, 0.28f, 1.0f });
            addTextCentered(midX + midW * 0.5f, cy + 13.0f,
                            "HOLD [SPACE] OR DRAG THROTTLE TO REV  |  CLICK [DYNO] TAB FOR AUTO PULL  |  SWITCH ENGINES AT TOP",
                            0.90f, { 0.72f, 0.80f, 0.90f, 1.0f });
        }

        // --- RIGHT: Clean 2x2 Quick Controls Grid ---
        float rx = r.x + r.w - rightW - 14.0f;
        float bw = (rightW - 10.0f) * 0.5f;
        float bh = 44.0f;
        float ry = r.y + 18.0f;

        bool dispIgn = (ctrl.simMode == SimMode::AutoDrive) ? snap.ignitionOn : ctrl.ignitionOn;
        bool dispStart = (ctrl.simMode == SimMode::AutoDrive) ? snap.starterActive : ctrl.starterHeld;
        addButton({ rx,           ry, bw, bh }, dispIgn ? "IGNITION: ON" : "IGNITION: OFF",
                  UiActionId::ToggleIgnition, dispIgn, { 0.22f, 0.94f, 0.48f, 1.0f }, 1.00f);
        addButton({ rx + bw + 10, ry, bw, bh }, dispStart ? "CRANKING..." : "HOLD STARTER [I]",
                  UiActionId::HoldStarter, dispStart, { 0.98f, 0.74f, 0.14f, 1.0f }, 0.98f);
        ry += bh + 12.0f;

        if (cfg.hasSupercharger) {
            addButton({ rx, ry, bw, bh }, ctrl.highBoostMode ? "SC: REDEYE 15P" : "SC: STOCK 12P",
                      UiActionId::CycleExhaustOrBoost, ctrl.highBoostMode, accent, 0.94f);
        } else if (cfg.hasTurbo) {
            addButton({ rx, ry, bw, bh }, ctrl.highBoostMode ? "BOOST: STAGE-2" : "BOOST: STOCK",
                      UiActionId::CycleExhaustOrBoost, ctrl.highBoostMode, { 1.0f, 0.34f, 0.16f, 1.0f }, 0.98f);
        } else if (cfg.hasActiveExhaust) {
            const char* eLbl = (ctrl.exhMode == ExhaustValveMode::ForceOpen) ? "EXHAUST: LOUD"
                             : (ctrl.exhMode == ExhaustValveMode::ForceClose) ? "EXHAUST: QUIET" : "EXHAUST: AUTO";
            addButton({ rx, ry, bw, bh }, eLbl, UiActionId::CycleExhaustOrBoost,
                      ctrl.exhMode == ExhaustValveMode::ForceOpen, { 1.0f, 0.44f, 0.16f, 1.0f }, 0.98f);
        } else {
            const char* eLbl = (cfg.fixedExhaustValveOpen > 0.5f) ? "EXH: FIXED OPEN" : "EXH: OEM BAFFLED";
            addButton({ rx, ry, bw, bh }, eLbl, UiActionId::None, false, { 0.36f, 0.78f, 1.0f, 1.0f }, 0.92f);
        }
        addButton({ rx + bw + 10, ry, bw, bh }, "RESET ENGINE", UiActionId::ResetEngine, false, accent, 0.98f);

        // Quick 1-line engine badge below 2x2 buttons
        ry += bh + 18.0f;
        char foot[64];
        std::snprintf(foot, sizeof(foot), "MIC: %s   |   [TAB] MODE  [V] ZOOM",
                      ctrl.micPos == MicPosition::RearExhaust ? "EXHAUST" :
                      ctrl.micPos == MicPosition::DriverCockpit ? "CABIN" :
                      ctrl.micPos == MicPosition::EngineBayITB ? "ENGINE BAY" : "DYNO ROOM");
        addTextCentered(rx + rightW * 0.5f, ry, foot, 0.88f, { 0.58f, 0.68f, 0.80f, 1.0f });
    }
};

} // namespace gt3
