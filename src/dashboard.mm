#import <Cocoa/Cocoa.h>
#import <MetalKit/MetalKit.h>
#include "capture.hpp"
#include "recording_path.hpp"
#include "imgui.h"
#include "imgui_impl_metal.h"
#include "imgui_impl_osx.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

using namespace xr;
namespace {
const ImVec4 teal{.29f, .86f, .76f, 1}, amber{.98f, .72f, .37f, 1}, dim{.58f, .65f, .71f, 1};
void status(const char *label, const std::string &message, bool live) {
    ImGui::TextColored(live ? teal : amber, "%s", label);
    ImGui::SameLine();
    ImGui::TextWrapped("%s", message.c_str());
}
constexpr ImU32 colors[]{IM_COL32(90, 214, 197, 255), IM_COL32(255, 181, 91, 255), IM_COL32(162, 157, 255, 255)};
constexpr ImGuiWindowFlags panelFlags = ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse;
constexpr ImU32 plotAccents[]{IM_COL32(132, 185, 246, 255), IM_COL32(243, 188, 126, 255),
                              IM_COL32(189, 161, 239, 255), IM_COL32(110, 211, 193, 255)};

ImFont *panelTitleFont = nullptr;

void loadDashboardFonts() {
    auto &io = ImGui::GetIO();
    // System Helvetica provides a regular and bold face. Rasterize at Retina resolution.
    NSString *path = @"/System/Library/Fonts/Helvetica.ttc";
    if (![NSFileManager.defaultManager isReadableFileAtPath:path]) return;
    ImFontConfig cfg;
    auto regular = io.Fonts->AddFontFromFileTTF(path.fileSystemRepresentation, 30, &cfg);
    if (!regular) return;
    regular->Scale = .5f;
    io.FontDefault = regular;
    cfg.FontNo = 1;
    panelTitleFont = io.Fonts->AddFontFromFileTTF(path.fileSystemRepresentation, 34, &cfg);
    if (panelTitleFont) panelTitleFont->Scale = .5f;
}

void panelHeading(const char *title, const char *detail, ImU32 accent) {
    ImGui::PushFont(panelTitleFont);
    auto pos = ImGui::GetCursorScreenPos();
    ImGui::GetWindowDrawList()->AddRectFilled({pos.x, pos.y + 1}, {pos.x + 3, pos.y + ImGui::GetFontSize()},
                                               accent, 1);
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + 10);
    ImGui::TextUnformatted(title);
    ImGui::PopFont();
    const float right = ImGui::GetWindowContentRegionMax().x - ImGui::CalcTextSize(detail).x;
    ImGui::SameLine(std::max(ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x + 6, right));
    ImGui::TextColored(dim, "%s", detail);
}

struct Plot {
    ImVec2 origin, size;
    Ns start, span;
    float low, high;

    Plot(const char *title, const char *unit, ImU32 accent, Ns end, Ns window, float minValue, float maxValue)
        : start(end - window), span(window), low(minValue), high(maxValue) {
        char detail[48], upper[24], lower[24];
        std::snprintf(detail, sizeof detail, "%s  |  %g s", unit, window / 1e9);
        std::snprintf(upper, sizeof upper, "%.3g", double(high));
        std::snprintf(lower, sizeof lower, "%.3g", double(low));
        panelHeading(title, detail, accent);
        origin = ImGui::GetCursorScreenPos();
        size = ImGui::GetContentRegionAvail();
        // Reserve one line below the trace for current values, including missing samples.
        size.y = std::max(1.f, std::floor(size.y - ImGui::GetTextLineHeightWithSpacing()));
        ImGui::Dummy(size);
        auto *draw = ImGui::GetWindowDrawList();
        auto labelColor = ImGui::GetColorU32(dim);
        float labelWidth = std::max(ImGui::CalcTextSize(upper).x, ImGui::CalcTextSize(lower).x);
        draw->AddText(origin, labelColor, upper);
        if (size.y >= 2 * ImGui::GetTextLineHeight())
            draw->AddText({origin.x, origin.y + size.y - ImGui::GetTextLineHeight()}, labelColor, lower);
        origin.x += labelWidth + 8;
        size.x = std::max(1.f, size.x - labelWidth - 8);
        const ImVec2 endPoint = {origin.x + size.x, origin.y + size.y};
        draw->AddRectFilled(origin, endPoint, IM_COL32(14, 20, 27, 255), 4);
        for (int i = 1; i < 4; ++i) {
            float x = origin.x + size.x * i / 4, y = origin.y + size.y * i / 4;
            draw->AddLine({x, origin.y}, {x, endPoint.y}, IM_COL32(31, 43, 54, 255));
            draw->AddLine({origin.x, y}, {endPoint.x, y}, IM_COL32(38, 51, 63, 255));
        }
    }
    ImVec2 point(Ns time, float value) const {
        return {origin.x + size.x * float(double(time - start) / span),
                origin.y + 2 + (size.y - 4) * (high - value) / (high - low)};
    }
};
enum class Motion { Gyro, Accel, Mag };
void motionGraph(const char *title, const char *unit, const std::deque<Sample> &history, Motion kind, Ns now) {
    constexpr Ns span = 500000000;
    auto axes = [kind](const Sample &s) -> const std::array<float, 3> * {
        if (kind == Motion::Mag)
            return s.magneticUt ? &*s.magneticUt : nullptr;
        return kind == Motion::Gyro ? &s.gyro : &s.accel;
    };
    const Sample *latest = nullptr;
    float peak = kind == Motion::Gyro ? .05f : 1.f;
    for (const auto &s : history) {
        if (s.arrivalHostNs < now - span || s.arrivalHostNs > now) continue;
        if (const auto *v = axes(s)) {
            latest = &s;
            for (float component : *v)
                peak = std::max(peak, std::abs(component));
        }
    }
    // Round the range up so a nearly static sensor doesn't constantly relabel the scale.
    float step = std::pow(10.f, std::floor(std::log10(peak)));
    peak = std::ceil(peak / step) * step;
    Plot plot(title, unit, plotAccents[static_cast<int>(kind)], now, span, -peak, peak);
    if (!latest) {
        ImGui::TextDisabled("Waiting for samples");
        return;
    }
    std::array<ImVec2, 3> previous;
    Ns last = 0;
    auto *draw = ImGui::GetWindowDrawList();
    for (const auto &s : history) {
        if (s.arrivalHostNs < plot.start || s.arrivalHostNs > now) continue;
        const auto *v = axes(s);
        if (!v) continue;
        for (int i = 0; i < 3; ++i) {
            auto q = plot.point(s.arrivalHostNs, (*v)[i]);
            if (last && s.arrivalHostNs - last < 50000000)
                draw->AddLine(previous[i], q, colors[i], 1.3f);
            else
                draw->AddCircleFilled(q, 1.5f, colors[i]);
            previous[i] = q;
        }
        last = s.arrivalHostNs;
    }
    const auto &v = *axes(*latest);
    for (int i = 0; i < 3; ++i) {
        if (i) ImGui::SameLine();
        ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colors[i]), "%c %.3f", "XYZ"[i], v[i]);
    }
}
void exposureGraph(const Snapshot &s, Ns now) {
    float topMs = 1.f;
    for (const auto &eye : s.exposures)
        for (const auto &v : eye)
            if (v.arrivalHostNs >= now - exposureWindowNs && v.durationNs > 0)
                topMs = std::max(topMs, std::ceil(float(v.durationNs / 1e6)));
    Plot plot("Exposure", "ms", plotAccents[3], now, exposureWindowNs, 0.f, topMs);
    auto *draw = ImGui::GetWindowDrawList();
    for (int eye = 0; eye < 2; ++eye) {
        const auto &series = s.exposures[eye];
        Ns last = 0;
        ImVec2 previous;
        for (const auto &v : series) {
            if (v.arrivalHostNs < plot.start || v.arrivalHostNs > now) continue;
            if (v.durationNs <= 0) {
                last = 0;
                continue;
            }
            auto q = plot.point(v.arrivalHostNs, float(v.durationNs / 1e6));
            // Dots for the right eye keep equal left and right readings visible together.
            if (eye == 0 && last && v.arrivalHostNs - last < 100000000)
                draw->AddLine(previous, q, colors[eye], 1.4f);
            else
                draw->AddCircleFilled(q, 1.8f, colors[eye]);
            previous = q;
            last = v.arrivalHostNs;
        }
        if (eye) ImGui::SameLine();
        const auto color = ImGui::ColorConvertU32ToFloat4(colors[eye]);
        const char *label = eye ? "Right" : "Left";
        if (series.empty() || now - series.back().arrivalHostNs > 500000000 || series.back().durationNs <= 0)
            ImGui::TextColored(color, "%s --", label);
        else
            ImGui::TextColored(color, "%s %.2f ms", label, series.back().durationNs / 1e6);
    }
}
void sensorGrid(const Snapshot &s, ImVec2 size, float gap) {
    ImGui::BeginChild("sensor-grid", size, false, panelFlags | ImGuiWindowFlags_NoBackground);
    auto room = ImGui::GetContentRegionAvail();
    ImVec2 card = {std::floor((room.x - gap) / 2), std::floor((room.y - gap) / 2)};
    auto now = hostNow();
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, {gap, gap});
    for (int i = 0; i < 4; ++i) {
        if (i % 2) ImGui::SameLine();
        ImGui::PushID(i);
        ImGui::BeginChild("chart", card, true, panelFlags);
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, {8, 5});
        switch (i) {
        case 0: motionGraph("Gyroscope", "rad/s", s.history, Motion::Gyro, now); break;
        case 1: motionGraph("Accelerometer", "m/s²", s.history, Motion::Accel, now); break;
        case 2: motionGraph("Magnetometer", "µT", s.history, Motion::Mag, now); break;
        case 3: exposureGraph(s, now); break;
        }
        ImGui::PopStyleVar();
        ImGui::EndChild();
        ImGui::PopID();
    }
    ImGui::PopStyleVar();
    ImGui::EndChild();
}
struct ControlSlider {
    int draft = 0;
    bool editing = false;

    void draw(Camera &camera, UvcControl control, const char *name, const UvcRange &r, bool enabled) {
        if (r.value < 0 || r.minimum < 0 || r.maximum < r.minimum) {
            ImGui::TextDisabled("%s unavailable", name);
            return;
        }
        ImGui::BeginDisabled(!enabled || !r.writable);
        if (!editing) draft = r.value;
        if (control == UvcControl::Exposure) {
            float ms = draft * .1f;
            ImGui::SliderFloat(name, &ms, r.minimum * .1f, r.maximum * .1f, "%.1f ms",
                               ImGuiSliderFlags_AlwaysClamp);
            draft = int(std::lround(ms * 10));
        } else
            ImGui::SliderInt(name, &draft, r.minimum, r.maximum, "%d", ImGuiSliderFlags_AlwaysClamp);
        if (enabled && ImGui::IsItemDeactivatedAfterEdit())
            camera.setControl(control, draft);
        editing = enabled && ImGui::IsItemActive();
        ImGui::EndDisabled();
    }
};
void timing(const Snapshot &s) {
    ImGui::Text("Clock alignment");
    ImGui::Separator();
    bool common =
        s.deviceEpochOffset.has_value() && hostNow() - s.lastCamera < 1000000000 && hostNow() - s.lastImu < 1000000000;
    status("Device clock", common ? "Camera ticks track the IMU clock" : "Waiting for simultaneous samples",
           common);
    ImGui::TextWrapped(
        "The native camera timestamp is checked against the IMU clock. Host clock fits below "
        "diagnose USB delivery. The optical event represented by the device stamp has not been verified.");
    if (common)
        ImGui::Text("Host PTS residual vs. device time   %.3f ms", s.transportMs);
    if (ImGui::BeginTable("clocks", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH)) {
        for (auto label : {"Source", "Fit", "Drift (ppm)", "Fit RMS (ms)"})
            ImGui::TableSetupColumn(label);
        ImGui::TableHeadersRow();
        auto row = [](const char *n, const Fit &f) {
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(n);
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(f.ready ? "Ready" : "Waiting");
            ImGui::TableNextColumn();
            if (f.ready)
                ImGui::Text("%.2f", (f.slope - 1) * 1e6);
            else
                ImGui::TextDisabled("--");
            ImGui::TableNextColumn();
            if (f.ready)
                ImGui::Text("%.3f", f.rmsMs);
            else
                ImGui::TextDisabled("--");
        };
        row("Camera tick -> host PTS", s.camFit);
        row("IMU tick -> host HID", s.imuFit);
        ImGui::EndTable();
    }
    for (int i = 0; i < 2; i++)
        if (auto p = s.pictures[i]) {
            ImGui::Spacing();
            ImGui::TextColored(teal, "CAM %d  /  %s  /  pair %u", i, i ? "RIGHT" : "LEFT", p->seq);
            ImGui::Text("raw_counter_u40_ns  %lld", (long long)p->rawCounterU40Ns());
            if (p->exposureDurationNs > 0)
                ImGui::Text("Exposure %.3f ms", p->exposureDurationNs / 1e6);
            else
                ImGui::TextDisabled("Exposure unavailable");
            if (p->timestampDeviceNs >= 0)
                ImGui::Text("timestamp_device_ns  %lld", (long long)p->timestampDeviceNs);
            else
                ImGui::TextDisabled("Waiting for camera/IMU clock alignment");
            ImGui::Text("pts_avsession_ns  %lld", (long long)p->ptsAvsessionNs);
            ImGui::Text("pts_host_ns  %lld   arrival_host_ns  %lld", (long long)p->ptsHostNs,
                        (long long)p->arrivalHostNs);
        }
    if (s.pictures[0] && s.pictures[1])
        ImGui::Text("Right - left frame interval: %+.3f ms",
                    double(s.pictures[1]->timestampCameraNs - s.pictures[0]->timestampCameraNs) / 1e6);
    if (!s.history.empty()) {
        auto &m = s.history.back();
        ImGui::Spacing();
        ImGui::Text("IMU   timestamp_device_ns  %lld   arrival_host_ns  %lld", (long long)m.timestampDeviceNs, (long long)m.arrivalHostNs);
    }
}
} // namespace
@interface XRWindowController : NSObject <NSApplicationDelegate, NSWindowDelegate, MTKViewDelegate> {
  @public
    State *state;
    Camera *camera;
    Hid *hid;
    NSWindow *window;
    MTKView *view;
    id<MTLCommandQueue> queue;
    id<MTLTexture> textures[2];
    Ns shown[2];
    std::string message;
    bool rotatePreview;
    ControlSlider exposureSlider, gainSlider;
}
@end
@implementation XRWindowController
- (void)applicationDidFinishLaunching:(NSNotification *)note {
    (void)note;
    id<MTLDevice> dev = MTLCreateSystemDefaultDevice();
    if (!dev) {
        fprintf(stderr, "Metal device unavailable\n");
        [NSApp terminate:nil];
        return;
    }
    const auto mask = NSWindowStyleMaskTitled | NSWindowStyleMaskClosable |
                      NSWindowStyleMaskMiniaturizable | NSWindowStyleMaskResizable;
    NSRect initial = NSMakeRect(0, 0, 1080, 1920);
    if (NSScreen *screen = NSScreen.mainScreen) {
        NSSize available = [NSWindow contentRectForFrameRect:screen.visibleFrame styleMask:mask].size;
        initial.size.width = std::min(initial.size.width, available.width);
        initial.size.height = std::min(initial.size.height, available.height);
    }
    window = [[NSWindow alloc] initWithContentRect:initial styleMask:mask
                                           backing:NSBackingStoreBuffered defer:NO];
    window.title = @"XREAL Capture";
    window.minSize = NSMakeSize(720, 590);
    window.delegate = self;
    rotatePreview = false;
    NSMenu *menu = [NSMenu new];
    NSMenuItem *appItem = [NSMenuItem new];
    [menu addItem:appItem];
    NSMenu *appMenu = [NSMenu new];
    [appMenu addItemWithTitle:@"Quit XREAL Capture" action:@selector(terminate:) keyEquivalent:@"q"];
    appItem.submenu = appMenu;
    NSApp.mainMenu = menu;
    window.releasedWhenClosed = NO;
    view = [[MTKView alloc] initWithFrame:window.contentView.bounds device:dev];
    view.preferredFramesPerSecond = 30;
    view.clearColor = MTLClearColorMake(.06, .08, .10, 1);
    window.contentView = view;
    queue = [dev newCommandQueue];
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    loadDashboardFonts();
    ImGui::StyleColorsDark();
    ImGui::GetIO().IniFilename = nullptr;
    auto &st = ImGui::GetStyle();
    st.WindowPadding = {18, 14};
    st.FramePadding = {10, 5};
    st.ItemSpacing = {9, 7};
    st.FrameRounding = 4;
    st.ChildRounding = 5;
    st.Colors[ImGuiCol_WindowBg] = {.075f, .095f, .12f, 1};
    st.Colors[ImGuiCol_TabActive] = {.12f, .35f, .34f, 1};
    st.Colors[ImGuiCol_Tab] = {.12f, .17f, .20f, 1};
    st.Colors[ImGuiCol_Button] = {.15f, .30f, .32f, 1};
    st.Colors[ImGuiCol_ButtonHovered] = {.20f, .43f, .44f, 1};
    ImGui_ImplMetal_Init(dev);
    ImGui_ImplOSX_Init(view);
    view.delegate = self;
    [window center];
    [window makeKeyAndOrderFront:nil];
    [NSApp activateIgnoringOtherApps:YES];
    camera->start();
    hid->start();
}
- (BOOL)applicationShouldTerminateAfterLastWindowClosed:(NSApplication *)sender {
    (void)sender;
    return YES;
}
- (void)applicationWillTerminate:(NSNotification *)n {
    (void)n;
    view.delegate = nil;
    camera->stop();
    hid->stop();
    state->stopRecording();
    if (ImGui::GetCurrentContext()) {
        ImGui_ImplOSX_Shutdown();
        ImGui_ImplMetal_Shutdown();
        ImGui::DestroyContext();
    }
}
- (void)mtkView:(MTKView *)v drawableSizeWillChange:(CGSize)s {
    (void)v;
    (void)s;
}
- (void)saveRecording {
    NSSavePanel *panel = [NSSavePanel savePanel];
    panel.title = @"New capture folder";
    panel.prompt = @"Record";
    if (NSURL *dir = defaultRecordingDirectory(nil))
        panel.directoryURL = dir;
    panel.nameFieldStringValue = suggestedRecordingName();
    [panel beginSheetModalForWindow:window
                  completionHandler:^(NSModalResponse result) {
                      if (result == NSModalResponseOK) {
                          std::string e;
                          if (!self->state->record(panel.URL.fileSystemRepresentation, e))
                              self->message = e;
                          else
                              self->message.clear();
                      }
                  }];
}
- (void)stereo:(const Snapshot &)s size:(ImVec2)room gap:(float)gap {
    ImGui::BeginChild("stereo", room, false, panelFlags | ImGuiWindowFlags_NoBackground);
    room = ImGui::GetContentRegionAvail();
    char stats[160];
    double seconds = (s.lastCamera - s.firstCamera) * 1e-9;
    std::snprintf(stats, sizeof stats, "%.1f pairs/s   %llu pairs   %llu unpaired   %llu invalid   %llu AV drops",
                  seconds > 0 ? s.pairs / seconds : 0., (unsigned long long)s.pairs,
                  (unsigned long long)s.unmatched, (unsigned long long)s.rejected, (unsigned long long)s.dropped);
    float footer = ImGui::CalcTextSize(stats, nullptr, false, room.x).y + ImGui::GetStyle().ItemSpacing.y;
    ImVec2 eyeSize = {std::floor((room.x - gap) / 2), std::floor(room.y - footer)};
    for (int i = 0; i < 2; ++i) {
        if (i) ImGui::SameLine(0, gap);
        ImGui::BeginChild(i ? "cam1" : "cam0", eyeSize, true, panelFlags);
        char count[40];
        std::snprintf(count, sizeof count, "%llu frames", (unsigned long long)s.frames[i]);
        panelHeading(i ? "CAM 1 / RIGHT" : "CAM 0 / LEFT", count, IM_COL32(96, 172, 169, 255));
        if (auto p = s.pictures[i]) {
            if (!textures[i] || shown[i] != p->arrivalHostNs) {
                auto d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatR8Unorm
                                                                            width:Width
                                                                           height:Height
                                                                        mipmapped:NO];
                d.usage = MTLTextureUsageShaderRead;
                d.swizzle = MTLTextureSwizzleChannelsMake(MTLTextureSwizzleRed, MTLTextureSwizzleRed,
                                                          MTLTextureSwizzleRed, MTLTextureSwizzleOne);
                textures[i] = [view.device newTextureWithDescriptor:d];
                [textures[i] replaceRegion:MTLRegionMake2D(0, 0, Width, Height)
                               mipmapLevel:0
                                 withBytes:p->pixels.data()
                               bytesPerRow:Width];
                shown[i] = p->arrivalHostNs;
            }
            auto size = ImGui::GetContentRegionAvail();
            float scale = std::min(size.x / Width, size.y / Height);
            auto pos = ImGui::GetCursorPos();
            ImGui::SetCursorPos({pos.x + (size.x - scale * Width) * .5f,
                                 pos.y + (size.y - scale * Height) * .5f});
            ImGui::Image((__bridge void *)textures[i], {scale * Width, scale * Height},
                         rotatePreview ? ImVec2(1, 1) : ImVec2(0, 0),
                         rotatePreview ? ImVec2(0, 0) : ImVec2(1, 1));
        } else
            ImGui::TextDisabled("Waiting for frames");
        ImGui::EndChild();
    }
    ImGui::TextWrapped("%s", stats);
    ImGui::EndChild();
}
- (void)live:(const Snapshot &)s {
    if (ImGui::Button("Camera controls")) ImGui::OpenPopup("uvc-controls");
    ImGui::SetNextWindowPos({ImGui::GetItemRectMin().x, ImGui::GetItemRectMax().y + 3});
    ImGui::SetNextWindowSizeConstraints({385, 0}, {480, FLT_MAX});
    if (ImGui::BeginPopup("uvc-controls")) {
        const auto &c = s.controls;
        bool fresh = s.lastCamera && hostNow() - s.lastCamera < 1000000000;
        ImGui::BeginDisabled(!fresh || c.pending);
        if (ImGui::Button("Refresh readback")) camera->refreshControls();
        ImGui::SameLine();
        ImGui::BeginDisabled(!c.modeWritable || !(c.modes & 2));
        if (ImGui::RadioButton("Auto", c.mode == 2)) camera->setControl(UvcControl::Mode, 2);
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(!c.modeWritable || !(c.modes & 4));
        if (ImGui::RadioButton("Shutter priority", c.mode == 4)) camera->setControl(UvcControl::Mode, 4);
        ImGui::EndDisabled();
        exposureSlider.draw(*camera, UvcControl::Exposure, "Exposure time", c.exposure, c.mode == 4);
        gainSlider.draw(*camera, UvcControl::Gain, "Gain", c.gain, c.mode == 4);
        ImGui::EndDisabled();
        if (!c.feedback.empty()) ImGui::TextWrapped("%s", c.feedback.c_str());
        ImGui::EndPopup();
    }
    ImGui::SameLine();
    ImGui::Checkbox("Rotate preview 180 degrees", &rotatePreview);

    ImVec2 room = ImGui::GetContentRegionAvail();
    const float gap = room.y < 500 ? 10.f : 14.f;
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, {gap, gap});
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {12, room.y < 500 ? 8.f : 12.f});
    ImGui::PushStyleColor(ImGuiCol_ChildBg, IM_COL32(23, 32, 42, 255));
    ImGui::PushStyleColor(ImGuiCol_Border, IM_COL32(59, 75, 88, 255));

    // Wide windows place the plots beside the cameras. Compact or portrait windows stack the two groups.
    const bool wide = room.x >= 1100 && room.x > room.y * 1.65f;
    if (wide) {
        float stereoWidth = std::floor((room.x - gap) * .47f);
        [self stereo:s size:ImVec2(stereoWidth, room.y) gap:gap];
        ImGui::SameLine();
        sensorGrid(s, {room.x - stereoWidth - gap, room.y}, gap);
    } else {
        float minCard = 2 * ImGui::GetStyle().WindowPadding.y + 2 * ImGui::GetTextLineHeight() + 60;
        float chartHeight = std::ceil(std::max(room.y * .44f, 2 * minCard + gap));
        chartHeight = std::min(chartHeight, std::floor(room.y * .66f));
        [self stereo:s size:ImVec2(room.x, room.y - chartHeight - gap) gap:gap];
        sensorGrid(s, {room.x, chartHeight}, gap);
    }
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar(2);
}
- (void)drawInMTKView:(MTKView *)v {
    auto pass = v.currentRenderPassDescriptor;
    auto drawable = v.currentDrawable;
    if (!pass || !drawable)
        return;
    ImGuiIO &io = ImGui::GetIO();
    io.DisplaySize = {(float)v.bounds.size.width, (float)v.bounds.size.height};
    float dpi = (float)window.backingScaleFactor;
    io.DisplayFramebufferScale = {dpi, dpi};
    ImGui_ImplMetal_NewFrame(pass);
    ImGui_ImplOSX_NewFrame(v);
    ImGui::NewFrame();
    ImGui::SetNextWindowPos({0, 0});
    ImGui::SetNextWindowSize(io.DisplaySize);
    ImGui::Begin("Capture", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
    Snapshot s = state->snapshot();
    ImGui::TextColored(teal, "XREAL");
    ImGui::SameLine();
    ImGui::TextUnformatted("Air 2 Ultra  /  Sensor capture");
    ImGui::SameLine(std::max(340.f, io.DisplaySize.x - 264.f));
    if (s.recordPath.empty()) {
        if (ImGui::Button("Record..."))
            [self saveRecording];
        ImGui::SameLine();
        if (ImGui::Button("Reconnect")) {
            camera->stop();
            hid->stop();
            state->reset();
            shown[0] = shown[1] = 0;
            camera->start();
            hid->start();
            message.clear();
        }
    } else if (ImGui::Button("Stop recording"))
        state->stopRecording();
    auto now = hostNow();
    bool freshCam = s.lastCamera && now - s.lastCamera < 1000000000;
    bool freshImu = s.lastImu && now - s.lastImu < 1000000000;
    ImGui::Separator();
    std::string camText = s.video == "Streaming" && !freshCam ? "Frames stalled" : s.video;
    double imuSeconds = (s.lastImu - s.firstImu) * 1e-9;
    std::string imuText = s.imu;
    if (s.imu == "Streaming")
        imuText =
            freshImu
                ? ("Streaming  /  " +
                   std::to_string(int(std::round(imuSeconds > 0 ? (s.samples - 1) / imuSeconds : 0))) + " Hz")
                : "Reports stalled";
    if (!s.history.empty()) {
        char temp[40];
        std::snprintf(temp, sizeof temp, "  /  %.1f °C", s.history.back().temp);
        imuText += temp;
    }
    float statusWidth = ImGui::CalcTextSize(("Camera" + camText + "IMU" + imuText).c_str()).x +
                        2 * ImGui::GetStyle().ItemSpacing.x + 24;
    bool sharedLine = statusWidth <= ImGui::GetContentRegionAvail().x;
    status("Camera", camText, freshCam);
    if (sharedLine) ImGui::SameLine(0, 24);
    status("IMU", imuText, freshImu);
    if (!s.recordPath.empty())
        ImGui::TextColored(teal, "%s   %s", s.recordStartDeviceNs >= 0 ? "Recording" : "Waiting for camera/IMU clock",
                           s.recordPath.c_str());
    if (!s.fileError.empty() || !message.empty())
        ImGui::TextColored(amber, "%s", (!s.fileError.empty() ? s.fileError : message).c_str());
    if (ImGui::BeginTabBar("Views")) {
        if (ImGui::BeginTabItem("Live")) {
            [self live:s];
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Timing")) {
            timing(s);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Factory calibration")) {
            status("Device flash", s.calibration, !s.json.empty());
            if (!s.json.empty()) {
                ImGui::TextUnformatted(s.calibrationSummary.c_str());
                if (ImGui::Button("Export original JSON...")) {
                    NSSavePanel *panel = [NSSavePanel savePanel];
                    panel.nameFieldStringValue = @"factory_calibration.json";
                    NSData *bytes = [NSData dataWithBytes:s.json.data() length:s.json.size()];
                    [panel beginSheetModalForWindow:window
                                  completionHandler:^(NSModalResponse r) {
                                      if (r == NSModalResponseOK) {
                                          NSError *e = nil;
                                          if (![bytes writeToURL:panel.URL
                                                         options:NSDataWritingAtomic
                                                           error:&e])
                                              self->message = e.localizedDescription.UTF8String;
                                      }
                                  }];
                }
                if (ImGui::CollapsingHeader("Full factory JSON")) {
                    ImGui::BeginChild("JSON", {0, 0}, true, ImGuiWindowFlags_HorizontalScrollbar);
                    ImGui::TextUnformatted(s.pretty.c_str());
                    ImGui::EndChild();
                }
            }
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Device")) {
            if (ImGui::BeginTable("properties", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable)) {
                ImGui::TableSetupColumn("Property");
                ImGui::TableSetupColumn("Reported value");
                ImGui::TableHeadersRow();
                for (auto &[k, val] : s.info) {
                    ImGui::TableNextColumn();
                    ImGui::TextUnformatted(k.c_str());
                    ImGui::TableNextColumn();
                    ImGui::TextWrapped("%s", val.c_str());
                }
                ImGui::EndTable();
            }
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    ImGui::End();
    ImGui::Render();
    auto cmd = [queue commandBuffer];
    auto enc = [cmd renderCommandEncoderWithDescriptor:pass];
    ImGui_ImplMetal_RenderDrawData(ImGui::GetDrawData(), cmd, enc);
    [enc endEncoding];
    [cmd presentDrawable:drawable];
    [cmd commit];
}
@end
int xr::dashboard(State &s, Camera &c, Hid &h) {
    [NSApplication sharedApplication];
    [NSApp setActivationPolicy:NSApplicationActivationPolicyRegular];
    __attribute__((objc_precise_lifetime)) XRWindowController *controller = [XRWindowController new];
    controller->state = &s;
    controller->camera = &c;
    controller->hid = &h;
    NSApp.delegate = controller;
    [NSApp run];
    NSApp.delegate = nil;
    return 0;
}
