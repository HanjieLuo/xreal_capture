#include "exposure.hpp"
#import <CoreVideo/CoreVideo.h>
#import <ImageIO/CGImageProperties.h>
#import <IOKit/IOCFPlugIn.h>
#include <cmath>

namespace xr {
static Ns exifDuration(CFTypeRef attachment) {
    if (!attachment || CFGetTypeID(attachment) != CFDictionaryGetTypeID())
        return -1;
    auto value = CFDictionaryGetValue(static_cast<CFDictionaryRef>(attachment), kCGImagePropertyExifExposureTime);
    double seconds = 0;
    if (!value || CFGetTypeID(value) != CFNumberGetTypeID() ||
        !CFNumberGetValue(static_cast<CFNumberRef>(value), kCFNumberDoubleType, &seconds) ||
        !std::isfinite(seconds) || seconds <= 0 || seconds >= double(INT64_MAX) / 1e9)
        return -1;
    Ns duration = std::llround(seconds * 1e9);
    return duration > 0 ? duration : -1;
}

Ns frameExposureNs(CMSampleBufferRef sample) {
    Ns duration = exifDuration(CMGetAttachment(sample, kCGImagePropertyExifDictionary, nullptr));
    if (duration > 0)
        return duration;
    auto entries = CMSampleBufferGetSampleAttachmentsArray(sample, false);
    if (entries && CFArrayGetCount(entries) > 0) {
        auto entry = static_cast<CFDictionaryRef>(CFArrayGetValueAtIndex(entries, 0));
        duration = exifDuration(CFDictionaryGetValue(entry, kCGImagePropertyExifDictionary));
        if (duration > 0)
            return duration;
    }
    auto buffer = CMSampleBufferGetImageBuffer(sample);
    auto exif = buffer ? CVBufferCopyAttachment(buffer, kCGImagePropertyExifDictionary, nullptr) : nullptr;
    duration = exifDuration(exif);
    if (exif)
        CFRelease(exif);
    return duration;
}

ExposureControl::~ExposureControl() {
    if (device)
        (*device)->Release(device);
}

void ExposureControl::open(State &state, NSString *cameraID) {
    // For this UVC camera, AVFoundation's unique ID encodes location, vendor and product.
    NSScanner *scanner = [NSScanner scannerWithString:cameraID];
    unsigned long long uid = 0;
    if (![scanner scanHexLongLong:&uid] || !scanner.isAtEnd || uint32_t(uid) != 0x33180426) {
        state.info("UVC exposure control", "Cannot match camera USB location");
        return;
    }
    auto match = IOServiceMatching("IOUSBHostDevice");
    if (!match) {
        state.info("UVC exposure control", "USB matching unavailable");
        return;
    }
    NSDictionary *props = @{ @"locationID": @(uint32_t(uid >> 32)), @"idVendor": @0x3318, @"idProduct": @0x0426 };
    CFDictionarySetValue(match, CFSTR(kIOPropertyMatchKey), (__bridge CFDictionaryRef)props);
    auto service = IOServiceGetMatchingService(kIOMainPortDefault, match);
    if (!service) {
        state.info("UVC exposure control", "USB device unavailable");
        return;
    }
    IOCFPlugInInterface **plugin = nullptr;
    SInt32 score = 0;
    IOReturn err = IOCreatePlugInInterfaceForService(service, kIOUSBDeviceUserClientTypeID,
                                                      kIOCFPlugInInterfaceID, &plugin, &score);
    IOObjectRelease(service);
    if (err == kIOReturnSuccess && plugin)
        (*plugin)->QueryInterface(plugin, CFUUIDGetUUIDBytes(kIOUSBDeviceInterfaceID182),
                                  reinterpret_cast<LPVOID *>(&device));
    if (plugin)
        (*plugin)->Release(plugin);
    if (!device) {
        state.info("UVC exposure control", "USB control interface unavailable");
        return;
    }
    controls.exposure = range(UvcControl::Exposure);
    exposureMin = controls.exposure.minimum;
    exposureMax = controls.exposure.maximum;
    state.info("UVC exposure control", "Waiting for running stream");
}

// UVC class requests on video-control interface 3, the frame delegate never waits for a settings transfer.
static constexpr UInt8 setCurrent = 0x01, getCurrent = 0x81, getMinimum = 0x82, getMaximum = 0x83,
                       getResolution = 0x84, getInfo = 0x86, getDefault = 0x87;

std::optional<int> ExposureControl::transfer(UvcControl control, UInt8 request, int value, bool frameRead) {
    if (!device)
        return std::nullopt;
    std::unique_lock<std::mutex> lock(usb, std::defer_lock);
    if (frameRead) {
        if (!lock.try_lock()) return std::nullopt;
    } else
        lock.lock();
    bool gain = control == UvcControl::Gain, mode = control == UvcControl::Mode;
    UInt16 length = request == getInfo || mode ? 1 : gain ? 2 : 4;
    uint8_t data[]{uint8_t(value), uint8_t(value >> 8), uint8_t(value >> 16), uint8_t(value >> 24)};
    bool writing = request == setCurrent;
    IOUSBDevRequestTO req{};
    req.bmRequestType = writing ? 0x21 : 0xa1;
    req.bRequest = request;
    req.wValue = (mode ? 0x02 : 0x04) << 8;
    req.wIndex = gain ? 0x0203 : 0x0103;
    req.wLength = length;
    req.pData = data;
    req.noDataTimeout = req.completionTimeout = frameRead ? 5 : 100;
    if ((*device)->DeviceRequestTO(device, &req) != kIOReturnSuccess || (!writing && req.wLenDone != length))
        return std::nullopt;
    uint32_t result = data[0] | (uint32_t(data[1]) << 8) | (uint32_t(data[2]) << 16) | (uint32_t(data[3]) << 24);
    if (result > INT32_MAX) return std::nullopt;
    return int(result);
}

static std::string valueText(int v) {
    return v >= 0 ? std::to_string(v) : "Unavailable";
}

UvcRange ExposureControl::range(UvcControl c) {
    UvcRange r;
    r.minimum = transfer(c, getMinimum).value_or(-1);
    r.maximum = transfer(c, getMaximum).value_or(-1);
    auto info = transfer(c, getInfo).value_or(0);
    r.value = transfer(c, getCurrent).value_or(-1);
    r.writable = (info & 7) == 3 && r.minimum >= 0 && r.maximum >= r.minimum && r.value >= 0;
    return r;
}

void ExposureControl::readSettings(State &state) {
    using C = UvcControl;
    controls.mode = transfer(C::Mode, getCurrent).value_or(-1);
    controls.modes = transfer(C::Mode, getResolution).value_or(0);
    controls.modeWritable = (transfer(C::Mode, getInfo).value_or(0) & 7) == 3 && controls.mode >= 0;
    controls.exposure = range(C::Exposure);
    state.info("uvc_exposure_read_host_ns", std::to_string(hostNow()));
    exposureMin = controls.exposure.minimum;
    exposureMax = controls.exposure.maximum;
    controls.gain = range(C::Gain);
    state.info("UVC AE mode", valueText(controls.mode));
    state.info("UVC gain", valueText(controls.gain.value));
    state.info("UVC exposure current (100 us)", valueText(controls.exposure.value));
    state.info("UVC exposure minimum (100 us)", valueText(controls.exposure.minimum));
    state.info("UVC exposure maximum (100 us)", valueText(controls.exposure.maximum));
    state.info("UVC exposure default (100 us)", valueText(transfer(C::Exposure, getDefault).value_or(-1)));
    state.info("UVC exposure control", "Session snapshot (see individual GET results)");
}

void ExposureControl::snapshot(State &state) {
    if (!device || controls.pending)
        return;
    readSettings(state);
    controls.feedback.clear();
    state.cameraControls(controls);
}

bool ExposureControl::set(State &state, UvcControl c, int value) {
    if (!device || controls.pending)
        return false;
    bool allowed;
    if (c == UvcControl::Mode)
        allowed = controls.modeWritable && (value == 2 || value == 4) && (controls.modes & value);
    else {
        auto &r = c == UvcControl::Exposure ? controls.exposure : controls.gain;
        allowed = r.writable && value >= r.minimum && value <= r.maximum &&
                  transfer(UvcControl::Mode, getCurrent) == 4;
    }
    controls.pending = allowed && transfer(c, setCurrent, value).has_value();
    if (!controls.pending) readSettings(state);
    controls.feedback = controls.pending ? "Waiting for camera readback..." :
                        allowed ? "Camera write failed." : "Setting unavailable in the current mode.";
    state.cameraControls(controls);
    return controls.pending;
}

void ExposureControl::finishSet(State &state, UvcControl c, int requested) {
    readSettings(state);
    controls.pending = false;
    int got = c == UvcControl::Mode ? controls.mode :
              c == UvcControl::Exposure ? controls.exposure.value : controls.gain.value;
    auto display = [c](int value) -> std::string {
        if (value < 0) return "unavailable";
        if (c == UvcControl::Exposure)
            return std::to_string(value / 10) + "." + std::to_string(value % 10) + " ms";
        if (c == UvcControl::Mode && (value == 2 || value == 4))
            return value == 2 ? "Auto" : "Shutter priority";
        return std::to_string(value);
    };
    std::string name = c == UvcControl::Mode ? "AE mode" : c == UvcControl::Exposure ? "Exposure" : "Gain";
    controls.feedback = name + "  |  requested " + display(requested) + "  |  camera readback " + display(got);
    state.cameraControls(controls);
}

void ExposureControl::readForFrame(CMSampleBufferRef sample, Frame &frame) {
    frame.exposureDurationNs = frameExposureNs(sample);
    if (frame.exposureDurationNs > 0 || !device)
        return;
    auto current = transfer(UvcControl::Exposure, getCurrent, 0, true);
    int low = exposureMin, high = exposureMax;
    if (current && *current > 0 && low >= 0 && *current >= low && *current <= high)
        frame.exposureDurationNs = Ns(*current) * 100000;
}
} // namespace xr
