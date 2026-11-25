#import <Foundation/Foundation.h>
#import <IOKit/hid/IOHIDLib.h>
#import <CoreMedia/CoreMedia.h>
#include "capture.hpp"
#include <atomic>
#include <cstdio>
#include <sstream>
#include <iomanip>
#include <thread>
#include <zlib.h>

namespace xr {
using Bytes = std::vector<uint8_t>;
static std::string hexcode(uint32_t x) {
    char b[20];
    snprintf(b, sizeof b, "0x%x", x);
    return b;
}
static uint32_t u32(const uint8_t *p) {
    return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}
static id prop(IOHIDDeviceRef d, CFStringRef k) {
    return (__bridge id)IOHIDDeviceGetProperty(d, k);
}
struct Channel {
    IOHIDDeviceRef dev = nullptr;
    int iface = -1, outSize = 0;
    Bytes buffer;
    State *state = nullptr;
    int expect = -1;
    bool removed = false, got = false;
    Bytes reply;
    std::string error;
    static void removal(void *ctx, IOReturn, void *) {
        auto &c = *static_cast<Channel *>(ctx);
        c.removed = true;
        if (c.iface == 2)
            c.state->imu("Disconnected");
    }
    static void receive(void *ctx, IOReturn error, void *, IOHIDReportType, uint32_t, uint8_t *p,
                        CFIndex size, uint64_t ticks) {
        auto &c = *static_cast<Channel *>(ctx);
        if (error || size < 2)
            return;
        if (c.iface == 2 && p[0] == 1 && p[1] == 2) {
            Sample s;
            if (parseSample(p, size, s)) {
                auto t = CMClockMakeHostTimeFromSystemUnits(ticks);
                s.arrivalHostNs = ticks ? CMTimeConvertScale(t, 1000000000, kCMTimeRoundingMethod_Default).value
                               : hostNow();
                c.state->sample(s, p, size);
            }
            return;
        }
        const bool mcu = c.iface == 0;
        const size_t payload = mcu ? 22 : 8;
        if (size < static_cast<CFIndex>(payload) || p[0] != (mcu ? 0xfd : 0xaa))
            return;
        size_t len = p[5] | p[6] << 8, end = 5 + len;
        if (end < payload || end > size_t(size))
            return;
        const int msg = mcu ? p[15] | p[16] << 8 : p[7];
        if (crc32(0, p + 5, static_cast<uInt>(len)) != u32(p + 1))
            return;
        if (mcu && (msg == 0x6c04 || msg == 0x6c05) && end > 22) {
            std::string v;
            for (size_t i = 22; i < std::min(end, size_t(30)); i++)
                v += (i == 22 ? "" : " ") + hexcode(p[i]);
            c.state->info(msg == 0x6c04 ? "Last wear event" : "Last button event", v);
        }
        if (msg != c.expect)
            return;
        c.reply.assign(p + payload, p + end);
        c.got = true;
    }
    bool open(IOHIDDeviceRef d, int i, State &s) {
        iface = i;
        state = &s;
        auto r = IOHIDDeviceOpen(d, kIOHIDOptionsTypeNone);
        if (r) {
            error = "open " + hexcode(r);
            return false;
        }
        dev = d;
        CFRetain(dev);
        outSize = [prop(d, CFSTR(kIOHIDMaxOutputReportSizeKey)) intValue];
        auto input = [prop(d, CFSTR(kIOHIDMaxInputReportSizeKey)) intValue];
        if (input < 8 || input > 8192 || outSize < 24 || outSize > 8192) {
            error = "Unsupported HID report size";
            close();
            return false;
        }
        buffer.resize(input);
        IOHIDDeviceRegisterRemovalCallback(d, removal, this);
        IOHIDDeviceRegisterInputReportWithTimeStampCallback(d, buffer.data(), buffer.size(), receive, this);
        IOHIDDeviceScheduleWithRunLoop(d, CFRunLoopGetCurrent(), kCFRunLoopDefaultMode);
        return true;
    }
    bool request(int cmd, const Bytes &data, const std::atomic<bool> &running, double timeout = .35) {
        got = false;
        reply.clear();
        expect = cmd;
        error.clear();
        if (!dev || removed || !running) {
            error = "Device unavailable";
            return false;
        }
        const bool mcu = iface == 0;
        size_t pos = mcu ? 22 : 8;
        Bytes msg(outSize, 0);
        size_t length = pos + data.size() - 5;
        msg[0] = mcu ? 0xfd : 0xaa;
        msg[5] = length & 255;
        msg[6] = length >> 8;
        if (mcu) {
            msg[15] = cmd & 255;
            msg[16] = cmd >> 8;
        } else
            msg[7] = cmd;
        std::copy(data.begin(), data.end(), msg.begin() + pos);
        uint32_t crc = crc32(0, msg.data() + 5, static_cast<uInt>(length));
        for (int i = 0; i < 4; i++)
            msg[1 + i] = (crc >> (8 * i)) & 255;
        auto r = IOHIDDeviceSetReport(dev, kIOHIDReportTypeOutput, 0, msg.data(), msg.size());
        if (r) {
            error = "SET_REPORT " + hexcode(r);
            return false;
        }
        const auto until = hostNow() + static_cast<Ns>(timeout * 1e9);
        while (!got && !removed && running && hostNow() < until)
            CFRunLoopRunInMode(kCFRunLoopDefaultMode, .01, true);
        if (!got)
            error = "No reply to " + hexcode(cmd);
        return got;
    }
    void close() {
        if (!dev)
            return;
        IOHIDDeviceUnscheduleFromRunLoop(dev, CFRunLoopGetCurrent(), kCFRunLoopDefaultMode);
        IOHIDDeviceClose(dev, kIOHIDOptionsTypeNone);
        CFRelease(dev);
        dev = nullptr;
    }
    ~Channel() {
        close();
    }
};
static std::string describeFactory(NSDictionary *obj) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(5);
    auto list = [&](id field) {
        if (![field isKindOfClass:NSArray.class]) {
            os << "unavailable";
            return;
        }
        bool first = true;
        for (id n in field) {
            if (![n isKindOfClass:NSNumber.class])
                continue;
            if (!first)
                os << "  ";
            os << [n doubleValue];
            first = false;
        }
    };
    NSDictionary *slam = obj[@"SLAM_camera"];
    if ([slam isKindOfClass:NSDictionary.class]) {
        std::array<std::array<double, 3>, 2> positions{};
        int valid = 0;
        for (int i = 0; i < 2; i++) {
            NSDictionary *cam = slam[[NSString stringWithFormat:@"device_%d", i + 1]];
            if (![cam isKindOfClass:NSDictionary.class])
                continue;
            const char *model = [[cam[@"camera_model"] description] UTF8String];
            os << "Factory camera " << i + 1 << "   " << (model ? model : "unknown") << "\n";
            os << "  Focal length (px)      ";
            list(cam[@"fc"]);
            os << "\n  Principal point (px)   ";
            list(cam[@"cc"]);
            os << "\n  imu_p_cam (m)                ";
            list(cam[@"imu_p_cam"]);
            os << "\n  imu_q_cam (JPL x y z w)      ";
            list(cam[@"imu_q_cam"]);
            os << "\n";
            NSArray *pos = cam[@"imu_p_cam"];
            if ([pos isKindOfClass:NSArray.class] && pos.count == 3) {
                bool ok = true;
                for (int j = 0; j < 3; j++) {
                    if (![pos[j] isKindOfClass:NSNumber.class]) {
                        ok = false;
                        break;
                    }
                    positions[i][j] = [pos[j] doubleValue];
                }
                if (ok)
                    valid++;
            }
        }
        if (valid == 2) {
            double sum = 0;
            for (int j = 0; j < 3; j++)
                sum += std::pow(positions[0][j] - positions[1][j], 2);
            os << "Stereo baseline   " << std::sqrt(sum) * 1000 << " mm\n";
        }
    }
    NSDictionary *imus = obj[@"IMU"];
    NSDictionary *imu = [imus isKindOfClass:NSDictionary.class] ? imus[@"device_1"] : nil;
    if ([imu isKindOfClass:NSDictionary.class]) {
        os << "\nFactory IMU\n  Gyro bias   ";
        list(imu[@"gyro_bias"]);
        os << "\n  Accel bias  ";
        list(imu[@"accel_bias"]);
        os << "\n";
    }
    return os.str();
}
static void factory(Channel &c, State &s, const std::atomic<bool> &run) {
    if (!c.request(0x14, {}, run) || c.reply.size() < 4) {
        s.calibration("No length reply / " + c.error);
        return;
    }
    size_t len = u32(c.reply.data());
    if (!len || len > 2 * 1024 * 1024) {
        s.calibration("Invalid factory data length: " + std::to_string(len));
        return;
    }
    Bytes blob;
    blob.reserve(len);
    s.calibration("Reading " + std::to_string(len) + " bytes");
    while (blob.size() < len) {
        if (!c.request(0x15, {}, run) || c.reply.empty()) {
            s.calibration("Incomplete download at " + std::to_string(blob.size()) + " bytes / " + c.error);
            return;
        }
        auto count = std::min(c.reply.size(), len - blob.size());
        blob.insert(blob.end(), c.reply.begin(), c.reply.begin() + count);
    }
    while (!blob.empty() && blob.back() == 0)
        blob.pop_back();
    NSData *raw = [NSData dataWithBytes:blob.data() length:blob.size()];
    NSError *e = nil;
    id obj = [NSJSONSerialization JSONObjectWithData:raw options:0 error:&e];
    if (![obj isKindOfClass:NSDictionary.class]) {
        s.calibration("Factory response is not a valid JSON object");
        return;
    }
    NSData *display =
        [NSJSONSerialization dataWithJSONObject:obj
                                        options:NSJSONWritingPrettyPrinted | NSJSONWritingSortedKeys
                                          error:&e];
    std::string pretty(display ? static_cast<const char *>(display.bytes) : "", display.length);
    s.calibration("Factory JSON / " + std::to_string(blob.size()) + " bytes",
                  std::string(reinterpret_cast<const char *>(blob.data()), blob.size()), pretty,
                  describeFactory(obj));
}
static void readMcu(Channel &c, State &s, const std::atomic<bool> &run) {
    struct Query {
        int cmd;
        const char *key;
        bool text;
    };
    for (auto q : {Query{0x15, "Glasses ID", true},
                   {0x26, "MCU firmware", true},
                   {0x16, "DP firmware", true},
                   {0x21, "DSP firmware", true},
                   {3, "Brightness level", false},
                   {7, "Display mode", false}}) {
        if (!run)
            break;
        if (!c.request(q.cmd, {}, run) || c.reply.empty()) {
            s.info(q.key, c.error.empty() ? "Empty reply" : c.error);
            continue;
        }
        if (c.reply[0]) {
            s.info(q.key, "Device status " + hexcode(c.reply[0]));
            continue;
        }
        if (!q.text) {
            if (c.reply.size() > 1)
                s.info(q.key, hexcode(c.reply[1]));
        } else {
            std::string value;
            for (size_t i = 1; i < c.reply.size() && c.reply[i]; i++)
                if (c.reply[i] >= 32 && c.reply[i] < 127)
                    value.push_back(c.reply[i]);
            s.info(q.key, value.empty() ? "Empty string" : value);
        }
    }
}
struct Hid::Impl {
    State &s;
    std::atomic<bool> run{false};
    std::thread worker;
    void capture() {
        @autoreleasepool {
            IOHIDManagerRef mgr = IOHIDManagerCreate(kCFAllocatorDefault, 0);
            IOHIDManagerSetDeviceMatching(
                mgr, (__bridge CFDictionaryRef) @{
                    @kIOHIDVendorIDKey : @0x3318,
                    @kIOHIDProductIDKey : @0x0426,
                    @kIOHIDPrimaryUsagePageKey : @65
                });
            NSSet *list = CFBridgingRelease(IOHIDManagerCopyDevices(mgr));
            IOHIDDeviceRef sensor = nullptr, mcu = nullptr;
            unsigned selectedLocation = 0;
            for (id obj in list) {
                auto d = (__bridge IOHIDDeviceRef)obj;
                unsigned location = [prop(d, CFSTR(kIOHIDLocationIDKey)) unsignedIntValue];
                if (selectedLocation && selectedLocation != location)
                    continue;
                selectedLocation = location;
                NSNumber *i = CFBridgingRelease(IORegistryEntrySearchCFProperty(
                    IOHIDDeviceGetService(d), kIOServicePlane, CFSTR("bInterfaceNumber"), nullptr,
                    kIORegistryIterateParents | kIORegistryIterateRecursively));
                if (!i)
                    continue;
                if (i.intValue == 2)
                    sensor = d;
                if (i.intValue == 0)
                    mcu = d;
                s.info("HID " + std::to_string(i.intValue) + " input / output",
                       std::to_string([prop(d, CFSTR(kIOHIDMaxInputReportSizeKey)) intValue]) + " / " +
                           std::to_string([prop(d, CFSTR(kIOHIDMaxOutputReportSizeKey)) intValue]) +
                           " bytes");
                s.info("USB location", hexcode(location));
                s.info("USB VID / PID", "3318 / 0426");
                for (NSString *k in @[ @"Product", @"Manufacturer", @"SerialNumber", @"VersionNumber" ]) {
                    NSString *v = [prop(d, (__bridge CFStringRef)k) description];
                    if (v.length)
                        s.info(k.UTF8String, v.UTF8String);
                }
            }
            Channel mc, sc;
            if (mcu && mc.open(mcu, 0, s))
                readMcu(mc, s, run);
            if (!sensor || !sc.open(sensor, 2, s)) {
                s.imu(sensor ? sc.error : "Sensor HID not found");
                s.calibration("Sensor interface unavailable");
                CFRelease(mgr);
                return;
            }
            // Pause to allow the read-only flash protocol to return segmented JSON.
            sc.request(0x19, {0}, run);
            if (sc.request(0x1a, {}, run) && sc.reply.size() >= 4)
                s.info("IMU static ID", hexcode(u32(sc.reply.data())));
            factory(sc, s, run);
            bool ack = sc.request(0x19, {1}, run);
            if (!ack)
                s.imu("Stream not acknowledged / " + sc.error);
            else if (s.snapshot().samples == 0)
                s.imu("Start acknowledged / waiting for samples");
            while (run && !sc.removed) {
                @autoreleasepool {
                    CFRunLoopRunInMode(kCFRunLoopDefaultMode, .025, false);
                }
            }
            if (ack && !sc.removed) {
                std::atomic<bool> cleanup{true};
                sc.request(0x19, {0}, cleanup, .12);
            }
            sc.close();
            mc.close();
            CFRelease(mgr);
        }
    }
};
Hid::Hid(State &s) : impl(new Impl{s, false, {}}) {}
Hid::~Hid() {
    stop();
}
void Hid::start() {
    stop();
    impl->run = true;
    impl->worker = std::thread([this] { impl->capture(); });
}
void Hid::stop() {
    impl->run = false;
    if (impl->worker.joinable())
        impl->worker.join();
}
} // namespace xr
