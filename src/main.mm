#import <Foundation/Foundation.h>
#include "capture.hpp"
#include "recording_path.hpp"
#include <algorithm>
#include <iostream>
#include <iomanip>
#include <cstdlib>
#include <cmath>
#include <csignal>
namespace {
volatile std::sig_atomic_t stopRequested = 0;
void stopProbe(int) {
    stopRequested = 1;
}
} // namespace
int main(int argc, char **argv) {
    @autoreleasepool {
        xr::State state;
        xr::Camera camera(state);
        xr::Hid hid(state);
        if (argc == 1 || (argc == 2 && std::string(argv[1]).rfind("-psn_", 0) == 0))
            return xr::dashboard(state, camera, hid);
        const char *usage = "Usage: xreal_capture [--probe SECONDS [--record [NEW_DIRECTORY]]]\n"
                            "  --record alone creates a timestamped session in the project's data directory.\n";
        if (argc == 2 && std::string(argv[1]) == "--help") {
            std::cout << usage;
            return 0;
        }
        const bool recordRequested = argc == 4 || argc == 5;
        if ((argc != 3 && !recordRequested) || std::string(argv[1]) != "--probe" ||
            (recordRequested && std::string(argv[3]) != "--record")) {
            std::cerr << usage;
            return 64;
        }
        char *end = nullptr;
        double sec = std::strtod(argv[2], &end);
        if (*end || !std::isfinite(sec) || sec <= 0 || sec > 86400) {
            std::cerr << usage;
            return 64;
        }
        if (recordRequested) {
            std::filesystem::path directory;
            if (argc == 5) {
                directory = argv[4];
            } else {
                NSError *pathError = nil;
                NSURL *parent = xr::defaultRecordingDirectory(&pathError);
                if (!parent) {
                    std::cerr << "Cannot open the data directory: " << pathError.localizedDescription.UTF8String << '\n';
                    return 1;
                }
                directory = [parent URLByAppendingPathComponent:xr::suggestedRecordingName()
                                                   isDirectory:YES].fileSystemRepresentation;
            }
            std::string error;
            if (!state.record(directory, error)) {
                std::cerr << error << '\n';
                return 1;
            }
            std::cout << "record_path=" << directory.string() << std::endl;
        }
        std::signal(SIGINT, stopProbe);
        std::signal(SIGTERM, stopProbe);
        camera.start();
        hid.start();
        auto until = xr::hostNow() + static_cast<xr::Ns>(sec * 1e9);
        while (!stopRequested && xr::hostNow() < until) {
            @autoreleasepool {
                [[NSRunLoop currentRunLoop] runUntilDate:[NSDate dateWithTimeIntervalSinceNow:.05]];
            }
        }
        camera.stop();
        hid.stop();
        state.stopRecording();
        auto s = state.snapshot();
        for (auto &[k, v] : s.info)
            std::cout << k << " = " << v << '\n';
        std::cout << "Live input totals\nCamera = " << s.video << "\ncam0=" << s.frames[0] << " cam1=" << s.frames[1]
                  << " pairs=" << s.pairs << " invalid=" << s.rejected << " os_drops=" << s.dropped
                  << "\nIMU = " << s.imu << "\nsamples=" << s.samples << " frequency_hz="
                  << (s.lastImu > s.firstImu ? (s.samples - 1) * 1e9 / (s.lastImu - s.firstImu) : 0)
                  << "\nCalibration = " << s.calibration << '\n';
        for (auto entry : {std::pair{"camera", s.camFit}, std::pair{"imu", s.imuFit}}) {
            const auto &fit = entry.second;
            std::cout << entry.first << "_host_fit ready=" << fit.ready
                      << " drift_ppm=" << (fit.slope - 1) * 1e6 << " rms_ms=" << fit.rmsMs << '\n';
        }
        if (s.pictures[0] && s.pictures[1]) {
            if (s.pictures[0]->timestampDeviceNs >= 0)
                std::cout << "cam0_timestamp_device_ns=" << s.pictures[0]->timestampDeviceNs << ' ';
            std::cout << "stereo_delta_us=" << (s.pictures[1]->timestampCameraNs - s.pictures[0]->timestampCameraNs) / 1000.
                      << " host_pts_residual_ms=" << s.transportMs << '\n';
        }
        if (!s.history.empty()) {
            auto m = s.history.back();
            std::cout << "Last gyro (rad/s) " << m.gyro[0] << ' ' << m.gyro[1] << ' ' << m.gyro[2]
                      << "\nLast accel (m/s^2) " << m.accel[0] << ' ' << m.accel[1] << ' ' << m.accel[2]
                      << "\nTemperature (C) " << m.temp << '\n';
            auto mag = std::find_if(s.history.rbegin(), s.history.rend(),
                                    [](const auto &v) { return v.magneticUt.has_value(); });
            if (mag != s.history.rend()) {
                const auto &v = *mag->magneticUt;
                std::cout << "Last fresh magnetic field (uT) " << v[0] << ' ' << v[1] << ' ' << v[2] << '\n';
            }
        }
        if (!s.fileError.empty()) {
            std::cerr << s.fileError << '\n';
            return 1;
        }
        if (recordRequested && s.recordStartDeviceNs < 0) {
            std::cerr << "Recording did not start: no camera frame with a matching IMU clock reference.\n";
            return 2;
        }
        if (recordRequested)
            std::cout << "record_start_device_ns=" << s.recordStartDeviceNs << '\n';
        return s.pairs && s.samples && !s.json.empty() ? 0 : 2;
    }
}
