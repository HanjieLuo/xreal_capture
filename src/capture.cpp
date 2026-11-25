#include "capture.hpp"
#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <functional>
#include <iomanip>
#include <mach/mach_time.h>
#include <sstream>
#include <thread>

namespace xr {
Ns hostNow() {
    static const auto tb = [] {
        mach_timebase_info_data_t t{};
        mach_timebase_info(&t);
        return t;
    }();
    return static_cast<Ns>(static_cast<__uint128_t>(mach_absolute_time()) * tb.numer / tb.denom);
}
void Clock::clear() {
    bins.clear();
    bin = -1;
    fit = {};
}
void Clock::add(Ns x, Ns y) {
    if (x < 0 || y < 0)
        return;
    if (bins.empty())
        origin = x;
    Ns index = (x - origin) / 100000000;
    if (index < bin) {
        clear();
        origin = x;
        index = 0;
    }
    if (index == bin) {
        if (y - x < bins.back().second - bins.back().first)
            bins.back() = {x, y};
        return;
    }
    bin = index;
    bins.emplace_back(x, y);
    if (bins.size() > 200)
        bins.pop_front();
    if (bins.size() < 8)
        return;
    const auto [x0, y0] = bins.front();
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (auto [a, b] : bins) {
        double dx = (a - x0) * 1e-9, dy = (b - y0) * 1e-9;
        sx += dx;
        sy += dy;
        sxx += dx * dx;
        sxy += dx * dy;
    }
    const double n = bins.size(), denom = sxx - sx * sx / n;
    if (denom <= 0)
        return;
    double slope = (sxy - sx * sy / n) / denom, offset = (sy - slope * sx) / n;
    double residual = 0;
    for (auto [a, b] : bins) {
        double e = (b - y0) * 1e-9 - offset - (a - x0) * 1e-9 * slope;
        residual += e * e;
    }
    fit = {x0, y0 + static_cast<Ns>(offset * 1e9), slope, 1000 * std::sqrt(residual / n),
           std::abs(slope - 1) < 0.015};
}
Ns nearestEpoch(Ns low, Ns reference, int bits) {
    const Ns wrap = Ns{1} << bits;
    return low + std::llround(double(reference - low) / wrap) * wrap;
}
Ns Unwrapper::update(Ns v, Ns t, Ns reference) {
    // Nearest wrap to elapsed host time, including gaps longer than one 32-bit period.
    if (!seen) {
        seen = true;
        last = reference >= 0 ? nearestEpoch(v, reference, bits) : v;
    } else {
        Ns delta = static_cast<Ns>(v) - low;
        last += nearestEpoch(delta, t - host, bits);
    }
    low = v;
    host = t;
    return last;
}

// Block order from sean9061/xreal-air2ultra-camera (MIT); original table from myXreal.
static constexpr int Order[128] = {
    119, 54, 21, 0,  108, 22,  51,  63,  93,  99,  67,  7,   32, 112, 52,  43, 14, 35,  75,  116, 64,  71,
    44,  89, 18, 88, 26,  61,  70,  56,  90,  79,  87,  120, 81, 101, 121, 17, 72, 31,  53,  124, 127, 113,
    111, 36, 48, 19, 37,  83,  126, 74,  109, 5,   84,  41,  76, 30,  110, 29, 12, 115, 28,  102, 105, 62,
    103, 20, 3,  68, 49,  77,  117, 125, 106, 60,  69,  98,  9,  16,  78,  47, 40, 2,   118, 34,  13,  50,
    46,  80, 85, 66, 42,  123, 122, 96,  11,  25,  97,  39,  6,  86,  1,   8,  82, 92,  59,  104, 24,  15,
    73,  65, 38, 58, 10,  23,  33,  55,  57,  107, 100, 94,  27, 95,  45,  91, 4,  114};
static uint32_t le32(const uint8_t *p) {
    return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}
static uint16_t le16(const uint8_t *p) {
    return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}
static uint64_t le64(const uint8_t *p) {
    return le32(p) | (uint64_t(le32(p + 4)) << 32);
}
std::shared_ptr<Frame> decode(const uint8_t *base, size_t stride, Ns ptsAvsessionNs, Ns ptsHostNs, Ns arrivalHostNs) {
    if (!base || stride < 1280)
        return {};
    const uint8_t *m = base + 240 * stride;
    // Native YUY2 trailer. Check the image dimensions as an all-zero startup frame also has eye 0.
    const uint64_t stamp = le64(m);
    if (le16(m + 51) != 640 || le16(m + 53) != 480 || m[59] > 1 || stamp > INT64_MAX)
        return {};
    auto f = std::make_shared<Frame>();
    f->eye = m[59];
    f->seq = le16(m + 18);
    f->rawDeviceNs = static_cast<Ns>(stamp);
    std::copy_n(m, 640, f->telemetry.begin());
    f->ptsAvsessionNs = ptsAvsessionNs;
    f->ptsHostNs = ptsHostNs;
    f->arrivalHostNs = arrivalHostNs;
    std::vector<uint8_t> packed;
    if (stride != 1280) {
        packed.resize(Width * Height);
        for (int i = 0; i < 240; i++)
            std::memcpy(packed.data() + i * 1280, base + i * stride, 1280);
        base = packed.data();
    }
    constexpr int block = 2400;
    int phase = 0, lowest = INT32_MAX;
    for (int i = 0; i < 128; i++) {
        int sum = 0;
        const auto *start = base + Order[i] * block;
        for (int j = 0; j < 128; j++)
            sum += start[j];
        if (sum < lowest) {
            lowest = sum;
            phase = i;
        }
    }
    std::array<uint8_t, Width * Height> linear;
    for (int i = 0; i < 128; i++)
        std::memcpy(linear.data() + i * block, base + Order[(phase + i) % 128] * block, block);
    f->pixels.resize(Width * Height);
    for (int y = 0; y < Height; y++)
        for (int x = 0; x < Width; x++) {
            // Readout columns run in opposite directions on the two sensors.
            // Place each pixel directly in its factory-calibration image coordinates.
            const int u = f->eye == 0 ? x : Width - 1 - x;
            const int v = f->eye == 0 ? Height - 1 - y : y;
            f->pixels[v * Width + u] = linear[x * Height + y];
        }
    return f;
}
static int32_t signed24(const uint8_t *p) {
    int n = p[0] | p[1] << 8 | p[2] << 16;
    return (n ^ 0x800000) - 0x800000;
}
bool parseSample(const uint8_t *p, size_t n, Sample &s) {
    if (n < 42 || p[0] != 1 || p[1] != 2)
        return false;
    uint32_t gd = le32(p + 14), ad = le32(p + 29);
    if (!gd || !ad)
        return false;
    uint64_t t = le64(p + 4);
    if (t > INT64_MAX)
        return false;
    s.timestampDeviceNs = static_cast<Ns>(t);
    s.temp = 25.f + static_cast<int16_t>(p[2] | p[3] << 8) / 132.48f;
    double g = (p[12] | p[13] << 8) * 0.017453292519943295 / gd;
    double a = (p[27] | p[28] << 8) * 9.80665 / ad;
    for (int i = 0; i < 3; i++) {
        s.gyro[i] = signed24(p + 18 + 3 * i) * g;
        s.accel[i] = signed24(p + 33 + 3 * i) * a;
    }
    s.magneticUt.reset();
    // The v2 report repeats the previous vector between new magnetic observations.
    if (n >= 63 && p[62] == 1) {
        const uint32_t denominator = le32(p + 44);
        if (denominator) {
            const int zero = le16(p + 42);
            auto &axes = s.magneticUt.emplace();
            for (int i = 0; i < 3; ++i)
                axes[i] = 100.0 * (int(le16(p + 48 + 2 * i)) - zero) / denominator;
        }
    }
    return true;
}

// Leave unavailable optional measurements empty in CSV; all device timestamps are required.
static std::string optionalNs(Ns value) {
    return value < 0 ? std::string{} : std::to_string(value);
}

class Recorder {
    using Job = std::function<void()>;
    std::mutex mutex;
    std::condition_variable ready;
    struct Pending {
        Job work;
        size_t bytes;
    };
    std::deque<Pending> queue;
    size_t queuedBytes = 0;
    uint64_t nextFrameIndex = 0; // frame jobs are submitted under the State lock and written in FIFO order
    std::thread worker;
    bool ending = false;
    std::string failure;
    std::filesystem::path dir;
    std::ofstream frames, imu, mag, pairs, meta, hidReports;
    static std::ofstream output(const std::filesystem::path &p) {
        std::ofstream f;
        f.exceptions(std::ios::badbit | std::ios::failbit);
        f.open(p, std::ios::binary);
        return f;
    }
    void work() {
        for (;;) {
            Job j;
            {
                std::unique_lock<std::mutex> lk(mutex);
                ready.wait(lk, [&] { return ending || !queue.empty(); });
                if (queue.empty())
                    break;
                queuedBytes -= queue.front().bytes;
                j = std::move(queue.front().work);
                queue.pop_front();
            }
            try {
                j();
            } catch (const std::exception &e) {
                std::lock_guard<std::mutex> lk(mutex);
                failure = e.what();
                queue.clear();
                break;
            }
        }
    }

  public:
    explicit Recorder(const std::filesystem::path &p) : dir(p) {
        if (!std::filesystem::create_directory(dir))
            throw std::runtime_error("Recording needs a new directory");
        std::filesystem::create_directory(dir / "cam0");
        std::filesystem::create_directory(dir / "cam1");
        frames = output(dir / "frames.csv");
        imu = output(dir / "imu.csv");
        mag = output(dir / "mag.csv");
        pairs = output(dir / "pairs.csv");
        meta = output(dir / "telemetry.bin");
        hidReports = output(dir / "imu_reports.bin");
        frames << "eye,seq,pts_avsession_ns,pts_host_ns,"
                  "arrival_host_ns,estimated_host_ns,"
                  "filename,telemetry_offset,raw_counter_u40_ns,timestamp_device_ns,exposure_duration_ns\n";
        imu << "timestamp_device_ns,arrival_host_ns,estimated_host_ns,gx_rad_s,gy_rad_s,gz_rad_s,ax_m_s2,ay_m_s2,az_m_s2,"
               "temperature_c,raw_offset,raw_bytes\n";
        mag << "timestamp_device_ns,arrival_host_ns,estimated_host_ns,mx_uT,my_uT,mz_uT,raw_offset,raw_bytes\n";
        pairs << "cam0_frame_index,cam1_frame_index,"
                 "cam0_timestamp_device_ns,cam1_timestamp_device_ns\n";
        worker = std::thread([this] { work(); });
    }
    std::string error() {
        std::lock_guard<std::mutex> lk(mutex);
        return failure;
    }
    void fail(const char *reason) {
        std::lock_guard<std::mutex> lk(mutex);
        if (failure.empty())
            failure = reason;
    }
    bool submit(Job j, size_t bytes = 0) {
        std::lock_guard<std::mutex> lk(mutex);
        if (!failure.empty() || ending)
            return false;
        if (queue.size() >= 4096 || queuedBytes + bytes > 64 * 1024 * 1024) {
            failure = "Recorder overrun: recording is incomplete";
            return false;
        }
        queuedBytes += bytes;
        queue.push_back({std::move(j), bytes});
        ready.notify_one();
        return true;
    }
    std::optional<uint64_t> image(Picture f) {
        bool queued = submit(
            [this, f] {
                const std::string stem = "cam" + std::to_string(f->eye) + "/" + std::to_string(f->timestampDeviceNs);
                std::string path = stem + ".pgm";
                for (size_t occurrence = 2; std::filesystem::exists(dir / path); ++occurrence)
                    path = stem + "_" + std::to_string(occurrence) + ".pgm";
                auto image = output(dir / path);
                image << "P5\n480 640\n255\n";
                image.write(reinterpret_cast<const char *>(f->pixels.data()), f->pixels.size());
                image.close();
                auto offset = meta.tellp();
                meta.write(reinterpret_cast<const char *>(f->telemetry.data()), 640);
                frames << f->eye << ',' << f->seq
                       << ',' << optionalNs(f->ptsAvsessionNs) << ',' << optionalNs(f->ptsHostNs) << ',' << f->arrivalHostNs
                       << ',' << optionalNs(f->estimatedHostNs) << ',' << path << ',' << offset << ',' << f->rawCounterU40Ns()
                       << ',' << f->timestampDeviceNs << ',' << (f->exposureDurationNs > 0 ? f->exposureDurationNs : -1) << '\n';
            },
            Width * Height + 640);
        if (!queued)
            return std::nullopt;
        return nextFrameIndex++;
    }
    void pair(std::array<uint64_t, 2> indices, const std::array<Picture, 2> &eyes) {
        submit([this, indices, leftTime = eyes[0]->timestampDeviceNs, rightTime = eyes[1]->timestampDeviceNs] {
            pairs << indices[0] << ',' << indices[1] << ',' << leftTime << ',' << rightTime << '\n';
        });
    }
    void sample(Sample s, const uint8_t *p, size_t n) {
        std::vector<uint8_t> raw;
        if (p && n)
            raw.assign(p, p + n);
        submit([this, s, raw = std::move(raw)] {
            auto offset = hidReports.tellp();
            if (!raw.empty())
                hidReports.write(reinterpret_cast<const char *>(raw.data()), raw.size());
            imu << std::setprecision(9) << s.timestampDeviceNs << ',' << s.arrivalHostNs << ',' << optionalNs(s.estimatedHostNs);
            for (float v : s.gyro)
                imu << ',' << v;
            for (float v : s.accel)
                imu << ',' << v;
            imu << ',' << s.temp << ',' << offset << ',' << raw.size() << '\n';
            if (s.magneticUt) {
                mag << std::setprecision(9) << s.timestampDeviceNs << ',' << s.arrivalHostNs << ','
                    << optionalNs(s.estimatedHostNs);
                for (float component : *s.magneticUt)
                    mag << ',' << component;
                mag << ',' << offset << ',' << raw.size() << '\n';
            }
        });
    }
    void finish(const Snapshot &s) {
        {
            std::lock_guard<std::mutex> lk(mutex);
            ending = true;
            ready.notify_one();
        }
        if (worker.joinable())
            worker.join();
        try {
            frames.close();
            imu.close();
            mag.close();
            meta.close();
            pairs.close();
            hidReports.close();
            auto info = output(dir / "device.txt");
            for (auto &[k, v] : s.info)
                info << k << " = " << v << '\n';
            info << "record_start_device_ns = " << s.recordStartDeviceNs
                 << "\nrecord_start_host_ns = " << s.recordStartHostNs << '\n';
            info << "Camera = " << s.video << "\nIMU = " << s.imu << "\nCalibration = " << s.calibration
                 << "\nRecording error = " << failure << '\n';
            info.close();
            if (!s.json.empty()) {
                auto f = output(dir / "factory_calibration.json");
                f << s.json;
                f.close();
            }
        } catch (const std::exception &e) {
            failure = e.what();
        }
    }
    ~Recorder() {
        if (worker.joinable())
            finish({});
    }
};
Snapshot State::snapshot() {
    std::lock_guard<std::mutex> lk(lock);
    if (writer)
        data.fileError = writer->error();
    return data;
}
void State::frame(std::shared_ptr<Frame> f) {
    std::lock_guard<std::mutex> lk(lock);
    constexpr Ns maxAge = 250000000, maxResidual = 120000000;
    Ns reference = -1;
    bool haveRecentImu = false;
    if (!data.history.empty() && f->ptsHostNs >= 0) {
        const auto &imu = data.history.back();
        Ns age = f->ptsHostNs - imu.arrivalHostNs;
        haveRecentImu = std::abs(age) < maxAge;
        if (haveRecentImu) {
            Ns predicted = imu.timestampDeviceNs + age;
            Ns candidate = f->rawDeviceNs;
            if (candidate >= 0 && std::abs(predicted - candidate) < maxResidual) {
                reference = candidate;
                data.transportMs = (predicted - candidate) * 1e-6;
            }
        }
    }
    f->timestampCameraNs = unwrap.update(f->rawCounterU40Ns(), f->arrivalHostNs, reference);
    if (reference >= 0) {
        data.deviceEpochOffset = reference - f->timestampCameraNs;
        if (writer && *data.deviceEpochOffset != recordEpochOffset)
            writer->fail("Device clock epoch changed during recording");
    } else {
        // Bridge a missing reference only while adjacent camera and host times still agree.
        Ns elapsed = f->arrivalHostNs - data.lastCamera;
        Ns cameraElapsed = f->timestampCameraNs - lastCameraTick;
        if (haveRecentImu || elapsed < 0 || elapsed >= maxAge || std::abs(cameraElapsed - elapsed) >= maxResidual)
            data.deviceEpochOffset.reset();
    }
    lastCameraTick = f->timestampCameraNs;
    if (data.deviceEpochOffset && f->rawDeviceNs - f->timestampCameraNs != *data.deviceEpochOffset)
        data.deviceEpochOffset.reset();
    if (data.deviceEpochOffset)
        f->timestampDeviceNs = f->rawDeviceNs;
    // One anchor per pair: the two USB deliveries are staggered and order can change.
    if (!data.firstCamera)
        data.firstCamera = f->arrivalHostNs;
    data.lastCamera = f->arrivalHostNs;
    data.frames[f->eye]++;
    auto &exposures = data.exposures[f->eye];
    while (!exposures.empty() && f->arrivalHostNs - exposures.front().arrivalHostNs > exposureWindowNs)
        exposures.pop_front();
    exposures.push_back({f->arrivalHostNs, f->exposureDurationNs});
    while (!waiting.empty() && f->arrivalHostNs - waiting.front().picture->arrivalHostNs > 150000000) {
        waiting.pop_front();
        data.unmatched++;
    }
    auto it = std::find_if(waiting.begin(), waiting.end(),
                           [&](const auto &a) { return a.picture->seq == f->seq && a.picture->eye != f->eye; });
    Picture other;
    std::optional<uint64_t> otherIndex;
    if (it != waiting.end()) {
        other = it->picture;
        otherIndex = it->frameIndex;
        waiting.erase(it);
        data.pairs++;
        auto &first = other->arrivalHostNs < f->arrivalHostNs ? *other : *f;
        if (first.ptsHostNs >= 0)
            camClock.add(first.timestampCameraNs, first.ptsHostNs);
        data.pictures[f->eye] = f;
        data.pictures[other->eye] = other;
    }
    data.camFit = camClock.fit;
    f->estimatedHostNs = camClock.fit.map(f->timestampCameraNs);
    data.video = "Streaming";
    if (!writer && !data.recordPath.empty() && reference >= 0 && f->arrivalHostNs >= requestHostNs) {
        try {
            writer = std::make_shared<Recorder>(data.recordPath);
            data.recordStartDeviceNs = f->timestampDeviceNs;
            data.recordStartHostNs = f->arrivalHostNs;
            recordEpochOffset = *data.deviceEpochOffset;
        } catch (const std::exception &e) {
            data.recordPath.clear();
            data.fileError = e.what();
        }
    }
    std::optional<uint64_t> frameIndex;
    if (withinRecording(f->timestampDeviceNs, f->arrivalHostNs))
        frameIndex = writer->image(f);
    if (!other) {
        waiting.push_back({f, frameIndex});
    } else if (frameIndex && otherIndex) {
        std::array<uint64_t, 2> indices{};
        indices[f->eye] = *frameIndex;
        indices[other->eye] = *otherIndex;
        writer->pair(indices, data.pictures);
    }
}
bool State::withinRecording(Ns device, Ns host) const {
    return writer && device >= data.recordStartDeviceNs && host >= data.recordStartHostNs;
}
void State::sample(Sample s, const uint8_t *raw, size_t size) {
    std::lock_guard<std::mutex> lk(lock);
    if (!data.history.empty() && s.timestampDeviceNs < data.history.back().timestampDeviceNs) {
        if (writer)
            writer->fail("IMU device clock moved backwards during recording");
        imuClock.clear();
        camClock.clear();
        data.deviceEpochOffset.reset();
        unwrap = Unwrapper{};
        waiting.clear();
    }
    imuClock.add(s.timestampDeviceNs, s.arrivalHostNs);
    s.estimatedHostNs = imuClock.fit.map(s.timestampDeviceNs);
    data.imuFit = imuClock.fit;
    if (!data.firstImu)
        data.firstImu = s.arrivalHostNs;
    data.lastImu = s.arrivalHostNs;
    data.samples++;
    data.imu = "Streaming";
    if (data.history.size() >= 600)
        data.history.pop_front();
    data.history.push_back(s);
    if (withinRecording(s.timestampDeviceNs, s.arrivalHostNs))
        writer->sample(s, raw, size);
}
void State::badFrame(bool osDrop) {
    std::lock_guard<std::mutex> lk(lock);
    if (osDrop)
        data.dropped++;
    else
        data.rejected++;
}
void State::info(std::string k, std::string v) {
    std::lock_guard<std::mutex> lk(lock);
    data.info[std::move(k)] = std::move(v);
}
void State::cameraControls(const CameraControls &controls) {
    std::lock_guard<std::mutex> lk(lock);
    data.controls = controls;
}
void State::video(std::string s) {
    std::lock_guard<std::mutex> lk(lock);
    data.video = std::move(s);
}
void State::imu(std::string s) {
    std::lock_guard<std::mutex> lk(lock);
    data.imu = std::move(s);
}
void State::calibration(std::string s, std::string j, std::string pretty, std::string summary) {
    std::lock_guard<std::mutex> lk(lock);
    data.calibration = std::move(s);
    data.json = std::move(j);
    data.pretty = std::move(pretty);
    data.calibrationSummary = std::move(summary);
}
bool State::record(const std::filesystem::path &p, std::string &error) {
    std::lock_guard<std::mutex> lk(lock);
    if (!data.recordPath.empty()) {
        error = "Recording already requested";
        return false;
    }
    try {
        if (p.empty() || std::filesystem::exists(std::filesystem::symlink_status(p))) {
            error = "Recording needs a new directory";
            return false;
        }
        requestHostNs = hostNow();
        data.recordStartDeviceNs = data.recordStartHostNs = -1;
        data.recordPath = p.string();
        data.fileError.clear();
        return true;
    } catch (const std::exception &e) {
        error = e.what();
        return false;
    }
}
void State::stopRecording() {
    std::shared_ptr<Recorder> old;
    Snapshot s;
    {
        std::lock_guard<std::mutex> lk(lock);
        old = std::move(writer);
        for (auto &pending : waiting)
            pending.frameIndex.reset(); // a live match can cross sessions, a recorded pair cannot
        data.recordPath.clear();
        s = data;
    }
    if (old) {
        old->finish(s);
        std::lock_guard<std::mutex> lk(lock);
        if (data.recordPath.empty())
            data.fileError = old->error();
    }
}
void State::reset() {
    std::lock_guard<std::mutex> lk(lock);
    if (!data.recordPath.empty())
        return;
    data = {};
    camClock.clear();
    imuClock.clear();
    unwrap = Unwrapper{};
    waiting.clear();
    lastCameraTick = 0;
}
} // namespace xr
