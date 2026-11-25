#pragma once
#include <array>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace xr {
constexpr int Width = 480, Height = 640;
using Ns = int64_t;
Ns hostNow();
struct Frame {
    int eye = 0;
    uint16_t seq = 0;
    Ns rawDeviceNs = 0, timestampDeviceNs = -1;
    Ns rawCounterU40Ns() const { return rawDeviceNs & ((Ns{1} << 40) - 1); }
    Ns exposureDurationNs = -1;
    Ns timestampCameraNs = 0, ptsAvsessionNs = -1, ptsHostNs = -1, arrivalHostNs = 0, estimatedHostNs = -1;
    std::array<uint8_t, 640> telemetry{};
    std::vector<uint8_t> pixels;
};
using Picture = std::shared_ptr<const Frame>;
struct Sample {
    Ns timestampDeviceNs = 0, arrivalHostNs = 0, estimatedHostNs = -1;
    std::array<float, 3> gyro{}, accel{};
    std::optional<std::array<float, 3>> magneticUt; // only a fresh observation in this report
    float temp = 0;
};
struct ExposurePoint {
    Ns arrivalHostNs, durationNs;
};
constexpr Ns exposureWindowNs = 5000000000LL;
struct Fit {
    Ns x = 0, y = 0;
    double slope = 1, rmsMs = 0;
    bool ready = false;
    Ns map(Ns t) const {
        return ready ? y + static_cast<Ns>((t - x) * slope) : -1;
    }
};
// Keep the fastest delivery in each time bin to limit positive USB scheduling jitter.
class Clock {
    std::deque<std::pair<Ns, Ns>> bins;
    Ns bin = -1, origin = 0;

  public:
    Fit fit;
    void add(Ns device, Ns host);
    void clear();
};
class Unwrapper {
    bool seen = false;
    Ns low = 0;
    Ns last = 0, host = 0;
    int bits;

  public:
    explicit Unwrapper(int width = 40) : bits(width) {}
    Ns update(Ns value, Ns arrival, Ns reference = -1);
};
Ns nearestEpoch(Ns low, Ns reference, int bits);
std::shared_ptr<Frame> decode(const uint8_t *base, size_t stride, Ns ptsAvsessionNs, Ns ptsHostNs, Ns arrivalHostNs);
bool parseSample(const uint8_t *p, size_t n, Sample &out);
enum class UvcControl { Mode, Exposure, Gain };
struct UvcRange {
    int value = -1, minimum = -1, maximum = -1;
    bool writable = false;
};
struct CameraControls {
    int mode = -1, modes = 0;
    bool modeWritable = false, pending = false;
    UvcRange exposure, gain;
    std::string feedback;
};
struct Snapshot {
    CameraControls controls;
    std::string video = "Looking for XREAL UVC", imu = "Looking for sensor HID", calibration = "Not read",
                json, pretty, calibrationSummary;
    std::map<std::string, std::string> info;
    std::array<Picture, 2> pictures{};
    uint64_t frames[2]{}, rejected = 0, dropped = 0, pairs = 0, unmatched = 0, samples = 0;
    Ns firstCamera = 0, lastCamera = 0, firstImu = 0, lastImu = 0;
    Fit camFit, imuFit;
    std::optional<Ns> deviceEpochOffset;
    double transportMs = 0;
    std::deque<Sample> history;
    std::array<std::deque<ExposurePoint>, 2> exposures;
    std::string recordPath, fileError;
    Ns recordStartDeviceNs = -1, recordStartHostNs = -1;
};
class Recorder;
class State {
    std::mutex lock;
    Snapshot data;
    Clock camClock, imuClock;
    Unwrapper unwrap;
    Ns requestHostNs = 0, recordEpochOffset = 0, lastCameraTick = 0;
    bool withinRecording(Ns device, Ns host) const;
    struct WaitingFrame {
        Picture picture;
        std::optional<uint64_t> frameIndex;
    };
    std::deque<WaitingFrame> waiting;
    std::shared_ptr<Recorder> writer;

  public:
    Snapshot snapshot();
    void frame(std::shared_ptr<Frame> f);
    void sample(Sample s, const uint8_t *raw = nullptr, size_t size = 0);
    void badFrame(bool osDrop = false);
    void info(std::string k, std::string v);
    void cameraControls(const CameraControls &controls);
    void video(std::string s);
    void imu(std::string s);
    void calibration(std::string status, std::string json = {}, std::string pretty = {},
                     std::string summary = {});
    bool record(const std::filesystem::path &dir, std::string &error);
    void stopRecording();
    void reset();
};
class Camera {
  public:
    Camera(State &);
    void setControl(UvcControl control, int value);
    void refreshControls();
    ~Camera();
    void start();
    void stop();

  private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
class Hid {
  public:
    Hid(State &);
    ~Hid();
    void start();
    void stop();

  private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
int dashboard(State &, Camera &, Hid &);
} // namespace xr
