#include "capture.hpp"
#include <cmath>
#include <iostream>
#define CHECK(expr)                                                                                          \
    do {                                                                                                     \
        if (!(expr)) {                                                                                       \
            std::cerr << "Failed: " << #expr << "\n";                                                        \
            return 1;                                                                                        \
        }                                                                                                    \
    } while (0)
bool checkExposureAttachments();
int main() {
    CHECK(checkExposureAttachments());
    xr::Unwrapper u(32);
    CHECK(xr::nearestEpoch(7, (1LL << 40) + 10, 40) == (1LL << 40) + 7);
    CHECK(u.update(0xfffffff0, 100) == 0xfffffff0LL);
    CHECK(u.update(0x20, 148) == 0x100000020LL);
    CHECK(u.update(0x10, 160) == 0x100000010LL); // later USB arrival can belong to the earlier eye
    xr::Clock fit;
    for (int i = 0; i < 1000; i++) {
        int64_t t = i * 10000000LL;
        fit.add(t, t + 2000000000000LL + t / 10000 + (i % 4) * 50000);
    }
    CHECK(fit.fit.ready && std::abs(fit.fit.slope - 1.0001) < 0.0001);
    uint8_t b[64] = {1, 2};
    b[4] = 10;
    b[12] = 1;
    b[14] = 1;
    b[27] = 1;
    b[29] = 1;
    b[33] = 1;
    b[18] = b[19] = b[20] = 255;
    xr::Sample s;
    CHECK(xr::parseSample(b, sizeof b, s) && std::abs(s.gyro[0] + .0174533) < 1e-5 &&
          std::abs(s.accel[0] - 9.80665) < 1e-4);
    b[43] = 0x80; // zero = 32768, denominator = 1024
    b[45] = 4;
    b[49] = 0x84;
    b[51] = 0x7e;
    b[53] = 0x80;
    b[62] = 1;
    CHECK(xr::parseSample(b, 63, s) && s.magneticUt &&
          (*s.magneticUt)[0] == 100 && (*s.magneticUt)[1] == -50 && (*s.magneticUt)[2] == 0);
    CHECK(xr::parseSample(b, 62, s) && !s.magneticUt);
    b[62] = 0;
    CHECK(xr::parseSample(b, sizeof b, s) && !s.magneticUt);
    b[62] = 1;
    b[45] = 0;
    CHECK(xr::parseSample(b, sizeof b, s) && !s.magneticUt);
    b[29] = 0;
    CHECK(!xr::parseSample(b, sizeof b, s));
    size_t stride = 1312;
    std::vector<uint8_t> raw(241 * stride);
    auto m = raw.data() + 240 * stride;
    // In the block table, physical block 119 starts the image and block 54 follows it.
    for (size_t k = 0; k < 307200; ++k) {
        const size_t block = k / 2400;
        const size_t offset = k % 2400;
        uint8_t value = 57;
        if (block == 119 && offset < 128)
            value = 0;
        if (block == 54 && offset < 4)
            value = uint8_t(91 + offset);
        raw[k / 1280 * stride + k % 1280] = value;
    }
    m[0] = 0x34;
    m[1] = 0x12;
    m[2] = 0x78;
    m[3] = 0x56;
    m[4] = 0xab;
    m[5] = 0x12;
    m[18] = 0xff;
    m[19] = 0x02;
    m[51] = 0x80;
    m[52] = 0x02;
    m[53] = 0xe0;
    m[54] = 0x01;
    m[59] = 1;
    m[640] = 0x68;
    auto f = xr::decode(raw.data(), stride, 123, 124, 125);
    CHECK(f && f->seq == 0x2ff && f->eye == 1 && f->pixels.size() == 480 * 640);
    CHECK(f->rawDeviceNs == 0x12ab56781234LL && f->rawCounterU40Ns() == 0xab56781234LL);
    for (int eye : {0, 1}) {
        m[59] = eye;
        auto decoded = xr::decode(raw.data(), stride, 0, 0, 0);
        CHECK(decoded && decoded->eye == eye);
        for (int i = 0; i < 4; ++i) {
            const int dest = eye ? (480 + i) * xr::Width + 476 : (159 - i) * xr::Width + 3;
            CHECK(decoded->pixels[dest] == 91 + i);
        }
        for (int i = 0; i < 128; ++i)
            CHECK(decoded->pixels[eye ? i * xr::Width + 479 : (639 - i) * xr::Width] == 0);
        CHECK(decoded->pixels[eye ? 128 * xr::Width + 479 : 511 * xr::Width] == 57);
    }
    m[59] = 2;
    CHECK(!xr::decode(raw.data(), stride, 0, 0, 0));
    xr::State state;
    auto mk = [](int id, int eye, int ms) {
        auto f = std::make_shared<xr::Frame>();
        f->seq = id;
        f->eye = eye;
        f->arrivalHostNs = ms * 1000000;
        return f;
    };
    state.frame(mk(65535, 1, 1));
    state.frame(mk(65535, 0, 8));
    state.frame(mk(0, 0, 30));
    state.frame(mk(1, 1, 65));
    state.frame(mk(1, 0, 73));
    state.frame(mk(2, 1, 210));
    auto snap = state.snapshot();
    CHECK(snap.pairs == 2 && snap.unmatched == 1 && snap.pictures[0]->seq == 1);
    // Repeated stamps, a real 40-bit rollover and an IMU epoch already beyond the first wrap.
    const xr::Ns wrap = 1LL << 40;
    // Start the camera before the IMU, several wraps after the glasses booted.
    xr::State lateImu;
    for (int i = 0; i <= 24; ++i) {
        auto frame = std::make_shared<xr::Frame>();
        frame->seq = i;
        frame->rawDeviceNs = 3 * wrap + 1000 + i * 33333333LL;
        frame->arrivalHostNs = frame->ptsHostNs = 5000000000LL + frame->rawCounterU40Ns();
        if (i > 0) {
            xr::Sample imu;
            imu.timestampDeviceNs = 3 * wrap + frame->rawCounterU40Ns();
            imu.arrivalHostNs = frame->arrivalHostNs;
            lateImu.sample(imu);
        }
        lateImu.frame(frame);
        CHECK(frame->timestampCameraNs == frame->rawCounterU40Ns());
        CHECK(frame->timestampDeviceNs == (i == 0 ? -1 : 3 * wrap + frame->rawCounterU40Ns()));
    }
    // An unavailable PTS can be bridged while the camera clock stays continuous.
    for (int i : {25, 45}) {
        auto frame = std::make_shared<xr::Frame>();
        frame->rawDeviceNs = 3 * wrap + 1000 + i * 33333333LL;
        frame->arrivalHostNs = 5000000000LL + frame->rawCounterU40Ns();
        lateImu.frame(frame);
        CHECK(frame->timestampDeviceNs == (i == 25 ? 3 * wrap + frame->rawCounterU40Ns() : -1));
    }
    // Identical low 40 bits cannot validate an incorrect high part of the native timestamp.
    xr::State epochCheck;
    xr::Sample epochImu;
    epochImu.timestampDeviceNs = 3 * wrap + 17;
    epochImu.arrivalHostNs = 1000;
    epochCheck.sample(epochImu);
    auto wrongEpoch = std::make_shared<xr::Frame>();
    wrongEpoch->rawDeviceNs = 2 * wrap + 17;
    wrongEpoch->ptsHostNs = wrongEpoch->arrivalHostNs = epochImu.arrivalHostNs;
    epochCheck.frame(wrongEpoch);
    CHECK(wrongEpoch->timestampDeviceNs == -1);
    auto directory = std::filesystem::temp_directory_path() / ("xreal-record-" + std::to_string(xr::hostNow()));
    xr::State recorder;
    std::string error;
    CHECK(recorder.record(directory, error));
    CHECK(!recorder.record(directory, error));
    recorder.stopRecording();
    CHECK(!std::filesystem::exists(directory));
    CHECK(recorder.record(directory, error));
    xr::Ns arrival = xr::hostNow();
    auto sendFrame = [&](int eye, int seq, xr::Ns raw, xr::Ns delta, xr::Ns exposure = -1) {
        auto frame = std::make_shared<xr::Frame>();
        frame->eye = eye;
        frame->seq = seq;
        frame->rawDeviceNs = raw;
        frame->arrivalHostNs = frame->ptsHostNs = arrival + delta;
        frame->pixels.assign(xr::Width * xr::Height, uint8_t(seq));
        frame->exposureDurationNs = exposure;
        recorder.frame(frame);
        return frame;
    };
    auto sendImu = [&](xr::Ns device, xr::Ns hostDelta, uint8_t tag, bool freshMag = false) {
        xr::Sample sample;
        sample.timestampDeviceNs = device;
        sample.arrivalHostNs = arrival + hostDelta;
        if (freshMag)
            sample.magneticUt = std::array<float, 3>{-1.5f, 0.f, 2.25f};
        recorder.sample(sample, &tag, 1);
    };
    // This eye has the same sequence as the first recorded image; it must never enter pairs.csv.
    CHECK(sendFrame(1, 0, 2 * wrap - 22, 0)->timestampDeviceNs == -1);
    sendImu(2 * wrap - 20, 5, 'A');
    CHECK(!std::filesystem::exists(directory));
    auto first = sendFrame(0, 0, 2 * wrap - 10, 20, 6000000);
    CHECK(first->timestampDeviceNs == 2 * wrap - 10);
    CHECK(recorder.snapshot().exposures[0].back().durationNs == 6000000);
    CHECK(recorder.snapshot().recordStartDeviceNs == first->timestampDeviceNs);
    CHECK(recorder.snapshot().recordStartHostNs == arrival + 20);
    sendFrame(0, 1, 2 * wrap + 5, 35, 3600000);
    sendFrame(0, 2, 2 * wrap + 5, 50, 0);
    sendFrame(1, 2, 2 * wrap + 9, 65);
    // Fresh IMU contradicts the frame stamp. No PGM or telemetry record is allowed for it.
    CHECK(sendFrame(0, 3, 2 * wrap + 950000000, 80)->timestampDeviceNs < 0);
    sendImu(2 * wrap - 15, 85, 'B', true); // sampled before the first frame
    sendImu(2 * wrap - 8, 18, 'C');  // delayed callback with an earlier host arrival
    sendImu(2 * wrap + 20, 100, 'D');
    sendImu(2 * wrap + 21, 101, 'E', true);
    recorder.stopRecording();
    CHECK(recorder.snapshot().fileError.empty());
    std::ifstream index(directory / "frames.csv");
    std::string line;
    CHECK(std::getline(index, line) && line ==
          "eye,seq,pts_avsession_ns,pts_host_ns,arrival_host_ns,"
          "estimated_host_ns,filename,telemetry_offset,raw_counter_u40_ns,timestamp_device_ns,exposure_duration_ns");
    for (int i = 0; i < 3; ++i) {
        auto stem = std::to_string(i == 0 ? 2 * wrap - 10 : 2 * wrap + 5);
        std::string file = "cam0/" + stem + (i == 2 ? "_2.pgm" : ".pgm");
        CHECK(std::getline(index, line) && line.find("," + file + ",") != std::string::npos);
        const std::array<xr::Ns, 3> expectedExposure{6000000, 3600000, -1};
        CHECK(line.substr(line.rfind(',') + 1) == std::to_string(expectedExposure[i]));
        std::ifstream pgm(directory / file, std::ios::binary);
        CHECK(pgm.seekg(-1, std::ios::end) && pgm.get() == i);
    }
    CHECK(std::getline(index, line) && line.find(",cam1/" + std::to_string(2 * wrap + 9) + ".pgm,") != std::string::npos);
    CHECK(line.substr(line.rfind(',') + 1) == "-1");
    CHECK(!std::getline(index, line));
    std::ifstream imu(directory / "imu.csv");
    CHECK(std::getline(imu, line) && line ==
          "timestamp_device_ns,arrival_host_ns,estimated_host_ns,gx_rad_s,gy_rad_s,gz_rad_s,ax_m_s2,ay_m_s2,az_m_s2,"
          "temperature_c,raw_offset,raw_bytes");
    CHECK(std::getline(imu, line) && line.find(std::to_string(2 * wrap + 20) + "," +
                                               std::to_string(arrival + 100) + ",,") == 0);
    CHECK(std::getline(imu, line) && line == std::to_string(2 * wrap + 21) + "," +
          std::to_string(arrival + 101) + ",,0,0,0,0,0,0,0,1,1");
    CHECK(!std::getline(imu, line));
    const std::string magHeader =
        "timestamp_device_ns,arrival_host_ns,estimated_host_ns,mx_uT,my_uT,mz_uT,raw_offset,raw_bytes";
    std::ifstream mag(directory / "mag.csv");
    CHECK(std::getline(mag, line) && line == magHeader);
    CHECK(std::getline(mag, line) && line == std::to_string(2 * wrap + 21) + "," +
          std::to_string(arrival + 101) + ",,-1.5,0,2.25,1,1");
    CHECK(!std::getline(mag, line));
    std::ifstream rawImu(directory / "imu_reports.bin", std::ios::binary);
    CHECK(rawImu.get() == 'D' && rawImu.get() == 'E' && rawImu.get() == EOF);
    CHECK(std::filesystem::file_size(directory / "telemetry.bin") == 4 * 640);
    CHECK(std::distance(std::filesystem::directory_iterator(directory / "cam0"),
                        std::filesystem::directory_iterator{}) == 3);
    CHECK(std::distance(std::filesystem::directory_iterator(directory / "cam1"),
                        std::filesystem::directory_iterator{}) == 1);
    std::ifstream pairs(directory / "pairs.csv");
    CHECK(std::getline(pairs, line) && line ==
          "cam0_frame_index,cam1_frame_index,"
          "cam0_timestamp_device_ns,cam1_timestamp_device_ns");
    CHECK(std::getline(pairs, line) && line == "2,3," + std::to_string(2 * wrap + 5) + "," + std::to_string(2 * wrap + 9));
    CHECK(!std::getline(pairs, line));
    CHECK(!std::filesystem::exists(directory / "synchronized.csv"));
    // Re-arming starts a distinct session. A device restart must not append a new time axis to it.
    auto second = directory / "second";
    CHECK(recorder.record(second, error));
    arrival = xr::hostNow();
    sendImu(2 * wrap + 1000, 0, 'X');
    CHECK(!std::filesystem::exists(second));
    CHECK(sendFrame(0, 4, 2 * wrap + 1100, 100)->timestampDeviceNs == 2 * wrap + 1100);
    // A waiting left eye (seq 1) from the previous file cannot supply an index in this one.
    sendFrame(1, 1, 2 * wrap + 1101, 101);
    sendFrame(1, 5, 2 * wrap + 1102, 102);
    sendFrame(1, 4, 2 * wrap + 1103, 103); // left index 0, right index 3
    sendFrame(0, 5, 2 * wrap + 1104, 104); // left index 4, right index 2
    sendImu(2 * wrap + 1200, 200, 'Y');
    sendImu(1, 300, 'Z');
    recorder.stopRecording();
    CHECK(recorder.snapshot().fileError.find("backwards") != std::string::npos);
    std::ifstream secondPairs(second / "pairs.csv");
    CHECK(std::getline(secondPairs, line));
    CHECK(std::getline(secondPairs, line) && line == "0,3," + std::to_string(2 * wrap + 1100) + "," +
          std::to_string(2 * wrap + 1103));
    CHECK(std::getline(secondPairs, line) && line == "4,2," + std::to_string(2 * wrap + 1104) + "," +
          std::to_string(2 * wrap + 1102));
    CHECK(!std::getline(secondPairs, line));
    std::ifstream rawSecond(second / "imu_reports.bin", std::ios::binary);
    std::ifstream secondMag(second / "mag.csv");
    CHECK(std::getline(secondMag, line) && line == magHeader && !std::getline(secondMag, line));
    CHECK(rawSecond.get() == 'Y' && rawSecond.get() == EOF);
    std::filesystem::remove_all(directory);
    return 0;
}
