#pragma once
#include "capture.hpp"
#include <atomic>
#import <CoreMedia/CoreMedia.h>
#import <Foundation/Foundation.h>

#import <IOKit/usb/IOUSBLib.h>

namespace xr {
Ns frameExposureNs(CMSampleBufferRef sample);
class ExposureControl {
  public:
    ExposureControl() = default;
    ExposureControl(const ExposureControl &) = delete;
    ExposureControl &operator=(const ExposureControl &) = delete;
    ~ExposureControl();
    void open(State &state, NSString *cameraID);
    void snapshot(State &state);
    bool set(State &state, UvcControl control, int value);
    void finishSet(State &state, UvcControl control, int requested);
    void readForFrame(CMSampleBufferRef sample, Frame &frame);

  private:
    IOUSBDeviceInterface182 **device = nullptr;
    CameraControls controls; // session queue
    std::mutex usb;
    std::atomic<int> exposureMin{-1}, exposureMax{-1};
    std::optional<int> transfer(UvcControl control, UInt8 request, int value = 0, bool frameRead = false);
    UvcRange range(UvcControl control);
    void readSettings(State &state);
};
}
