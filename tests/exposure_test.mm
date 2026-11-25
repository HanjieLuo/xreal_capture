#import "exposure.hpp"
#import <CoreVideo/CoreVideo.h>
#import <ImageIO/CGImageProperties.h>

bool checkExposureAttachments() {
    CVPixelBufferRef pixels = nullptr;
    if (CVPixelBufferCreate(nullptr, 8, 8, kCVPixelFormatType_32BGRA, nullptr, &pixels) != kCVReturnSuccess)
        return false;
    CMVideoFormatDescriptionRef format = nullptr;
    CMSampleBufferRef sample = nullptr;
    CMSampleTimingInfo timing = {CMTimeMake(1, 30), kCMTimeZero, kCMTimeInvalid};
    bool ok = CMVideoFormatDescriptionCreateForImageBuffer(nullptr, pixels, &format) == noErr &&
              CMSampleBufferCreateReadyWithImageBuffer(nullptr, pixels, format, &timing, &sample) == noErr;
    if (ok) {
        auto key = kCGImagePropertyExifDictionary;
        NSString *field = (__bridge NSString *)kCGImagePropertyExifExposureTime;
        auto valid = (__bridge CFDictionaryRef)@{field: @0.0044};
        ok = xr::frameExposureNs(sample) == -1;
        CVBufferSetAttachment(pixels, key, valid, kCVAttachmentMode_ShouldPropagate);
        ok = ok && xr::frameExposureNs(sample) == 4400000;
        CVBufferRemoveAttachment(pixels, key);
        CMSetAttachment(sample, key, valid, kCMAttachmentMode_ShouldPropagate);
        ok = ok && xr::frameExposureNs(sample) == 4400000;
        CMRemoveAttachment(sample, key);
        auto entries = CMSampleBufferGetSampleAttachmentsArray(sample, true);
        NSMutableDictionary *first = (__bridge NSMutableDictionary *)CFArrayGetValueAtIndex(entries, 0);
        first[(__bridge NSString *)key] = @{field: @0.006};
        ok = ok && xr::frameExposureNs(sample) == 6000000;
        first[(__bridge NSString *)key] = @{field: @0};
        ok = ok && xr::frameExposureNs(sample) == -1;
    }
    if (sample)
        CFRelease(sample);
    if (format)
        CFRelease(format);
    CFRelease(pixels);
    return ok;
}
