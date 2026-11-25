#import <AVFoundation/AVFoundation.h>
#import <CoreVideo/CoreVideo.h>
#include "exposure.hpp"
#include <atomic>

static xr::Ns nanoseconds(CMTime t) {
    if (!CMTIME_IS_NUMERIC(t))
        return -1;
    return CMTimeConvertScale(t, 1000000000, kCMTimeRoundingMethod_Default).value;
}
@interface XRCamera : NSObject <AVCaptureVideoDataOutputSampleBufferDelegate> {
  @public
    xr::State *state;
    xr::ExposureControl exposure;
    std::atomic<bool> active;
    dispatch_queue_t control, frames;
    AVCaptureSession *session;
    AVCaptureVideoDataOutput *output;
    id errorObserver, disconnectObserver;
}
- (void)configure;
@end
@implementation XRCamera
- (instancetype)init {
    if ((self = [super init])) {
        control = dispatch_queue_create("local.xreal.camera.session", DISPATCH_QUEUE_SERIAL);
        frames = dispatch_queue_create("local.xreal.camera.frames", DISPATCH_QUEUE_SERIAL);
        active = true;
    }
    return self;
}
- (void)configure {
    if (!active)
        return;
    auto devices =
        [AVCaptureDeviceDiscoverySession discoverySessionWithDeviceTypes:@[ AVCaptureDeviceTypeExternal ]
                                                               mediaType:AVMediaTypeVideo
                                                                position:AVCaptureDevicePositionUnspecified]
            .devices;
    AVCaptureDevice *device = nil;
    for (AVCaptureDevice *d in devices) {
        if ([d.uniqueID.lowercaseString hasSuffix:@"33180426"] ||
            ([d.manufacturer localizedCaseInsensitiveContainsString:@"XREAL"] &&
             [d.modelID localizedCaseInsensitiveContainsString:@"1062"])) {
            device = d;
            break;
        }
    }
    if (!device) {
        state->video("XREAL UVC device not found");
        return;
    }
    state->info("AVFoundation device", device.localizedName.UTF8String);
    state->info("Camera ID", device.uniqueID.UTF8String);
    NSError *error = nil;
    auto in = [AVCaptureDeviceInput deviceInputWithDevice:device error:&error];
    if (!in) {
        state->video(error.localizedDescription.UTF8String ?: "Cannot open camera");
        return;
    }
    session = [AVCaptureSession new];
    output = [AVCaptureVideoDataOutput new];
    [session beginConfiguration];
    if (![session canAddInput:in]) {
        [session commitConfiguration];
        state->video("Cannot attach XREAL input");
        return;
    }
    [session addInput:in];
    AVCaptureDeviceFormat *wanted = nil;
    CMTime duration = kCMTimeInvalid;
    for (AVCaptureDeviceFormat *format in device.formats) {
        auto size = CMVideoFormatDescriptionGetDimensions(format.formatDescription);
        if (size.width != 640 || size.height != 241)
            continue;
        for (AVFrameRateRange *range in format.videoSupportedFrameRateRanges)
            if (std::abs(range.maxFrameRate - 60) < 1) {
                wanted = format;
                duration = range.minFrameDuration;
                break;
            }
        if (wanted)
            break;
    }
    if (!wanted || ![device lockForConfiguration:&error]) {
        [session commitConfiguration];
        state->video(error.localizedDescription.UTF8String ?: "640 x 241 at 60 Hz unavailable");
        return;
    }
    device.activeFormat = wanted;
    device.activeVideoMinFrameDuration = duration;
    device.activeVideoMaxFrameDuration = duration;
    [device unlockForConfiguration];
    if (![session canAddOutput:output]) {
        [session commitConfiguration];
        state->video("Cannot attach video output");
        return;
    }
    [session addOutput:output];
    // YUY2 carries opaque mono data. A YCbCr format conversion can resample half its bytes.
    if (![output.availableVideoCVPixelFormatTypes containsObject:@(kCVPixelFormatType_422YpCbCr8_yuvs)]) {
        [session commitConfiguration];
        state->video("Native YUY2 (yuvs) output unavailable");
        return;
    }
    output.videoSettings = @{(NSString *)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_422YpCbCr8_yuvs)};
    output.alwaysDiscardsLateVideoFrames = YES;
    [output setSampleBufferDelegate:self queue:frames];
    [session commitConfiguration];
    state->info("Video transport", "640 x 241 @ 60 Hz / native YUY2 (yuvs)");
    state->info("PGM orientation", "Upright, factory pixel axes: cam0=device_1, cam1=device_2");
    __weak XRCamera *weak = self;
    NSNotificationCenter *nc = NSNotificationCenter.defaultCenter;
    errorObserver = [nc addObserverForName:AVCaptureSessionRuntimeErrorNotification
                                    object:session
                                     queue:nil
                                usingBlock:^(NSNotification *n) {
                                    XRCamera *cam = weak;
                                    if (!cam)
                                        return;
                                    NSString *reason =
                                        [n.userInfo[AVCaptureSessionErrorKey] localizedDescription]
                                            ?: @"Camera runtime error";
                                    dispatch_async(cam->control, ^{
                                        if (cam->active)
                                            cam->state->video(reason.UTF8String);
                                    });
                                }];
    disconnectObserver = [nc addObserverForName:AVCaptureDeviceWasDisconnectedNotification
                                         object:device
                                          queue:nil
                                     usingBlock:^(NSNotification *n) {
                                         (void)n;
                                         XRCamera *cam = weak;
                                         if (cam)
                                             dispatch_async(cam->control, ^{
                                                 if (cam->active)
                                                     cam->state->video("Disconnected");
                                             });
                                     }];
    state->video("Waiting for stereo frames");
    exposure.open(*state, device.uniqueID);
    [session startRunning];
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC), control, ^{
        XRCamera *cam = weak;
        if (cam && cam->active)
            cam->exposure.snapshot(*cam->state);
    });
}
- (void)captureOutput:(AVCaptureOutput *)o
    didOutputSampleBuffer:(CMSampleBufferRef)s
           fromConnection:(AVCaptureConnection *)c {
    (void)o;
    (void)c;
    if (!active)
        return;
    auto host = xr::hostNow();
    auto pts = CMSampleBufferGetPresentationTimeStamp(s);
    CMClockRef clk = session.synchronizationClock;
    auto mapped = clk ? CMSyncConvertTime(pts, clk, CMClockGetHostTimeClock()) : kCMTimeInvalid;
    CVPixelBufferRef p = CMSampleBufferGetImageBuffer(s);
    if (!p || CVPixelBufferGetWidth(p) != 640 || CVPixelBufferGetHeight(p) != 241 ||
        CVPixelBufferGetPixelFormatType(p) != kCVPixelFormatType_422YpCbCr8_yuvs ||
        CVPixelBufferLockBaseAddress(p, kCVPixelBufferLock_ReadOnly) != kCVReturnSuccess) {
        state->badFrame();
        return;
    }
    auto f = xr::decode(static_cast<const uint8_t *>(CVPixelBufferGetBaseAddress(p)),
                        CVPixelBufferGetBytesPerRow(p), nanoseconds(pts), nanoseconds(mapped), host);
    CVPixelBufferUnlockBaseAddress(p, kCVPixelBufferLock_ReadOnly);
    if (f) {
        exposure.readForFrame(s, *f);
        state->frame(std::move(f));
    } else
        state->badFrame();
}
- (void)captureOutput:(AVCaptureOutput *)o
    didDropSampleBuffer:(CMSampleBufferRef)s
         fromConnection:(AVCaptureConnection *)c {
    (void)o;
    (void)s;
    (void)c;
    if (active)
        state->badFrame(true);
}
@end
namespace xr {
struct Camera::Impl {
    State &s;
    XRCamera *cam = nil;
};
Camera::Camera(State &s) : impl(new Impl{s}) {}
Camera::~Camera() {
    stop();
}
void Camera::start() {
    stop();
    XRCamera *cam = [XRCamera new];
    impl->cam = cam;
    cam->state = &impl->s;
    auto begin = ^(BOOL allowed) {
        dispatch_async(cam->control, ^{
            if (!cam->active)
                return;
            if (allowed)
                [cam configure];
            else
                cam->state->video(
                    "Camera access denied. Allow XREAL Capture in System Settings, then reconnect.");
        });
    };
    auto permission = [AVCaptureDevice authorizationStatusForMediaType:AVMediaTypeVideo];
    if (permission == AVAuthorizationStatusNotDetermined) {
        impl->s.video("Waiting for macOS camera permission");
        [AVCaptureDevice requestAccessForMediaType:AVMediaTypeVideo completionHandler:begin];
    } else
        begin(permission == AVAuthorizationStatusAuthorized);
}
// The session queue owns setting changes and delayed readbacks, including during reconnects.
void Camera::setControl(UvcControl setting, int value) {
    XRCamera *cam = impl->cam;
    if (!cam) return;
    dispatch_async(cam->control, ^{
        if (!cam->active || !cam->session.running || !cam->exposure.set(*cam->state, setting, value))
            return;
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 150 * NSEC_PER_MSEC), cam->control, ^{
            if (cam->active)
                cam->exposure.finishSet(*cam->state, setting, value);
        });
    });
}
void Camera::refreshControls() {
    XRCamera *cam = impl->cam;
    if (!cam) return;
    dispatch_async(cam->control, ^{
        if (cam->active && cam->session.running)
            cam->exposure.snapshot(*cam->state);
    });
}
void Camera::stop() {
    XRCamera *cam = impl->cam;
    if (!cam)
        return;
    cam->active = false;
    dispatch_sync(cam->control, ^{
        auto nc = NSNotificationCenter.defaultCenter;
        if (cam->errorObserver)
            [nc removeObserver:cam->errorObserver];
        if (cam->disconnectObserver)
            [nc removeObserver:cam->disconnectObserver];
        [cam->session stopRunning];
        [cam->output setSampleBufferDelegate:nil queue:nullptr];
    });
    dispatch_sync(cam->frames, ^{
                  });
    impl->cam = nil;
}
} // namespace xr
