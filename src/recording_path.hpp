#pragma once
#import <Foundation/Foundation.h>

namespace xr {
inline NSURL *defaultRecordingDirectory(NSError **error) {
    NSURL *dir = [NSURL fileURLWithPath:@XREAL_DATA_DIRECTORY isDirectory:YES];
    if (![NSFileManager.defaultManager createDirectoryAtURL:dir withIntermediateDirectories:YES
                                                attributes:nil error:error])
        return nil;
    return dir;
}

inline NSString *suggestedRecordingName() {
    NSDateFormatter *format = [NSDateFormatter new];
    format.locale = [NSLocale localeWithLocaleIdentifier:@"en_US_POSIX"];
    format.dateFormat = @"'xreal-'yyyyMMdd-HHmmss-SSS";
    return [format stringFromDate:NSDate.date];
}
} // namespace xr
