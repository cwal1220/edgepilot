// 웹 콘솔이 streamd에 남기는 요청 파일(camera/stream_request.h).

#include "camera/stream_request.h"

#include <gtest/gtest.h>
#include <unistd.h>

#include <cstdio>
#include <fstream>
#include <string>

namespace {

class CameraStreamRequest : public ::testing::Test {
protected:
    void SetUp() override { path_ = ::testing::TempDir() + "camera_stream_request." + std::to_string(getpid()); }
    void TearDown() override { std::remove(path_.c_str()); }
    void write(const std::string &text) { std::ofstream(path_) << text; }

    std::string path_;
};

constexpr uint64_t kNow = 100'000'000'000ULL;

TEST_F(CameraStreamRequest, LivesForTheTimeoutAfterItsStamp) {
    EXPECT_FALSE(camera_stream_requested(path_, kNow));  // 파일이 없다
    write(std::to_string(kNow));
    EXPECT_TRUE(camera_stream_requested(path_, kNow));
    EXPECT_TRUE(camera_stream_requested(path_, kNow + kCameraStreamRequestTimeoutNs - 1));
    EXPECT_FALSE(camera_stream_requested(path_, kNow + kCameraStreamRequestTimeoutNs));
}

TEST_F(CameraStreamRequest, IgnoresAnythingButAStamp) {
    for (const char *text : {"", "\n", "on", "0"}) {
        write(text);
        EXPECT_FALSE(camera_stream_requested(path_, 1)) << text;
    }
}

}  // namespace
