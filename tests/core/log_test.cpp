#include "apex/core/log.hpp"

#include <string>
#include <string_view>

#include <gtest/gtest.h>

namespace apex {
namespace {

// Every test sets the process-wide level; this puts it back.
class Log : public ::testing::Test {
protected:
    void TearDown() override { set_log_level(saved_); }

private:
    LogLevel saved_ = log_level();
};

// What `emit` writes to stderr.
template <class F>
std::string stderr_of(F&& emit) {
    ::testing::internal::CaptureStderr();
    emit();
    return ::testing::internal::GetCapturedStderr();
}

TEST_F(Log, LevelsBelowTheThresholdAreDropped) {
    set_log_level(LogLevel::Info);
    EXPECT_EQ(stderr_of([] { log_message(LogLevel::Debug, "d"); }), "");
    EXPECT_EQ(stderr_of([] { log_message(LogLevel::Info, "i"); }), "[apex info] i\n");
    EXPECT_EQ(stderr_of([] { log_message(LogLevel::Warn, "w"); }), "[apex warn] w\n");
    EXPECT_EQ(stderr_of([] { log_message(LogLevel::Error, "e"); }), "[apex error] e\n");

    set_log_level(LogLevel::Debug);
    EXPECT_EQ(stderr_of([] { log_message(LogLevel::Debug, "d"); }), "[apex debug] d\n");

    set_log_level(LogLevel::Error);
    EXPECT_EQ(stderr_of([] { log_message(LogLevel::Warn, "w"); }), "");
}

TEST_F(Log, OffSilencesEverythingAndIsNotAMessageLevel) {
    set_log_level(LogLevel::Off);
    EXPECT_EQ(stderr_of([] { log_message(LogLevel::Error, "e"); }), "");
    set_log_level(LogLevel::Debug);
    EXPECT_EQ(stderr_of([] { log_message(LogLevel::Off, "x"); }), "");
    EXPECT_EQ(stderr_of([] { log(LogLevel::Off, "x"); }), "");
}

TEST_F(Log, FormatsArgumentsAndPrintsOnlyTheView) {
    set_log_level(LogLevel::Info);
    EXPECT_EQ(stderr_of([] { log(LogLevel::Warn, "lap {} of {}: {:.1f} s", 3, 10, 21.46); }),
              "[apex warn] lap 3 of 10: 21.5 s\n");
    // A view into a longer string is printed up to its end, not to the string's terminator.
    const std::string_view head = std::string_view("recovered after 2 s").substr(0, 9);
    EXPECT_EQ(stderr_of([&] { log_message(LogLevel::Info, head); }), "[apex info] recovered\n");
}

}  // namespace
}  // namespace apex
