#include "frame_gate.hpp"

#include <gtest/gtest.h>

#include <chrono>

using std::chrono::duration_cast;
using std::chrono::nanoseconds;

TEST(FrameGate, ThinsThirtyHertzToFifteen)
{
  teleop_epoch::FrameGate gate(duration_cast<nanoseconds>(std::chrono::seconds(1)) / 15);
  int passed = 0;
  for (int i = 0; i < 30; ++i) {
    // 33.3 ms apart, with 2 ms of jitter on every other frame.
    const auto t = duration_cast<nanoseconds>(std::chrono::seconds(1)) * i / 30 +
                   (i % 2 == 0 ? std::chrono::milliseconds(2) : std::chrono::milliseconds(0));
    passed += gate.pass(t) ? 1 : 0;
  }
  EXPECT_EQ(passed, 15);
}

TEST(FrameGate, ALateFrameDoesNotBuildDebt)
{
  teleop_epoch::FrameGate gate(std::chrono::milliseconds(100));
  EXPECT_TRUE(gate.pass(std::chrono::milliseconds(0)));
  EXPECT_TRUE(gate.pass(std::chrono::milliseconds(500)));
  EXPECT_FALSE(gate.pass(std::chrono::milliseconds(510)));
  EXPECT_TRUE(gate.pass(std::chrono::milliseconds(600)));
}
