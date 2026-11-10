#include "frame_gate.hpp"

#include <gtest/gtest.h>

#include <chrono>

using namespace std::chrono_literals;
using std::chrono::duration_cast;
using std::chrono::nanoseconds;

TEST(FrameGate, ThinsThirtyHertzToFifteen)
{
  teleop_epoch::FrameGate gate(duration_cast<nanoseconds>(1s) / 15);
  int passed = 0;
  for (int i = 0; i < 30; ++i) {
    // 33.3 ms apart, with 2 ms of jitter on every other frame.
    const auto t = duration_cast<nanoseconds>(1s) * i / 30 + (i % 2 == 0 ? 2ms : 0ms);
    passed += gate.pass(t) ? 1 : 0;
  }
  EXPECT_EQ(passed, 15);
}

TEST(FrameGate, ALateFrameDoesNotBuildDebt)
{
  teleop_epoch::FrameGate gate(100ms);
  EXPECT_TRUE(gate.pass(0ms));
  EXPECT_TRUE(gate.pass(500ms));
  EXPECT_FALSE(gate.pass(510ms));
  EXPECT_TRUE(gate.pass(600ms));
}
