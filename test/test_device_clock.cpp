// Copyright 2026 jcfurey
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <cstdint>

#include "hp60c_driver/device_clock.hpp"

using hp60c_driver::DeviceClock;

namespace
{

constexpr std::int64_t kMs = 1000000;          // ns
constexpr std::int64_t kSecond = 1000 * kMs;   // ns

// A camera whose clock reads `us` when the host's reads 10 s + us.
std::int64_t true_host_ns(std::uint64_t us)
{
  return 10 * kSecond + static_cast<std::int64_t>(us) * 1000;
}

}  // namespace

TEST(DeviceClock, UsesTheSmallestDelaySeen)
{
  DeviceClock clock;
  EXPECT_EQ(clock.to_host_ns(123), 0);   // nothing observed yet

  clock.observe(1000000, true_host_ns(1000000) + 30 * kMs);   // seen 30 ms late
  EXPECT_EQ(clock.to_host_ns(1000000), true_host_ns(1000000) + 30 * kMs);

  clock.observe(1100000, true_host_ns(1100000) + 5 * kMs);    // then only 5 ms late
  EXPECT_EQ(clock.to_host_ns(1100000), true_host_ns(1100000) + 5 * kMs);
  EXPECT_EQ(clock.to_host_ns(1000000), true_host_ns(1000000) + 5 * kMs);

  clock.observe(1200000, true_host_ns(1200000) + 80 * kMs);   // a long wait changes nothing
  EXPECT_EQ(clock.to_host_ns(1200000), true_host_ns(1200000) + 5 * kMs);
}

TEST(DeviceClock, KeepsTheSpacingOfAPair)
{
  DeviceClock clock;
  clock.observe(5000000, true_host_ns(5000000) + 20 * kMs);
  // The picture one sensor frame earlier, which arrived in the same buffer.
  EXPECT_EQ(clock.to_host_ns(5000000) - clock.to_host_ns(5000000 - 40320), 40320 * 1000);
}

TEST(DeviceClock, ForgetsOldObservations)
{
  DeviceClock clock(3);
  clock.observe(1000000, true_host_ns(1000000) + 2 * kMs);
  for (std::uint64_t us = 2000000; us <= 4000000; us += 1000000) {
    clock.observe(us, true_host_ns(us) + 50 * kMs);
  }
  // The 2 ms observation has left the window of 3.
  EXPECT_EQ(clock.to_host_ns(4000000), true_host_ns(4000000) + 50 * kMs);
}

TEST(DeviceClock, SurvivesANumberThatIsNoTime)
{
  DeviceClock clock;
  clock.observe(7000000, true_host_ns(7000000) + 4 * kMs);
  const std::int64_t host = true_host_ns(7100000);
  clock.observe(0xFFFFFFFFFFFFFFFFull, host);   // bytes that were not a time
  clock.to_host_ns(0xFFFFFFFFFFFFFFFFull);
  // The next real time is believed again.
  clock.observe(7200000, true_host_ns(7200000) + 6 * kMs);
  EXPECT_EQ(clock.to_host_ns(7200000), true_host_ns(7200000) + 6 * kMs);
}

TEST(DeviceClock, StartsAgainWhenTheCameraDoes)
{
  DeviceClock clock;
  clock.observe(900000000, true_host_ns(900000000) + 1 * kMs);
  // The camera restarted: its clock is near zero while the host's went on.
  const std::int64_t host = true_host_ns(900000000) + 3 * kSecond;
  clock.observe(250000, host);
  EXPECT_EQ(clock.to_host_ns(250000), host);

  clock.reset();
  EXPECT_EQ(clock.to_host_ns(250000), 0);
}
