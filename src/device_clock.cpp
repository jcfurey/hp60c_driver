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

#include "hp60c_driver/device_clock.hpp"

#include <algorithm>
#include <cstdlib>

namespace hp60c_driver
{

namespace
{

// A difference this far from the estimate is a clock that was set or a camera
// that restarted, not delay.
constexpr std::int64_t kJumpNs = 5000000000;
// Thirty years of running. What the camera sends is not checked data: a
// larger number is not a time, and is cut to this so that no sum overflows.
constexpr std::uint64_t kLongestUs = 1000000000000000;

std::int64_t device_ns(std::uint64_t device_us)
{
  return static_cast<std::int64_t>(std::min(device_us, kLongestUs)) * 1000;
}

}  // namespace

DeviceClock::DeviceClock(std::size_t window)
: window_(std::max<std::size_t>(window, 1))
{
}

void DeviceClock::observe(std::uint64_t device_us, std::int64_t host_ns)
{
  const std::int64_t difference = host_ns - device_ns(device_us);
  if (!differences_.empty() && std::llabs(difference - offset_ns_) > kJumpNs) {
    differences_.clear();
  }
  differences_.push_back(difference);
  if (differences_.size() > window_) {
    differences_.pop_front();
  }
  offset_ns_ = *std::min_element(differences_.begin(), differences_.end());
}

std::int64_t DeviceClock::to_host_ns(std::uint64_t device_us) const
{
  return differences_.empty() ? 0 : device_ns(device_us) + offset_ns_;
}

void DeviceClock::reset()
{
  differences_.clear();
  offset_ns_ = 0;
}

}  // namespace hp60c_driver
