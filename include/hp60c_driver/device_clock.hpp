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

#ifndef HP60C_DRIVER__DEVICE_CLOCK_HPP_
#define HP60C_DRIVER__DEVICE_CLOCK_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>

namespace hp60c_driver
{

// Puts times read off the camera's clock onto the host's. The host learns of
// something the camera timed only later, and by a delay that varies (in the
// infrared mode a picture waits for the next buffer, up to 0.1 s). So of the
// last `window` (host time - camera time) differences the smallest is the
// best estimate of how far apart the clocks are; a window, so that it follows
// their drift.
class DeviceClock
{
public:
  explicit DeviceClock(std::size_t window = 32);

  // The camera timed something at `device_us` that the host saw at `host_ns`.
  void observe(std::uint64_t device_us, std::int64_t host_ns);
  // Host time of `device_us`: never later than the host time it was observed
  // with. Needs one observation; before that it returns 0.
  std::int64_t to_host_ns(std::uint64_t device_us) const;
  void reset();

private:
  std::size_t window_;
  std::deque<std::int64_t> differences_;   // host - camera, ns
  std::int64_t offset_ns_{0};              // their minimum
};

}  // namespace hp60c_driver

#endif  // HP60C_DRIVER__DEVICE_CLOCK_HPP_
