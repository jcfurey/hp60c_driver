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

#ifndef HP60C_DRIVER__COLOUR_ADJUST_HPP_
#define HP60C_DRIVER__COLOUR_ADJUST_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

namespace hp60c_driver
{

// Brightening done on the decoded picture, for a camera that exposes too dark
// and offers nothing to change that (the HP60C: README, "What the HP60C
// offers"). It is arithmetic on 8-bit pixels, not sensitivity: it makes a dim
// picture visible, along with the noise and the JPEG blocks that were in it.
struct DigitalSettings
{
  double gain{1.0};    // on linear light, so 2.0 is one photographic stop
  double gamma{1.0};   // above 1 lifts shadows without clipping highlights
  double red{1.0};     // white balance: extra gain on red and on blue
  double blue{1.0};

  bool operator==(const DigitalSettings & o) const
  {
    return gain == o.gain && gamma == o.gamma && red == o.red && blue == o.blue;
  }
};

// What a pixel value (0-255) becomes: sRGB decode, gain, clip at white, sRGB
// encode, gamma. tone(v, 1, 1) is v.
double tone(double value, double gain, double gamma);

// The settings as three lookup tables, applied to RGB pixels in place.
class ColourAdjust
{
public:
  ColourAdjust();

  void set(const DigitalSettings & s);
  const DigitalSettings & settings() const {return s_;}
  // True when apply() would change nothing.
  bool identity() const {return identity_;}
  void apply(std::uint8_t * rgb, std::size_t pixels) const;

private:
  DigitalSettings s_;
  bool identity_{true};
  std::array<std::uint8_t, 256> r_, g_, b_;
};

// Brightness of a picture, as a histogram of its luma (in the driver, of the
// 1/8-scale decode: ColourCodec::small_luma()), for choosing a gain.
class LumaHistogram
{
public:
  LumaHistogram(const std::uint8_t * luma, std::size_t n);

  std::size_t size() const {return n_;}
  // Mean (0-255) the sample would have after tone(v, gain, gamma).
  double mean_after(double gain, double gamma) const;
  // The gain in [1, max_gain] that brings that mean to `target`, or the nearer
  // end of the range when the target is out of reach.
  double gain_for(double target, double max_gain, double gamma) const;

private:
  std::array<std::uint32_t, 256> count_{};
  std::size_t n_{0};
};

struct AutoGainParams
{
  double target{90.0};     // mean brightness to aim for, 0-255
  double tolerance{0.1};   // hold still within this fraction of the target
  double max_gain{32.0};
  double rate{0.2};        // fraction of the remaining distance (in stops) per frame
};

// Auto digital gain. It moves part of the way each frame and holds still
// while the brightness is within the tolerance, so a flickering scene (a
// television) does not pump the picture. It never goes below 1: it does not
// darken the camera's own picture.
class AutoDigitalGain
{
public:
  // The gain to use for the picture `h` was taken from.
  double update(const LumaHistogram & h, double gamma, const AutoGainParams & p);
  double gain() const {return gain_;}
  void reset(double gain = 1.0) {gain_ = gain;}

private:
  double gain_{1.0};
};

}  // namespace hp60c_driver

#endif  // HP60C_DRIVER__COLOUR_ADJUST_HPP_
