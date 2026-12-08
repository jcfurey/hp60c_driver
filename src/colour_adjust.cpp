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

#include "hp60c_driver/colour_adjust.hpp"

#include <algorithm>
#include <cmath>

namespace hp60c_driver
{

namespace
{

double srgb_to_linear(double v)
{
  return v <= 0.04045 ? v / 12.92 : std::pow((v + 0.055) / 1.055, 2.4);
}

double linear_to_srgb(double l)
{
  return l <= 0.0031308 ? l * 12.92 : 1.055 * std::pow(l, 1.0 / 2.4) - 0.055;
}

std::uint8_t to_byte(double v)
{
  return static_cast<std::uint8_t>(std::lround(std::clamp(v, 0.0, 255.0)));
}

}  // namespace

double tone(double value, double gain, double gamma)
{
  const double linear = srgb_to_linear(std::clamp(value, 0.0, 255.0) / 255.0);
  double encoded = linear_to_srgb(std::min(1.0, linear * std::max(0.0, gain)));
  if (gamma != 1.0 && gamma > 0.0) {
    encoded = std::pow(std::max(0.0, encoded), 1.0 / gamma);
  }
  return 255.0 * std::clamp(encoded, 0.0, 1.0);
}

ColourAdjust::ColourAdjust()
{
  set(DigitalSettings{});
}

void ColourAdjust::set(const DigitalSettings & s)
{
  s_ = s;
  identity_ = true;
  for (int v = 0; v < 256; ++v) {
    r_[v] = to_byte(tone(v, s.gain * s.red, s.gamma));
    g_[v] = to_byte(tone(v, s.gain, s.gamma));
    b_[v] = to_byte(tone(v, s.gain * s.blue, s.gamma));
    identity_ = identity_ && r_[v] == v && g_[v] == v && b_[v] == v;
  }
}

void ColourAdjust::apply(std::uint8_t * rgb, std::size_t pixels) const
{
  if (identity_) {
    return;
  }
  for (std::uint8_t * p = rgb, * const end = rgb + 3 * pixels; p != end; p += 3) {
    p[0] = r_[p[0]];
    p[1] = g_[p[1]];
    p[2] = b_[p[2]];
  }
}

LumaHistogram::LumaHistogram(const std::uint8_t * luma, std::size_t n)
: n_(n)
{
  for (std::size_t i = 0; i < n; ++i) {
    ++count_[luma[i]];
  }
}

double LumaHistogram::mean_after(double gain, double gamma) const
{
  if (n_ == 0) {
    return 0.0;
  }
  double sum = 0.0;
  for (int v = 0; v < 256; ++v) {
    if (count_[v]) {
      sum += count_[v] * tone(v, gain, gamma);
    }
  }
  return sum / static_cast<double>(n_);
}

double LumaHistogram::gain_for(double target, double max_gain, double gamma) const
{
  max_gain = std::max(1.0, max_gain);
  if (n_ == 0 || mean_after(1.0, gamma) >= target) {
    return 1.0;
  }
  if (mean_after(max_gain, gamma) <= target) {
    return max_gain;
  }
  // The mean never falls as the gain rises, so bisect, in stops.
  double lo = 0.0, hi = std::log2(max_gain);
  for (int i = 0; i < 24; ++i) {
    const double mid = 0.5 * (lo + hi);
    (mean_after(std::exp2(mid), gamma) < target ? lo : hi) = mid;
  }
  return std::exp2(0.5 * (lo + hi));
}

double AutoDigitalGain::update(const LumaHistogram & h, double gamma, const AutoGainParams & p)
{
  const double max_gain = std::max(1.0, p.max_gain);
  gain_ = std::clamp(gain_, 1.0, max_gain);
  if (h.size() == 0) {
    return gain_;
  }
  if (std::abs(h.mean_after(gain_, gamma) - p.target) <= p.tolerance * p.target) {
    return gain_;
  }
  const double want = h.gain_for(p.target, max_gain, gamma);
  const double stops = std::log2(want / gain_);
  // Close enough to land on it; otherwise part of the way.
  gain_ = std::abs(stops) < 0.05 ? want :
    std::clamp(gain_ * std::exp2(stops * std::clamp(p.rate, 0.01, 1.0)), 1.0, max_gain);
  return gain_;
}

}  // namespace hp60c_driver
