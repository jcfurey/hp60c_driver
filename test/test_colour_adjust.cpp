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

#include <cmath>
#include <cstdint>
#include <vector>

#include "hp60c_driver/colour_adjust.hpp"

using hp60c_driver::AutoDigitalGain;
using hp60c_driver::AutoGainParams;
using hp60c_driver::ColourAdjust;
using hp60c_driver::DigitalSettings;
using hp60c_driver::LumaHistogram;
using hp60c_driver::tone;

namespace
{

// A dim picture like the camera's in a room lit by a television: mostly near
// black, a little mid-grey.
std::vector<std::uint8_t> dim_sample(int scale_percent = 100)
{
  std::vector<std::uint8_t> v;
  for (int i = 0; i < 4000; ++i) {
    v.push_back(static_cast<std::uint8_t>((2 + i % 12) * scale_percent / 100));
  }
  for (int i = 0; i < 300; ++i) {
    v.push_back(static_cast<std::uint8_t>((60 + i % 40) * scale_percent / 100));
  }
  return v;
}

double linear(double v)
{
  v /= 255.0;
  return v <= 0.04045 ? v / 12.92 : std::pow((v + 0.055) / 1.055, 2.4);
}

}  // namespace

TEST(ColourAdjust, DoesNothingByDefault)
{
  ColourAdjust a;
  EXPECT_TRUE(a.identity());
  for (int v = 0; v < 256; ++v) {
    EXPECT_NEAR(tone(v, 1.0, 1.0), v, 1e-6);
  }
  std::vector<std::uint8_t> rgb{0, 1, 2, 100, 150, 200, 253, 254, 255};
  const auto before = rgb;
  a.apply(rgb.data(), 3);
  EXPECT_EQ(rgb, before);
}

TEST(ColourAdjust, GainIsOnLinearLight)
{
  // One stop doubles the light, which is much less than doubling the value.
  const double out = tone(100.0, 2.0, 1.0);
  EXPECT_NEAR(linear(out), 2.0 * linear(100.0), 1e-6);
  EXPECT_LT(out, 150.0);
  EXPECT_GT(out, 130.0);
  EXPECT_DOUBLE_EQ(tone(200.0, 8.0, 1.0), 255.0);   // clips at white
  EXPECT_DOUBLE_EQ(tone(0.0, 64.0, 1.0), 0.0);      // black stays black
}

TEST(ColourAdjust, GammaLiftsShadowsAndKeepsTheEnds)
{
  EXPECT_DOUBLE_EQ(tone(0.0, 1.0, 2.0), 0.0);
  EXPECT_NEAR(tone(255.0, 1.0, 2.0), 255.0, 1e-9);
  EXPECT_GT(tone(40.0, 1.0, 2.0), 80.0);
  EXPECT_LT(tone(200.0, 1.0, 0.5), 200.0);
}

TEST(ColourAdjust, AppliesGainAndWhiteBalancePerChannel)
{
  ColourAdjust a;
  DigitalSettings s;
  s.gain = 4.0;
  s.red = 2.0;
  s.blue = 0.5;
  a.set(s);
  EXPECT_FALSE(a.identity());
  EXPECT_TRUE(a.settings() == s);
  std::vector<std::uint8_t> rgb{20, 20, 20, 0, 0, 0};
  a.apply(rgb.data(), 2);
  EXPECT_EQ(rgb[1], std::lround(tone(20, 4.0, 1.0)));
  EXPECT_EQ(rgb[0], std::lround(tone(20, 8.0, 1.0)));
  EXPECT_EQ(rgb[2], std::lround(tone(20, 2.0, 1.0)));
  EXPECT_GT(rgb[0], rgb[1]);
  EXPECT_GT(rgb[1], rgb[2]);
  EXPECT_EQ(rgb[3] + rgb[4] + rgb[5], 0);

  a.set(DigitalSettings{});
  EXPECT_TRUE(a.identity());
}

TEST(LumaHistogram, MeanAfterMatchesTheToneCurve)
{
  const auto v = dim_sample();
  const LumaHistogram h(v.data(), v.size());
  EXPECT_EQ(h.size(), v.size());
  double sum = 0.0, toned = 0.0;
  for (const auto x : v) {
    sum += x;
    toned += tone(x, 6.0, 1.3);
  }
  EXPECT_NEAR(h.mean_after(1.0, 1.0), sum / v.size(), 1e-6);
  EXPECT_NEAR(h.mean_after(6.0, 1.3), toned / v.size(), 1e-6);
}

TEST(LumaHistogram, FindsTheGainForATarget)
{
  const auto v = dim_sample();
  const LumaHistogram h(v.data(), v.size());
  const double g = h.gain_for(90.0, 64.0, 1.0);
  EXPECT_GT(g, 4.0);
  EXPECT_LT(g, 64.0);
  EXPECT_NEAR(h.mean_after(g, 1.0), 90.0, 0.5);
}

TEST(LumaHistogram, GainStaysInsideItsRange)
{
  const auto dim = dim_sample();
  const LumaHistogram h(dim.data(), dim.size());
  EXPECT_DOUBLE_EQ(h.gain_for(90.0, 2.0, 1.0), 2.0);       // out of reach: the most allowed
  const std::vector<std::uint8_t> bright(1000, 180);
  EXPECT_DOUBLE_EQ(LumaHistogram(bright.data(), bright.size()).gain_for(90.0, 32.0, 1.0), 1.0);
  const std::vector<std::uint8_t> black(1000, 0);
  EXPECT_DOUBLE_EQ(LumaHistogram(black.data(), black.size()).gain_for(90.0, 32.0, 1.0), 32.0);
  EXPECT_DOUBLE_EQ(LumaHistogram(nullptr, 0).gain_for(90.0, 32.0, 1.0), 1.0);
}

TEST(AutoDigitalGain, ConvergesGraduallyThenHolds)
{
  const auto v = dim_sample();
  const LumaHistogram h(v.data(), v.size());
  AutoDigitalGain ag;
  AutoGainParams p;
  p.max_gain = 64.0;
  const double first = ag.update(h, 1.0, p);
  EXPECT_GT(first, 1.0);
  EXPECT_LT(first, 0.5 * h.gain_for(p.target, p.max_gain, 1.0));   // not in one jump
  for (int i = 0; i < 80; ++i) {
    ag.update(h, 1.0, p);
  }
  EXPECT_NEAR(h.mean_after(ag.gain(), 1.0), p.target, p.tolerance * p.target);
  const double settled = ag.gain();
  for (int i = 0; i < 20; ++i) {
    EXPECT_DOUBLE_EQ(ag.update(h, 1.0, p), settled);
  }
}

TEST(AutoDigitalGain, HoldsStillThroughFlicker)
{
  const auto a = dim_sample(100), b = dim_sample(108);   // a television changing scene
  const LumaHistogram ha(a.data(), a.size()), hb(b.data(), b.size());
  AutoDigitalGain ag;
  AutoGainParams p;
  p.max_gain = 64.0;
  for (int i = 0; i < 200; ++i) {
    ag.update(i % 2 ? ha : hb, 1.0, p);
  }
  const double settled = ag.gain();
  for (int i = 0; i < 50; ++i) {
    EXPECT_DOUBLE_EQ(ag.update(i % 2 ? ha : hb, 1.0, p), settled);
  }
}

TEST(AutoDigitalGain, ComesBackDownWhenTheLightsComeOn)
{
  const auto dim = dim_sample();
  const std::vector<std::uint8_t> lit(4000, 120);
  AutoDigitalGain ag;
  AutoGainParams p;
  for (int i = 0; i < 80; ++i) {
    ag.update(LumaHistogram(dim.data(), dim.size()), 1.0, p);
  }
  EXPECT_GT(ag.gain(), 4.0);
  for (int i = 0; i < 80; ++i) {
    ag.update(LumaHistogram(lit.data(), lit.size()), 1.0, p);
  }
  EXPECT_DOUBLE_EQ(ag.gain(), 1.0);   // never darkens the camera's own picture

  p.max_gain = 2.0;                   // a lowered limit applies at once
  ag.reset(16.0);
  EXPECT_LE(ag.update(LumaHistogram(dim.data(), dim.size()), 1.0, p), 2.0);
}
