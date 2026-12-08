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

// The colour image comes out upright. Pictures are synthetic: real captures
// are images of real rooms and must not be committed.

#include <gtest/gtest.h>
#include <turbojpeg.h>

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <vector>

#include "hp60c_driver/colour.hpp"
#include "hp60c_driver/frame.hpp"

namespace hp = hp60c_driver;

namespace
{

constexpr int kW = hp::kWidth;
constexpr int kH = hp::kHeight;

// A picture with no symmetry: bright sky over a dark floor, and a green block
// near the top left corner.
std::vector<std::uint8_t> scene()
{
  std::vector<std::uint8_t> rgb(static_cast<std::size_t>(kW) * kH * 3);
  for (int r = 0; r < kH; ++r) {
    for (int c = 0; c < kW; ++c) {
      std::uint8_t * p = &rgb[(static_cast<std::size_t>(r) * kW + c) * 3];
      const std::uint8_t grey = r < kH / 2 ? 200 : 40;
      p[0] = p[1] = p[2] = grey;
      if (r >= 32 && r < 96 && c >= 48 && c < 144) {
        p[0] = 20;
        p[1] = 220;
        p[2] = 20;
      }
    }
  }
  return rgb;
}

// What the camera sends for `rgb`: a 4:2:2 JPEG with the bottom row first.
std::vector<std::uint8_t> camera_jpeg(const std::vector<std::uint8_t> & rgb)
{
  tjhandle tj = tjInitCompress();
  unsigned char * buf = nullptr;
  unsigned long size = 0;   // NOLINT(runtime/int)
  EXPECT_EQ(
    tjCompress2(
      tj, rgb.data(), kW, 0, kH, TJPF_RGB, &buf, &size, TJSAMP_422, 90,
      TJFLAG_BOTTOMUP), 0);
  std::vector<std::uint8_t> out(buf, buf + size);
  tjFree(buf);
  tjDestroy(tj);
  return out;
}

std::vector<std::uint8_t> plain_decode(const std::vector<std::uint8_t> & jpeg)
{
  std::vector<std::uint8_t> rgb(static_cast<std::size_t>(kW) * kH * 3);
  tjhandle tj = tjInitDecompress();
  EXPECT_EQ(
    tjDecompress2(
      tj, jpeg.data(), static_cast<unsigned long>(jpeg.size()),   // NOLINT(runtime/int)
      rgb.data(), kW, 0, kH, TJPF_RGB, 0), 0);
  tjDestroy(tj);
  return rgb;
}

int worst_difference(const std::vector<std::uint8_t> & a, const std::vector<std::uint8_t> & b)
{
  int worst = 0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    worst = std::max(worst, std::abs(static_cast<int>(a[i]) - static_cast<int>(b[i])));
  }
  return worst;
}

const std::uint8_t * pixel(const std::vector<std::uint8_t> & rgb, int r, int c, int width = kW)
{
  return &rgb[(static_cast<std::size_t>(r) * width + c) * 3];
}

constexpr int kBigW = hp::kBigWidth;
constexpr int kBigH = hp::kBigHeight;

// The same kind of picture at 1920x1080.
std::vector<std::uint8_t> big_scene()
{
  std::vector<std::uint8_t> rgb(static_cast<std::size_t>(kBigW) * kBigH * 3);
  for (int r = 0; r < kBigH; ++r) {
    for (int c = 0; c < kBigW; ++c) {
      std::uint8_t * p = &rgb[(static_cast<std::size_t>(r) * kBigW + c) * 3];
      const std::uint8_t grey = r < kBigH / 2 ? 200 : 40;
      p[0] = p[1] = p[2] = grey;
      if (r >= 64 && r < 256 && c >= 128 && c < 448) {
        p[0] = 20;
        p[1] = 220;
        p[2] = 20;
      }
    }
  }
  return rgb;
}

// What the camera sends for it in the 1280x1040 mode: a 4:2:2 JPEG of the
// picture transposed, 1080 wide and 1920 tall.
std::vector<std::uint8_t> big_camera_jpeg(const std::vector<std::uint8_t> & rgb)
{
  std::vector<std::uint8_t> turned(rgb.size());
  for (int r = 0; r < kBigH; ++r) {
    for (int c = 0; c < kBigW; ++c) {
      const std::uint8_t * src = pixel(rgb, r, c, kBigW);
      std::copy(src, src + 3, &turned[(static_cast<std::size_t>(c) * kBigH + r) * 3]);
    }
  }
  tjhandle tj = tjInitCompress();
  unsigned char * buf = nullptr;
  unsigned long size = 0;   // NOLINT(runtime/int)
  EXPECT_EQ(
    tjCompress2(tj, turned.data(), kBigH, 0, kBigW, TJPF_RGB, &buf, &size, TJSAMP_422, 90, 0),
    0);
  std::vector<std::uint8_t> out(buf, buf + size);
  tjFree(buf);
  tjDestroy(tj);
  return out;
}

void header(const std::vector<std::uint8_t> & jpeg, int & w, int & h, int & subsamp)
{
  int colourspace = 0;
  tjhandle tj = tjInitDecompress();
  ASSERT_EQ(
    tjDecompressHeader3(
      tj, jpeg.data(), static_cast<unsigned long>(jpeg.size()),   // NOLINT(runtime/int)
      &w, &h, &subsamp, &colourspace), 0);
  tjDestroy(tj);
}

}  // namespace

TEST(Colour, CameraJpegAsItStandsIsUpsideDown)
{
  const auto rgb = plain_decode(camera_jpeg(scene()));
  EXPECT_LT(pixel(rgb, 10, 300)[0], 80);          // the floor is on top
  EXPECT_GT(pixel(rgb, kH - 10, 300)[0], 160);
}

TEST(Colour, DecodesUpright)
{
  const auto want = scene();
  std::vector<std::uint8_t> rgb(want.size());
  hp::ColourCodec codec;
  const auto jpeg = camera_jpeg(want);
  ASSERT_TRUE(codec.decode_rgb(jpeg.data(), jpeg.size(), rgb.data())) << codec.error();
  EXPECT_GT(pixel(rgb, 10, 300)[0], 160);         // sky on top
  EXPECT_LT(pixel(rgb, kH - 10, 300)[0], 80);     // floor below
  EXPECT_GT(pixel(rgb, 64, 96)[1], 180);          // the block is still top left:
  EXPECT_LT(pixel(rgb, 64, 96)[0], 80);           // a flip, not a rotation
  EXPECT_GT(pixel(rgb, 64, kW - 96)[0], 160);
}

TEST(Colour, UprightJpegMatchesTheDecode)
{
  const auto jpeg = camera_jpeg(scene());
  hp::ColourCodec codec;
  std::vector<std::uint8_t> rgb(static_cast<std::size_t>(kW) * kH * 3);
  ASSERT_TRUE(codec.decode_rgb(jpeg.data(), jpeg.size(), rgb.data()));
  std::vector<std::uint8_t> upright;
  ASSERT_TRUE(codec.upright_jpeg(jpeg.data(), jpeg.size(), upright)) << codec.error();

  int w = 0, h = 0, subsamp = 0, colourspace = 0;
  tjhandle tj = tjInitDecompress();
  ASSERT_EQ(
    tjDecompressHeader3(
      tj, upright.data(), static_cast<unsigned long>(upright.size()),   // NOLINT(runtime/int)
      &w, &h, &subsamp, &colourspace), 0);
  tjDestroy(tj);
  EXPECT_EQ(w, kW);
  EXPECT_EQ(h, kH);
  EXPECT_EQ(subsamp, TJSAMP_422);
  // The same coefficients, so the two differ only by the fast DCT's rounding.
  EXPECT_LE(worst_difference(plain_decode(upright), rgb), 6);
}

TEST(Colour, EncodesAnUprightPicture)
{
  // What the driver publishes after changing the picture: upright, like the
  // flipped camera JPEG, and close to what went in.
  const auto rgb = scene();
  hp::ColourCodec codec;
  std::vector<std::uint8_t> jpeg;
  ASSERT_TRUE(codec.encode_jpeg(rgb.data(), kW, kH, 95, jpeg)) << codec.error();
  ASSERT_GT(jpeg.size(), 4u);
  EXPECT_EQ(jpeg[0], 0xFF);
  EXPECT_EQ(jpeg[1], 0xD8);
  const auto back = plain_decode(jpeg);
  ASSERT_EQ(back.size(), rgb.size());
  long worst = 0, total = 0;   // NOLINT(runtime/int)
  for (std::size_t i = 0; i < rgb.size(); ++i) {
    const long d = std::labs(static_cast<long>(back[i]) - rgb[i]);   // NOLINT(runtime/int)
    worst = std::max(worst, d);
    total += d;
  }
  EXPECT_LT(static_cast<double>(total) / rgb.size(), 4.0);

  std::vector<std::uint8_t> smaller;
  ASSERT_TRUE(codec.encode_jpeg(rgb.data(), kW, kH, 50, smaller));
  EXPECT_LT(smaller.size(), jpeg.size());
}

TEST(Colour, SmallLumaIsAnEighthScalePicture)
{
  const auto jpeg = camera_jpeg(scene());
  hp::ColourCodec codec;
  const auto * luma = codec.small_luma(jpeg.data(), jpeg.size());
  ASSERT_NE(luma, nullptr) << codec.error();
  EXPECT_EQ(luma->size(), static_cast<std::size_t>(kW / 8) * (kH / 8));
  double mean = 0.0, sum = 0.0;
  ASSERT_TRUE(codec.mean_luma(jpeg.data(), jpeg.size(), mean));
  for (const auto v : *luma) {
    sum += v;
  }
  EXPECT_DOUBLE_EQ(mean, sum / luma->size());
  const std::vector<std::uint8_t> junk(100, 7);
  EXPECT_EQ(codec.small_luma(junk.data(), junk.size()), nullptr);
}

TEST(Colour, BigPictureComesOutUpright)
{
  const auto want = big_scene();
  const auto jpeg = big_camera_jpeg(want);
  int w = 0, h = 0, subsamp = 0;
  header(jpeg, w, h, subsamp);
  ASSERT_EQ(w, kBigH);   // as the camera sends it: 1080 wide, 1920 tall
  ASSERT_EQ(h, kBigW);

  hp::ColourCodec codec;
  std::vector<std::uint8_t> upright;
  ASSERT_TRUE(codec.upright_jpeg(jpeg.data(), jpeg.size(), upright, hp::Stored::kTransposed))
    << codec.error();
  header(upright, w, h, subsamp);
  EXPECT_EQ(w, kBigW);
  EXPECT_EQ(h, kBigH);

  std::vector<std::uint8_t> rgb(want.size());
  ASSERT_TRUE(codec.decode_upright(upright.data(), upright.size(), kBigW, kBigH, rgb.data()))
    << codec.error();
  EXPECT_GT(pixel(rgb, 20, 900, kBigW)[0], 160);            // sky on top
  EXPECT_LT(pixel(rgb, kBigH - 20, 900, kBigW)[0], 80);     // floor below
  EXPECT_GT(pixel(rgb, 160, 288, kBigW)[1], 180);           // the block is top left:
  EXPECT_LT(pixel(rgb, 160, 288, kBigW)[0], 80);            // transposed back, not rotated
  EXPECT_GT(pixel(rgb, 160, kBigW - 288, kBigW)[0], 160);
  double total = 0;
  for (std::size_t i = 0; i < rgb.size(); ++i) {
    total += std::abs(static_cast<int>(rgb[i]) - static_cast<int>(want[i]));
  }
  EXPECT_LT(total / rgb.size(), 2.0);

  // A second picture reuses the buffers the first one sized.
  ASSERT_TRUE(codec.upright_jpeg(jpeg.data(), jpeg.size(), upright, hp::Stored::kTransposed));
  // The 640x480 picture still works on the same codec.
  const auto small = camera_jpeg(scene());
  std::vector<std::uint8_t> small_upright;
  EXPECT_TRUE(codec.upright_jpeg(small.data(), small.size(), small_upright));
}

TEST(Colour, DecodeUprightRefusesAnotherSize)
{
  const auto jpeg = big_camera_jpeg(big_scene());
  hp::ColourCodec codec;
  std::vector<std::uint8_t> upright;
  ASSERT_TRUE(codec.upright_jpeg(jpeg.data(), jpeg.size(), upright, hp::Stored::kTransposed));
  std::vector<std::uint8_t> rgb(static_cast<std::size_t>(kBigW) * kBigH * 3);
  EXPECT_FALSE(codec.decode_upright(upright.data(), upright.size(), kW, kH, rgb.data()));
  EXPECT_NE(codec.error().find("1920x1080"), std::string::npos) << codec.error();
  const std::vector<std::uint8_t> junk(2000, 0x5A);
  EXPECT_FALSE(codec.decode_upright(junk.data(), junk.size(), kBigW, kBigH, rgb.data()));
}

TEST(Colour, EncodesTheBigPicture)
{
  const auto rgb = big_scene();
  hp::ColourCodec codec;
  std::vector<std::uint8_t> jpeg;
  ASSERT_TRUE(codec.encode_jpeg(rgb.data(), kBigW, kBigH, 90, jpeg)) << codec.error();
  int w = 0, h = 0, subsamp = 0;
  header(jpeg, w, h, subsamp);
  EXPECT_EQ(w, kBigW);
  EXPECT_EQ(h, kBigH);
  EXPECT_EQ(subsamp, TJSAMP_422);
  std::vector<std::uint8_t> back(rgb.size());
  ASSERT_TRUE(codec.decode_upright(jpeg.data(), jpeg.size(), kBigW, kBigH, back.data()));
  EXPECT_GT(pixel(back, 160, 288, kBigW)[1], 180);
}

TEST(Colour, SmallLumaFollowsTheJpegsSize)
{
  const auto jpeg = big_camera_jpeg(big_scene());
  hp::ColourCodec codec;
  const auto * luma = codec.small_luma(jpeg.data(), jpeg.size());
  ASSERT_NE(luma, nullptr) << codec.error();
  EXPECT_EQ(luma->size(), static_cast<std::size_t>(kBigH / 8) * (kBigW / 8));   // 135 x 240
  double mean = 0.0;
  ASSERT_TRUE(codec.mean_luma(jpeg.data(), jpeg.size(), mean));
  EXPECT_NEAR(mean, 120.0, 12.0);
  // And back to the small picture.
  const auto small = camera_jpeg(scene());
  luma = codec.small_luma(small.data(), small.size());
  ASSERT_NE(luma, nullptr);
  EXPECT_EQ(luma->size(), static_cast<std::size_t>(kW / 8) * (kH / 8));
}

TEST(Colour, MeanLumaIgnoresOrientation)
{
  const auto jpeg = camera_jpeg(scene());
  hp::ColourCodec codec;
  std::vector<std::uint8_t> upright;
  ASSERT_TRUE(codec.upright_jpeg(jpeg.data(), jpeg.size(), upright));
  double a = 0, b = 0;
  ASSERT_TRUE(codec.mean_luma(jpeg.data(), jpeg.size(), a));
  ASSERT_TRUE(codec.mean_luma(upright.data(), upright.size(), b));
  EXPECT_NEAR(a, b, 0.5);
  EXPECT_NEAR(a, 120.0, 10.0);
}

TEST(Colour, RejectsGarbage)
{
  const std::vector<std::uint8_t> junk(2000, 0x5A);
  hp::ColourCodec codec;
  std::vector<std::uint8_t> rgb(static_cast<std::size_t>(kW) * kH * 3), out;
  double luma = 0;
  EXPECT_FALSE(codec.decode_rgb(junk.data(), junk.size(), rgb.data()));
  EXPECT_FALSE(codec.upright_jpeg(junk.data(), junk.size(), out));
  EXPECT_FALSE(codec.mean_luma(junk.data(), junk.size(), luma));
  EXPECT_FALSE(codec.error().empty());
}
