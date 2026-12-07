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

#include "hp60c_driver/colour.hpp"

#include <turbojpeg.h>

#include <cstring>
#include <stdexcept>
#include <string>

#include "hp60c_driver/frame.hpp"

namespace hp60c_driver
{

namespace
{

constexpr int kLargestSide = 8192;   // nothing the camera sends comes near

}  // namespace

ColourCodec::ColourCodec()
: decoder_(tjInitDecompress()), transformer_(tjInitTransform()), encoder_(tjInitCompress())
{
  if (!decoder_ || !transformer_ || !encoder_) {
    throw std::runtime_error("libturbojpeg could not be initialised");
  }
  reserve_scratch(kWidth, kHeight);
}

ColourCodec::~ColourCodec()
{
  if (decoder_) {
    tjDestroy(decoder_);
  }
  if (transformer_) {
    tjDestroy(transformer_);
  }
  if (encoder_) {
    tjDestroy(encoder_);
  }
}

bool ColourCodec::fail(void * handle)
{
  error_ = tjGetErrorStr2(handle);
  return false;
}

void ColourCodec::reserve_scratch(int width, int height)
{
  const std::size_t need = tjBufSize(width, height, TJSAMP_444);   // the largest it can be
  if (scratch_.size() < need) {
    scratch_.resize(need);
  }
}

bool ColourCodec::decode_rgb(const std::uint8_t * jpeg, std::size_t len, std::uint8_t * rgb)
{
  // Bottom-up output undoes the camera's row order at no cost. The accurate
  // IDCT, not the fast one: on a dim frame the fast one comes out about 10%
  // darker and 20% short of blue, for 0.25 ms saved.
  if (tjDecompress2(
      decoder_, jpeg, static_cast<unsigned long>(len),   // NOLINT(runtime/int)
      rgb, kWidth, 0, kHeight, TJPF_RGB, TJFLAG_ACCURATEDCT | TJFLAG_BOTTOMUP) != 0)
  {
    return fail(decoder_);
  }
  return true;
}

bool ColourCodec::decode_upright(
  const std::uint8_t * jpeg, std::size_t len, int width, int height, std::uint8_t * rgb)
{
  int w = 0, h = 0, subsamp = 0, colourspace = 0;
  if (tjDecompressHeader3(
      decoder_, jpeg, static_cast<unsigned long>(len),   // NOLINT(runtime/int)
      &w, &h, &subsamp, &colourspace) != 0)
  {
    return fail(decoder_);
  }
  if (w != width || h != height) {
    error_ = "JPEG is " + std::to_string(w) + "x" + std::to_string(h) + ", not " +
      std::to_string(width) + "x" + std::to_string(height);
    return false;
  }
  if (tjDecompress2(
      decoder_, jpeg, static_cast<unsigned long>(len),   // NOLINT(runtime/int)
      rgb, width, 0, height, TJPF_RGB, TJFLAG_ACCURATEDCT) != 0)
  {
    return fail(decoder_);
  }
  return true;
}

bool ColourCodec::upright_jpeg(
  const std::uint8_t * jpeg, std::size_t len, std::vector<std::uint8_t> & out, Stored stored)
{
  tjtransform turn;
  std::memset(&turn, 0, sizeof(turn));
  if (stored == Stored::kTransposed) {
    turn.op = TJXOP_TRANSPOSE;   // exact at any size
    reserve_scratch(kBigWidth, kBigHeight);
  } else {
    turn.op = TJXOP_VFLIP;
    // Fail rather than leave a partial block at the edge unflipped. 640x480 in
    // 4:2:2 is a whole number of blocks, so the camera's frames never hit this.
    turn.options = TJXOPT_PERFECT;
  }
  unsigned char * dst = scratch_.data();
  unsigned long size = static_cast<unsigned long>(scratch_.size());   // NOLINT(runtime/int)
  if (tjTransform(
      transformer_, jpeg, static_cast<unsigned long>(len),   // NOLINT(runtime/int)
      1, &dst, &size, &turn, TJFLAG_NOREALLOC) != 0)
  {
    return fail(transformer_);
  }
  out.assign(dst, dst + size);
  return true;
}

bool ColourCodec::encode_jpeg(
  const std::uint8_t * rgb, int width, int height, int quality, std::vector<std::uint8_t> & out)
{
  reserve_scratch(width, height);
  unsigned char * dst = scratch_.data();
  unsigned long size = static_cast<unsigned long>(scratch_.size());   // NOLINT(runtime/int)
  if (tjCompress2(
      encoder_, rgb, width, 0, height, TJPF_RGB, &dst, &size, TJSAMP_422, quality,
      TJFLAG_NOREALLOC) != 0)
  {
    return fail(encoder_);
  }
  out.assign(dst, dst + size);
  return true;
}

const std::vector<std::uint8_t> * ColourCodec::small_luma(
  const std::uint8_t * jpeg, std::size_t len)
{
  int w = 0, h = 0, subsamp = 0, colourspace = 0;
  if (tjDecompressHeader3(
      decoder_, jpeg, static_cast<unsigned long>(len),   // NOLINT(runtime/int)
      &w, &h, &subsamp, &colourspace) != 0)
  {
    fail(decoder_);
    return nullptr;
  }
  if (w < 1 || h < 1 || w > kLargestSide || h > kLargestSide) {
    error_ = "JPEG is " + std::to_string(w) + "x" + std::to_string(h);
    return nullptr;
  }
  const int small_w = (w + 7) / 8, small_h = (h + 7) / 8;
  luma_.resize(static_cast<std::size_t>(small_w) * small_h);
  if (tjDecompress2(
      decoder_, jpeg, static_cast<unsigned long>(len),   // NOLINT(runtime/int)
      luma_.data(), small_w, 0, small_h, TJPF_GRAY, TJFLAG_FASTDCT) != 0)
  {
    fail(decoder_);
    return nullptr;
  }
  return &luma_;
}

bool ColourCodec::mean_luma(const std::uint8_t * jpeg, std::size_t len, double & out)
{
  if (!small_luma(jpeg, len)) {
    return false;
  }
  std::uint64_t sum = 0;
  for (const std::uint8_t v : luma_) {
    sum += v;
  }
  out = static_cast<double>(sum) / static_cast<double>(luma_.size());
  return true;
}

std::string ColourCodec::error() const
{
  return error_;
}

}  // namespace hp60c_driver
