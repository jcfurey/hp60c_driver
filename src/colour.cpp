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

#include "hp60c_driver/frame.hpp"

namespace hp60c_driver
{

ColourCodec::ColourCodec()
: decoder_(tjInitDecompress()), transformer_(tjInitTransform()), encoder_(tjInitCompress())
{
  if (!decoder_ || !transformer_ || !encoder_) {
    throw std::runtime_error("libturbojpeg could not be initialised");
  }
  luma_.resize(static_cast<std::size_t>(kWidth / 8) * (kHeight / 8));
  // The largest a 640x480 JPEG can be, so the transform never reallocates.
  scratch_.resize(tjBufSize(kWidth, kHeight, TJSAMP_444));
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

bool ColourCodec::decode_rgb(const std::uint8_t * jpeg, std::size_t len, std::uint8_t * rgb)
{
  // Bottom-up output undoes the camera's row order at no cost. The accurate
  // IDCT, not the fast one: on a dim frame the fast one comes out about 10%
  // darker and 20% short of blue, for 0.25 ms saved.
  if (tjDecompress2(
      decoder_, jpeg, static_cast<unsigned long>(len),   // NOLINT(runtime/int)
      rgb, kWidth, 0, kHeight, TJPF_RGB, TJFLAG_ACCURATEDCT | TJFLAG_BOTTOMUP) != 0)
  {
    failed_ = decoder_;
    return false;
  }
  return true;
}

bool ColourCodec::upright_jpeg(
  const std::uint8_t * jpeg, std::size_t len, std::vector<std::uint8_t> & out)
{
  tjtransform flip;
  std::memset(&flip, 0, sizeof(flip));
  flip.op = TJXOP_VFLIP;
  // Fail rather than leave a partial block at the edge unflipped. 640x480 in
  // 4:2:2 is a whole number of blocks, so the camera's frames never hit this.
  flip.options = TJXOPT_PERFECT;
  unsigned char * dst = scratch_.data();
  unsigned long size = static_cast<unsigned long>(scratch_.size());   // NOLINT(runtime/int)
  if (tjTransform(
      transformer_, jpeg, static_cast<unsigned long>(len),   // NOLINT(runtime/int)
      1, &dst, &size, &flip, TJFLAG_NOREALLOC) != 0)
  {
    failed_ = transformer_;
    return false;
  }
  out.assign(dst, dst + size);
  return true;
}

bool ColourCodec::encode_jpeg(
  const std::uint8_t * rgb, int quality, std::vector<std::uint8_t> & out)
{
  unsigned char * dst = scratch_.data();
  unsigned long size = static_cast<unsigned long>(scratch_.size());   // NOLINT(runtime/int)
  if (tjCompress2(
      encoder_, rgb, kWidth, 0, kHeight, TJPF_RGB, &dst, &size, TJSAMP_422, quality,
      TJFLAG_NOREALLOC) != 0)
  {
    failed_ = encoder_;
    return false;
  }
  out.assign(dst, dst + size);
  return true;
}

const std::vector<std::uint8_t> * ColourCodec::small_luma(
  const std::uint8_t * jpeg, std::size_t len)
{
  if (tjDecompress2(
      decoder_, jpeg, static_cast<unsigned long>(len),   // NOLINT(runtime/int)
      luma_.data(), kWidth / 8, 0, kHeight / 8, TJPF_GRAY, TJFLAG_FASTDCT) != 0)
  {
    failed_ = decoder_;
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
  return failed_ ? tjGetErrorStr2(failed_) : "";
}

}  // namespace hp60c_driver
