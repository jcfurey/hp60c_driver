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

#ifndef HP60C_DRIVER__COLOUR_HPP_
#define HP60C_DRIVER__COLOUR_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace hp60c_driver
{

// The camera's JPEG holds the colour image bottom row first: decoded as it
// stands, the picture is mirrored top to bottom against the depth image and
// the calibration (docs/FRAME_FORMAT.md). Everything here returns it upright.
class ColourCodec
{
public:
  ColourCodec();
  ~ColourCodec();
  ColourCodec(const ColourCodec &) = delete;
  ColourCodec & operator=(const ColourCodec &) = delete;

  // Upright RGB into `rgb`, kWidth x kHeight x 3 bytes.
  bool decode_rgb(const std::uint8_t * jpeg, std::size_t len, std::uint8_t * rgb);

  // The same picture as an upright JPEG. The rows are reversed on the DCT
  // coefficients, so nothing is decoded to pixels and no quality is lost.
  bool upright_jpeg(const std::uint8_t * jpeg, std::size_t len, std::vector<std::uint8_t> & out);

  // An upright RGB picture (kWidth x kHeight) as a JPEG, 4:2:2 like the
  // camera's own. For a picture the driver has changed (colour_adjust.hpp).
  bool encode_jpeg(const std::uint8_t * rgb, int quality, std::vector<std::uint8_t> & out);

  // A 1/8-scale greyscale decode (kWidth/8 x kHeight/8, rows as the camera
  // stores them), to measure brightness: libjpeg-turbo then uses only each 8x8
  // block's DC term and skips colour conversion. Huffman decoding remains, so
  // it costs about 60% of a full decode (0.7 vs 1.2 ms for a 60 KB frame on
  // x86). Null on failure; valid until the next call on this object.
  const std::vector<std::uint8_t> * small_luma(const std::uint8_t * jpeg, std::size_t len);

  // Mean luma (0-255) of that decode.
  bool mean_luma(const std::uint8_t * jpeg, std::size_t len, double & out);

  // Why the last call failed.
  std::string error() const;

private:
  void * decoder_{nullptr};       // tjhandle
  void * transformer_{nullptr};   // tjhandle
  void * encoder_{nullptr};       // tjhandle
  void * failed_{nullptr};        // whichever of them failed last
  std::vector<std::uint8_t> luma_;
  std::vector<std::uint8_t> scratch_;
};

}  // namespace hp60c_driver

#endif  // HP60C_DRIVER__COLOUR_HPP_
