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

// How the camera's JPEG holds the picture (docs/FRAME_FORMAT.md). In the
// 640x642 mode it is 640x480 with the bottom row first: decoded as it stands
// it is mirrored top to bottom against the depth image and the calibration.
// In the 1280x1040 mode it is the 1920x1080 picture transposed.
enum class Stored {kBottomUp, kTransposed};

// Everything here returns the picture upright.
class ColourCodec
{
public:
  ColourCodec();
  ~ColourCodec();
  ColourCodec(const ColourCodec &) = delete;
  ColourCodec & operator=(const ColourCodec &) = delete;

  // A bottom-row-first camera JPEG as upright RGB into `rgb`, kWidth x
  // kHeight x 3 bytes.
  bool decode_rgb(const std::uint8_t * jpeg, std::size_t len, std::uint8_t * rgb);

  // An upright JPEG (what upright_jpeg() gives) into `rgb`, width x height x 3
  // bytes. Fails if the JPEG is another size.
  bool decode_upright(
    const std::uint8_t * jpeg, std::size_t len, int width, int height, std::uint8_t * rgb);

  // The camera's picture as an upright JPEG. The rows are reversed, or the
  // picture transposed, on the DCT coefficients, so nothing is decoded to
  // pixels and no quality is lost. (A transposed 4:2:2 JPEG is 4:4:0.)
  bool upright_jpeg(
    const std::uint8_t * jpeg, std::size_t len, std::vector<std::uint8_t> & out,
    Stored stored = Stored::kBottomUp);

  // An upright RGB picture as a JPEG, 4:2:2 like the camera's own. For a
  // picture the driver has changed (colour_adjust.hpp).
  bool encode_jpeg(
    const std::uint8_t * rgb, int width, int height, int quality,
    std::vector<std::uint8_t> & out);

  // A 1/8-scale greyscale decode (an eighth of the JPEG's width and height,
  // rounded up; rows as the camera stores them), to measure brightness:
  // libjpeg-turbo then uses only each 8x8 block's DC term and skips colour
  // conversion. Huffman decoding remains, so it costs about 60% of a full
  // decode (0.7 vs 1.2 ms for a 60 KB frame on x86). Null on failure; valid
  // until the next call on this object.
  const std::vector<std::uint8_t> * small_luma(const std::uint8_t * jpeg, std::size_t len);

  // Mean luma (0-255) of that decode.
  bool mean_luma(const std::uint8_t * jpeg, std::size_t len, double & out);

  // Why the last call failed.
  std::string error() const;

private:
  bool fail(void * handle);
  // Room in scratch_ for any JPEG of this size, so that nothing reallocates.
  void reserve_scratch(int width, int height);

  void * decoder_{nullptr};       // tjhandle
  void * transformer_{nullptr};   // tjhandle
  void * encoder_{nullptr};       // tjhandle
  std::string error_;
  std::vector<std::uint8_t> luma_;
  std::vector<std::uint8_t> scratch_;
};

}  // namespace hp60c_driver

#endif  // HP60C_DRIVER__COLOUR_HPP_
