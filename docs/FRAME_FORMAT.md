# HP60C composite frame format (UVC, 640x642 MJPEG mode)

Established 2026-09-26 on a Jetson Orin Nano (L4T R39.2.1, kernel `uvcvideo`)
purely from captured frames and the vendor driver's *published* ROS output — no
vendor code was read. Every claim below says how it was observed.

## Transport

The camera enumerates as a standard UVC device (`3482:6723`, "ASJ ZNX_NVT") and
streams through the kernel `uvcvideo` driver. No libusb and no vendor
library are needed. It advertises:

| Format | Size | Rate advertised | Rate measured | What a buffer holds |
|---|---|---|---|---|
| MJPG | 640x642 | 30 fps | 24.8 Hz | colour 640x480 and depth 640x480 (this document; the mode the driver uses) |
| MJPG | 320x564 | 30 fps | 24.8 Hz | the same with depth 320x240 |
| MJPG | 160x768 | 30 fps | 24.8 Hz | the same with depth 160x120 |
| MJPG | 1280x720 | 30 fps | none | nothing: the camera accepts the mode and sends no data |
| YUYV | 1280x1040 | 8 fps | 9.85 Hz | colour 1920x1080 and two infrared pictures, no depth |

None of the sizes is the size of a picture. The "640x642" MJPG mode is **not**
a 640x642 JPEG: each V4L2 buffer is a composite of three parts. The other
modes are described under "The other modes" below.

## Buffer layout (640x642 MJPG)

```
offset 0          2560 B   prefix      calibration + per-frame metadata (see below)
offset 2560       ~17 KB   JPEG        colour, baseline JFIF-less JPEG, 640x480, YCbCr 4:2:2
after JPEG EOI    614912 B tail        depth: 614400 B image + 512 B trailer
```

- The JPEG's length varies per frame. Find its end by walking the
  entropy-coded segment after SOS: the first `FF xx` with `xx` not `00` and not
  `D0..D7` is the EOI (`FF D9`). Do **not** use the last `FF D9` in the buffer;
  the depth payload contains that byte pair by chance.
- Observed buffer sizes: 631–634 KB. The prefix and tail sizes were constant
  across all 15 frames examined.

### Colour (the JPEG)

The JPEG holds the picture **bottom row first**. Decoded as it stands it is
mirrored top to bottom (not rotated: left and right are correct) against the
depth image and against the calibration, whose colour intrinsics and
extrinsics describe the upright picture. Reverse the rows; 640x480 in 4:2:2
is a whole number of blocks, so a lossless JPEG flip works too.

Established on a robot standing on a floor (2026-12-05), with the camera
0.12 m above it:

- Depth is upright: its bottom third lies within 3 cm of the floor plane, and
  ranges along a horizontal slice match a 2D lidar at the same bearings
  (median difference 0.15 m, against 0.48 m with left and right swapped).
- The JPEG as it stands shows the floor in its top rows.
- Rotating it 180° leaves text on a screen in view mirrored, and puts
  furniture on the opposite side from the depth image.
- With the rows reversed, the edges of the depth registered to colour fall on
  the same objects with no visible offset.

### Depth (first 614400 bytes of the tail)

- 480 wide x 640 tall, `uint16` little-endian. The image is stored **rotated**:
  `np.rot90(depth, 3)` gives the 640x480 landscape image in the colour
  camera's orientation.
- **The value is depth in 1/16 mm** (max 4095.94 mm). Integer millimetres are
  `(value + 8) >> 4`, rounded. Plain `>> 4` truncates, which biases everything
  by −0.47 mm on average.

  Evidence for the fraction (100 frames, static scene): the distinct raw
  values in a narrow range sit on a ladder whose spacing grows as Z² (0.63 mm
  at 1.02 m, 1.4 mm at 1.52 m, 3.8 mm at 2.53 m, 9.3 mm at 3.95 m, matching
  (Z/1.02 m)² to within 3%). That is the signature of depth computed from
  quantised disparity. It also explains why the low nibble is far from uniform
  (χ²/dof ≈ 189,000) and sticky per pixel: values snap to rungs. It is not a
  flag field.
- `0` = no measurement (~39% of pixels in the test scene).

Evidence: against the vendor node's published `depth0/image_raw` (16UC1, mm,
registered to the colour camera) for the same static scene, warping our decode
with the two intrinsic sets below (no extrinsic rotation, x-shift searched)
gave correlation 0.978 over 172,485 pixels, median ratio 1.0007 and median
absolute error 18 mm.

### Trailer (last 512 bytes of the tail)

Mostly zero. Not yet decoded.

### Prefix (2560 bytes)

Two regions: static calibration (bytes 0–1023) and per-frame metadata (bytes
1024–2559). Verified across 15 frames from two capture sessions.

#### Calibration: bytes 0–1023, constant

Little-endian 32-bit words:

| word | type | value (this unit) | meaning |
|---|---|---|---|
| 0–1 | — | `0x6dac62ce 0x6acc4ce8` | not written by the camera: leftovers in its buffer (see below) |
| 2–5 | f32 | 443.635, 443.320, 321.799, 238.200 | **depth** fx, fy, cx, cy (px) |
| 6–10 | f32 | 0 | probably depth distortion (all zero) |
| 11–14 | f32 | 590.229, 589.842, 332.799, 232.275 | **colour** fx, fy, cx, cy (px) |
| 15–19 | f32 | 0 | probably colour distortion (all zero) |
| 20–28 | f32 | ≈ identity, 2.31° roll | **R**, row-major 3x3 rotation |
| 29–31 | f32 | −12.036, −0.254, −0.043 | **t**, millimetres (12.04 mm baseline) |
| 32–33 | u32 | 90, 100 | unknown integers |
| 34–255 | — | 0 | unused |

Words 0–1 were `0x6dac62ce 0x6acc4ce8` in every frame on 2026-09-26 and
`0x6dac62ce 0x6e905ce8` on 2026-12-06. After the 1280x1040 mode had been used
that day, every frame of the MJPG modes started with
`FF D8 FF DB 00 84 00 06` instead: the first eight bytes of that mode's JPEG,
which sits at the start of its buffer. So the camera does not write these
eight bytes in the MJPG modes, and they are not data.

R is a proper rotation (‖RRᵀ−I‖ < 6e-8, det = 1). Convention, established by
testing all four candidates against the vendor's registered output:

```
P_colour = R · P_depth + t        (P in mm, camera frames, z forward)
```

Registering depth into the colour camera with this convention (no distortion,
nearest pixel, z-buffer min) matches the vendor's `depth0/image_raw` with
correlation 0.9978, median |error| 7.6 mm and 95.4% of pixels within 2%
(99,422 pixels). The alternatives scored 13–32 mm; no registration scored 106 mm.
The remaining error is consistent with vendor-side filtering: only 14% of
pixels match to ≤1 mm. The frames also came from different moments.

Intrinsics are per-unit calibration, so read them from each frame rather than
hard-coding them.

#### Per-frame metadata: bytes 1024–2559

Only bytes 1024–1135 change between frames. Among them, as little-endian u32
words:

| word | meaning | evidence |
|---|---|---|
| 256–257 | u64 timestamp, µs | steps of ~40,320 per frame |
| 258–259 | u64 timestamp, µs | a second clock, ~6.9 ms later than 256 |
| 268, 274 | **JPEG length in bytes** | equals the parsed JPEG size exactly, every frame |
| 269, 275 | timestamp, ms | steps of 40 |
| 270, 276 | copies of words 256 and 258 | |
| 272 | timestamp, whole seconds | |
| 273 | ? | changes rarely |
| 278, 279, 283 | ? | vary per frame; 279 and 283 move together |

The rest of words 280–639 (all except 283) is non-zero but constant, and doesn't
look like floats. It's unknown.

**Frame rate:** timestamps step by 40.3 ms, so the camera delivers **~24.8 fps**,
not the 30 fps the UVC descriptor advertises. One frame in five was missing
from a v4l2 capture (an 80.6 ms step).

## The other modes

Examined 2026-12-06 by selecting each advertised mode through V4L2
(`v4l2-ctl --set-fmt-video ... --stream-mmap`) and looking at the buffers. The
camera kept running through every switch. From starting `v4l2-ctl` to the
first buffer takes about 1.5 s.

### 320x564 and 160x768 MJPG

The 640x642 layout with a smaller depth image and nothing else changed:

| Mode | Buffer | Depth image as stored | Upright |
|---|---|---|---|
| 320x564 | 2560 B prefix + JPEG + 153600 B + 512 B | 240 wide x 320 tall | 320x240 |
| 160x768 | 2560 B prefix + JPEG + 38400 B + 512 B | 120 wide x 160 tall | 160x120 |

- The JPEG is still the 640x480 colour picture, and prefix word 268 still
  holds its length.
- The depth image is `uint16` little-endian, rotated as in the 640x642 mode
  (taking the buffer as 320x240 or 160x120 row by row gives a vertical
  neighbour difference 11 to 19 times larger), with the same largest value
  (65422, 4089 mm in 1/16 mm) and a similar share of zeros.
- The calibration words are the same numbers as in the 640x642 mode: they
  still describe a 640x480 depth image. Scaling them for the smaller image has
  not been checked against a scene, nor has the small image been compared
  with the full one.
- Buffers arrive 40.3 ms apart, as in the 640x642 mode.

### 1280x720 MJPG

Format negotiation and stream start succeed and then nothing arrives: in 6 s
`uvcvideo` counted 0 frames and 0 packets. The camera was unaffected.

### 1280x1040 "YUYV"

The node streams this mode when `stream_mode` is `infrared`.

Not YUYV video. Every buffer is 2,662,400 bytes (1280 x 1040 x 2) and arrives
9.85 times a second (80 buffers in 8.1 s; the intervals ran from 90 to 117 ms).
Layout:

```
offset 0          41-77 KB   colour JPEG, 1080 wide x 1920 tall as stored
(to 204800)                  after the JPEG: not understood
offset 204800     614400 B   infrared picture 1
offset 819200     614400 B   8-byte time, then constant data
offset 1433600    614400 B   infrared picture 2
offset 2048000    614400 B   8-byte time, 4 more bytes that change, then constant data
```

There is no depth image and no calibration prefix.

**Colour.** The JPEG starts at byte 0; its end has to be found by walking the
scan, as in the 640x642 mode. It is the upright picture transposed: upright
(1920x1080) is `stored.T`. Against the upright 640x480 picture of the 640x642
mode, taken a second or two apart on a still scene (three pairs), it fits

```
x_big = 3.00 * x_small        y_big = 2.25 * y_small
```

with a correlation of 0.99 and offsets under a pixel. So it shows the same
field of view, three times as wide and 2.25 times as tall in pixels, and the
two pictures cannot both have square pixels. Depth registered into the
640x480 picture with the prefix's calibration (fx ≈ fy) lands on the right
objects, so the calibration for the big picture should be fx and cx times 3,
fy and cy times 2.25; that has not been checked directly. Its brightness is
the same: in a dim room the three big pictures had means of 7.0 to 7.1 of 255
and the three small ones 7.0 to 7.2. The JPEG is new in every buffer.

**Infrared.** Each picture is 480 wide x 640 tall as stored, `uint16`
little-endian holding a 10-bit value in the top bits (`value >> 6` is
0–1023; the low six bits are zero). `np.rot90(ir, 3)` gives the upright
640x480 picture, the same rotation as depth, and it is on the depth image's
pixel grid: a television screen, which returns no depth, is the same
rectangle in both.

- The scene is lit by the camera's own dot projector, so the picture is the
  dot pattern on whatever is in front of the camera, and does not depend on
  the room's light: its mean was 248 to 250 of 1023 with the room's only
  light, a television, lit and dark, while the colour picture's mean went
  from 30 to 7 of 255. A floor 0.12 m below the camera saturates (6% of
  pixels at 1023).
- The two pictures are two sensor frames, not two cameras: they match with no
  shift (correlation 0.9992, mean absolute difference 8 of 1023).
- The 8 bytes at the start of the block after each picture are a 64-bit time
  in microseconds that changes only when the pictures do. The two times in a
  buffer are 40.32 ms apart in most buffers (one sensor frame), with either
  one the later, and 33.6 ms apart in a few.
- The pictures are not new in every buffer: 35 new pairs in 80 buffers (4.4 a
  second), in runs of 1 to 5 buffers carrying the same pair. Between new
  pairs the time steps by a whole number of sensor frames (2, 8 and 10 were
  seen). Through the node later the same day the pattern held for seconds at
  a time: four new pictures every 12 or 14 sensor frames (7 to 8 a second),
  either as four consecutive frames and then a gap of 9, or as two pairs 5
  and 7 frames apart.

**The constant blocks.** After the time, the rest of each block was the same
in every buffer and in two streams started ten minutes apart, except a 32-bit
number at offset 8 of the second block. That number changes now and then and
runs a few seconds to tens of seconds behind the time, counted in
milliseconds. The two blocks differ from each other, and the first 230,400
bytes of the first differ in their statistics from the rest of it. The bytes
have a two-byte rhythm but nothing repeats at a row length of 480, 640, 960
or 1280, so they do not look like pictures.

**Starting up.** The first two buffers of a stream are stale: they carried an
older colour picture, and once an infrared block that was partly other data.
Discard them.

## Open questions (next milestones)

1. ~~Meaning of the low 4 depth bits~~: resolved. It's the 1/16 mm fraction
   (see Depth).
2. The 512 B trailer, prefix words 0–1 and 32–33, and the constant block at
   words 280–639.
3. Whether the vendor applies filtering we want to match (it reports fewer
   near-range points: min 341 mm vs our 5th percentile ~540 mm raw).
4. ~~Frame rate~~: resolved. The sensor cycle is 40.3 ms (24.8 Hz), but the
   camera sends 5 of every 6 cycles: the device timestamps show one 80.7 ms gap
   exactly every 5 frames. The host loses nothing: `uvcvideo` stats over 100
   frames show 0 errors, 0 invalid, 0 empty. Effective rate ~20.7 fps. Every
   delivered frame is fresh (no repeated depth or JPEG payload in 99
   consecutive pairs). On a static scene, per-pixel depth changes ~21 mm
   between frames: that is raw sensor noise, relevant to filtering.
5. ~~The other composite sizes (320x564, 160x768)~~: examined, with the two
   remaining modes, under "The other modes".
6. In the 1280x1040 mode: what the two constant blocks are, what follows the
   JPEG in the first 204800 bytes, whether the buffer holds the JPEG's length
   or a time for the colour picture, and whether the 1920x1080 picture holds
   more detail than the 640x480 one (it has only been seen in a dim room).
