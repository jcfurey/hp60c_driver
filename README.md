# hp60c_driver

Open, clean-room ROS 2 driver for the **Angstrong Nuwa HP60C** RGB-D camera
(USB `3482:6723`, sold by Yahboom), targeting ROS 2 Jazzy, Kilted and Lyrical.

It exists to replace the vendor `ascamera` package, which wraps closed prebuilt
`.so` libraries that cannot be modified, fixed or moved to the GPU.

## Clean-room rule

This repository must contain **no vendor source and no vendor binaries**, and no
code derived from disassembling them. Implementations are written only from
observed device behaviour (USB descriptors, captured frames, published outputs,
and the USB traffic between the camera and the maker's driver run as a black
box) and the written specification in `docs/`. Captured frames and recordings
of that traffic stay out of the repository. Interoperability research notes live in
`jcfurey/jcfurey-jetson-ws` → `docs/HP60C_REVERSE_ENGINEERING.md`.

## Usage

```bash
# in a colcon workspace
git clone https://github.com/jcfurey/hp60c_driver src/hp60c_driver
rosdep install --from-paths src --ignore-src -y     # pulls libturbojpeg
colcon build --packages-select hp60c_driver
ros2 launch hp60c_driver hp60c.launch.py            # namespace /hp60c
ros2 launch hp60c_driver hp60c.launch.py params_file:=my_hp60c.yaml
ros2 param set /hp60c/hp60c color.exposure_mode software   # driver AE + auto gain
ros2 param set /hp60c/hp60c color.digital.mode auto        # brighten a dim picture
ros2 param set /hp60c/hp60c stream_mode infrared            # infrared instead of depth
ros2 param describe /hp60c/hp60c color.gain                 # the camera's range
```

Topics, each computed only while someone subscribes:

| Topic | Type | Notes |
|---|---|---|
| `color/image_raw` | Image `rgb8` 640x480 | JPEG decoded with libturbojpeg, turned upright; 1920x1080 in infrared mode |
| `color/image_raw/compressed` | CompressedImage `jpeg` | the camera's own JPEG with its rows reversed, losslessly and without decoding to pixels (about 10% of an Orin Nano core); re-encoded while digital brightening changes the picture |
| `depth/image_raw` | Image `16UC1`, mm | depth camera frame |
| `aligned_depth_to_color/image_raw` | Image `16UC1`, mm | registered to the colour camera |
| `depth/image_filtered` | Image `16UC1`, mm | `depth/image_raw`, noise-filtered |
| `aligned_depth_to_color/image_filtered` | Image `16UC1`, mm | filtered, then registered |
| `ir/image_raw` | Image `mono16` 640x480 | the infrared camera's picture; in infrared mode only, where there is no depth (below) |
| `*/camera_info` | CameraInfo | from the per-unit calibration in the stream |
| `/tf_static` | | `hp60c_color_optical_frame` → `hp60c_depth_optical_frame` (and optionally `base_frame_id` → colour) |
| `/diagnostics` | DiagnosticArray | connection, frame rate, lost frames, exposure/gain |

Settings live in `config/hp60c.yaml` (pass your own with `params_file:=...`).
Every parameter carries a description and its valid range (`ros2 param describe`).

| Parameter | Default | |
|---|---|---|
| `device` | `""` | `/dev/videoN`; empty = find the camera by USB id |
| `color_frame_id`, `depth_frame_id` | `hp60c_{color,depth}_optical_frame` | |
| `base_frame_id` | `""` | if set, also publish this body frame (x forward, z up) at the colour camera; leave empty when a URDF already places the optical frame |
| `publish_tf` | `true` | |
| `best_effort` | `false` | see QoS below |
| `use_cuda` | `true` | |
| `capture_buffers` | `16` | V4L2 buffers (2 to 32) frames wait in while the node is held up; once all are full, frames are lost. 16 ride out about half a second |
| `stream_mode` | `depth` | `depth` or `infrared`: what the camera streams; below |
| `filter.*` | | depth filter, below; changeable at runtime |
| `color.exposure_mode` | `auto` | `auto`, `manual` or `software`; below |
| `color.software_ae.*` | | the driver's auto exposure + auto gain; below |
| `color.<control>` | the camera's | its UVC controls, declared when it first connects; below |
| `color.digital.mode` | `disabled` | `disabled`, `manual` or `auto`: brightening by the driver; below |
| `color.digital.*` | | gain, target, gamma, white balance; below |

The first six are read-only (fixed at startup); `ros2 param set` on them is refused
rather than silently ignored. Everything else applies at runtime.

**Infrared instead of depth (`stream_mode`).** The camera sends either depth or
its infrared camera's pictures, never both. `stream_mode` chooses, at startup
or at runtime; a change restarts the stream, which takes about 2 s.

- `depth` (the default): everything in the table above except `ir/`.
- `infrared`: `ir/image_raw` and `ir/camera_info`, and the colour topics at
  1920x1080. The depth topics stay silent.

The infrared picture is what the depth camera sees: the scene lit by the
camera's own dot projector, so it does not depend on the room's light. It is
640x480 `mono16` holding the camera's 10-bit values in the top bits (0 to
65472, so a viewer scales it as it stands), in the depth camera's frame and on
the depth image's pixel grid, with the depth intrinsics in `ir/camera_info`. A
surface 0.1 m away saturates it. About 8 pictures a second arrive, unevenly:
the camera sends them two at a time and has new ones in only some of its
buffers, so pictures 40 ms apart are followed by a gap of 0.2 to 0.4 s. Each
is stamped from the camera's own time for it, so the stamps show that spacing.

The colour picture in this mode is 1920x1080, about 10 a second. It is the
same view as the 640x480 one, stretched to 16:9, and exposed the same: no
brighter in the dark. `color/camera_info` carries the calibration scaled to
match (3 times across, 2.25 times down). The compressed topic is the camera's
JPEG turned upright without decoding, which makes it a 4:4:0 JPEG.

The infrared stream carries no calibration. The node keeps the one the depth
stream gave it, and when it starts in infrared mode it runs the depth stream
for a moment first to read it (about 2 s more).

Measured on the Orin Nano (Jazzy, 2026-12-06), in percent of a core: nothing
subscribed 1, `ir/image_raw` 7, the compressed colour topic 28,
`color/image_raw` 38, all of them with brightening on 55. Turning the big JPEG
upright takes 20 ms, decoding it 11 ms. A buffer in this mode is 2.6 MB and
takes a tenth of a second to arrive, so messages are 0.1 to 0.2 s old when
they are published.

**Depth filtering (on by default; raw always published too).** Raw depth jitters
~19 mm frame to frame on a static scene. The `*/image_filtered` topics apply a
per-pixel temporal average, which resets instantly when a pixel changes by more
than `filter.temporal_reset_fraction` (3%) so motion doesn't smear, followed by
a 3x3 median over valid neighbours. They never fill holes or invent depth.
Parameters: `filter.enabled`, `filter.temporal`, `filter.temporal_alpha` (0.4),
`filter.temporal_reset_fraction` (0.03), `filter.spatial`. The `*/image_raw`
topics are untouched, for consumers that do their own filtering.

**Exposure, gain and white balance.** The camera's UVC image controls become
parameters under `color.` when it first connects: their ranges and the camera's
current values come from the camera, and the node logs every control it offers.
Names are fixed per control (they don't follow the kernel's labels, which changed
between kernel versions): `exposure_us` (UVC steps of 100 µs), `gain`,
`auto_white_balance`, `white_balance_temperature`, `exposure_dynamic_framerate`,
`power_line_frequency`, `brightness`, `contrast`, `saturation`, `hue`, `gamma`,
`sharpness`, `backlight_compensation`, whichever the camera has. Values given in
the parameter file are applied on every (re)connect. `color.exposure_mode`
chooses who sets exposure:

- `auto`: the camera's own auto exposure (its default). `gain` still applies.
- `manual`: `color.exposure_us` and `color.gain` as set.
- `software`: the driver's auto exposure and auto gain. UVC has no auto-gain or
  ISO control, and the camera's own AE can't be bounded, so the driver closes
  the loop itself: it measures each frame's mean brightness (from a 1/8-scale
  decode of the JPEG) and drives exposure and gain toward
  `color.software_ae.target_brightness` (110 of 255). It lengthens exposure first, up
  to `max_exposure_us` (30 ms, which bounds motion blur and stays under the ~40 ms
  frame period), and only then raises gain, up to `max_gain`. When darkening, it
  drops gain first. Setting `min_gain` = `max_gain` turns auto gain off. It moves
  only when brightness leaves a ±10% band (`tolerance`), waits 3 frames for each
  change to show, and halves its step if it overshoots, so it settles even
  though cameras' gain scales differ.

The node writes switches before the values they gate: the camera refuses
`exposure_us` while its auto exposure is on, and `white_balance_temperature`
while auto white balance is on. A refused write is logged once and the stream
goes on. `/diagnostics` shows the exposure mode, the exposure and gain in use (read
back once a second, so the camera's own AE can be watched too) and, in software
mode, the measured brightness. Exposure of the depth (IR) sensor is not a UVC
control and is out of reach for now.

**What the HP60C offers** (checked on the camera, 2026-12-05). Two controls and
nothing else: an exposure mode with the entries Auto and Shutter Priority, and
an exposure time (625..160000, default 40000). No gain, no white balance, no
picture controls. The exposure time cannot be used:

- The kernel accepts an exposure time only in a Manual mode, which the camera
  does not have. In Shutter Priority the write fails with "Permission denied".
- The camera ignores it anyway. Sent directly over USB in Shutter Priority it
  reads back as set, but the picture and the 25 fps frame rate are the same at
  625 and at 160000, also when the stream is restarted in between.

So on this camera `color.exposure_mode` is `auto` only. The node says so when it
connects, declares no `color.exposure_us`, refuses `manual` and `software`, and
reports no exposure value on `/diagnostics`. `manual` and `software` are kept
for a camera or firmware that has the controls. The camera's own exposure does
not brighten a dim room: a room lit by a television comes out at a median of 5
to 20 of 255, and one lit by two lamps at 15. The maker's own driver gets the
same picture (a median of 5.0 against 5.3, same scene). What it sends on the
camera's vendor channel does not touch colour exposure, and cannot be sent
beside the kernel's UVC driver anyway (`docs/VENDOR_CONTROL.md`).

**Digital brightening (off by default).** What is left is brightening the
picture after the camera has taken it. `color.digital.mode`:

- `disabled`: the camera's picture as it is.
- `manual`: `color.digital.gain`, 1 to 64. It works on linear light (the sRGB
  curve is undone, then put back), so 2.0 does to the tones what one more stop
  of exposure would, and it clips at white.
- `auto`: the gain that brings the mean brightness to
  `color.digital.target_brightness` (90 of 255), up to `color.digital.max_gain`
  (32). It is measured on every frame from a 1/8-scale decode, also while nobody
  subscribes, so the first picture a subscriber gets is already right. The gain
  moves a fifth of the way per frame, holds still within 10% of the target so
  that a television in the room does not pump the picture, and never goes below
  1: the camera's own picture is never darkened.

In `manual` and `auto`, `color.digital.gamma` (above 1 lifts the shadows without
clipping the highlights) and `color.digital.red_gain` / `color.digital.blue_gain`
(white balance, which the camera does not offer) apply as well. Depth is not
touched. `/diagnostics` shows the mode and the gain in use.

This is arithmetic on an 8-bit JPEG, not sensitivity: a dim picture becomes
visible, and so do its noise and the JPEG's blocks. In the television-lit room
(mean 10 of 255) `auto` runs at its limit of 32 and brings the mean to 60 to 90
depending on what is on; the picture is coarse but shows the room. While the
picture is being changed, `color/image_raw/compressed` is encoded from the
changed picture (`color.digital.jpeg_quality`, 90) so that both topics show the
same thing; otherwise it stays the camera's own JPEG. Cost on the Orin Nano,
in percent of one core (2026-12-06, 24.8 Hz delivered throughout):

| subscribed | `disabled` | `auto` |
|---|---|---|
| nothing | 0.5% | 3% |
| `color/image_raw` | 13% | 19% |
| `color/image_raw/compressed` | 9.5% | 28.5% |
| both | 21.5% | 32.5% |

**CUDA backend (optional).** Where a CUDA compiler is found at build time (e.g.
JetPack's `/usr/local/cuda`), depth unpacking and registration can run on the
GPU. If no GPU is usable at runtime, the node logs it and uses the CPU path, and
it falls back the same way if CUDA fails mid-run. The CUDA results are tested
against the CPU path (`test/test_cuda_registrar.cpp`: unpacking identical,
registration within 1 mm at <0.1% of pixels). It passes on the Orin Nano's GPU
and on an RTX 5090. Measured on the Orin (percent of one core):

| subscribed | CPU path | CUDA |
|---|---|---|
| filtered aligned depth | 34.5% | **15.2%** |
| raw aligned depth | 23.6% | **3.5%** |
| colour + depth + both aligned | 56.2% | **31.8%** |

If the GPU is unavailable (the dev unit's once failed to power on with nvgpu
`ACR bootstrap failed`), the node says so and runs everything on the CPU.

**ROS 2 conventions.** Frames follow REP 103/105: `*_optical_frame` is z forward,
x right, y down, and `base_frame_id` adds the usual body frame (x forward, z up).
Depth is REP 118 (`16UC1` millimetres, 0 = no measurement). Image stamps are the
acquisition time, as `sensor_msgs/Image` defines it: uvcvideo's timestamp for
the frame moved onto the ROS clock, which takes the USB transfer time of each
~630 KB frame out of the stamp. Publishers follow REP 2003: reliable, volatile
(the system default), which serves reliable and `SensorDataQoS` subscribers
alike. The keep-last depth is 2, because intra-process comms needs an explicit
depth. Per topic, the
standard `qos_overrides.<topic>.publisher.{reliability,history,depth}` parameters
change it at startup. The compressed topic is the image_transport `compressed`
transport, so `image_transport` subscribers and `republish` work with it. The
node is an `rclcpp_components` component, reports to `/diagnostics` through
`diagnostic_updater`, and validates every parameter against its descriptor.

**Riding out stalls (`capture_buffers`).** The capture thread publishes each
frame itself, so while a `publish()` blocks, the camera's frames wait in the
V4L2 buffers, and are lost once those are full (`Frames lost on the host` in
`/diagnostics`). With Fast DDS a `publish()` now and then blocks for a third of
a second, as another node starts on the same machine or a few seconds later.
Opening that node's shared-memory port runs a health check
(`SharedMemGlobal::Port::healthy_check`), and when another process has checked
the same port a moment earlier, the check sleeps for 333 ms with Fast DDS's
locks held. `strace` showed exactly that in a subscribing process on the Orin
Nano (Fast DDS 2.14.7, 2026-12-19); the driver's own stalls are the same
length, 0.27 to 0.35 s. Fast DDS 3.6.2 still has the sleep; its `master` and
`3.2.x` branches retry after 1 ms instead. Four buffers held about 0.1 s and
lost 6 frames per stall. The default of 16 holds about half a second and lost
none, at the price that a node which cannot keep up at all runs that far
behind before it loses frames.

The node needs the camera bound to the kernel's `uvcvideo` driver. The vendor
SDK detaches that. If `/dev/video*` is missing after the vendor driver ran,
re-plug the camera or re-authorize its USB device.

## Measured (Jetson Orin Nano, Jazzy, 2026-09-26)

| | this driver | vendor `ascamera` |
|---|---|---|
| Frame rate delivered | ~20.7 Hz on all streams | RGB 19 Hz, depth 12 Hz |
| CPU, nothing subscribed | 0.3% of a core | 0% |
| CPU, colour + depth + aligned + JPEG | 32% of a core | ~50% (RGB + depth only) |
| Aligned depth vs vendor | correlation 0.999, median 5 mm, 99% within 2%, 58% vs 56% coverage | — |
| Depth noise, static scene (per-pixel temporal std, median) | raw 18.5 mm → filtered 8.7 mm, same coverage | — |
| CPU, filtered aligned depth only (the default consumer) | 35% of a core (filter itself: 2.2 ms/frame) | — |

The camera itself emits ~24.8 fps. About 1 frame in 5 is lost below the driver
(plain `v4l2-ctl` shows the same drops).

## Status

- **Milestone 1: frame format** decoded (`docs/FRAME_FORMAT.md`).
- **Milestone 2: calibration** decoded: intrinsics, depth→colour extrinsics,
  per-frame device timestamps.
- **Milestone 3: ROS 2 node** built and tested on hardware as above. It builds and
  passes its tests on Jazzy, Kilted and Lyrical.

- **CUDA backend** for depth unpacking + registration: verified on the Orin Nano
  and an RTX 5090; roughly halves the node's CPU on the Orin.
- **Camera controls and software auto exposure / auto gain**: unit-tested against
  simulated cameras, and run end to end against an emulated UVC device. The
  HP60C turned out to offer none of them (above).
- **Digital brightening**: unit-tested, and run on the HP60C.
- **Infrared mode** (`stream_mode: infrared`): unit-tested, and run on the
  HP60C, switching both ways at runtime and starting in either mode.
- **Capture buffers** (`capture_buffers`): unit-tested, and run on the HP60C.
  With the process stopped for 0.42 s eight times, 4 buffers lost about 70
  frames and 16 lost none.
- **The camera's other video modes** are described in `docs/FRAME_FORMAT.md`:
  the one the infrared mode uses, and two with a smaller depth image, which
  the node does not use.

Next: move the depth filter onto the GPU too. JPEG decode stays on the CPU: the Orin Nano
has no hardware JPEG engine, and nvJPEG would still Huffman-decode on the CPU.
