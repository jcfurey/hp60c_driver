# HP60C vendor control channel

What the camera's maker sends the camera besides standard UVC, as far as it has
been seen. Nothing in this driver uses it; this is a record of what is there and
why it does not help.

## How this was learned

By watching, not by reading. On 2026-12-06 the maker's ROS 2 driver was run once
as a black box while the kernel recorded the USB control transfers between it
and the camera, and its colour topic was measured next to this driver's. No
vendor source was read and no binary was disassembled, and nothing of theirs is
copied here. The recording is not in any repository.

The camera's firmware reports itself as
`DLS_VERc20865=:V01.09_2024110714:V01.19_2024110714:L01`.

## Transport

The UVC extension unit (unit 10, 8 selectors of 64 bytes) is not used the UVC
way. Commands are class requests to the VideoControl interface in which
**`bRequest` is the command**, not SET_CUR or GET_CUR:

| field | value |
|---|---|
| `bmRequestType` | 0x21 to the camera, 0xA1 from it |
| `bRequest` | the command, a printable ASCII code |
| `wValue` | 0x0100 (selector 1) |
| `wIndex` | 0x0A00 (unit 10, interface 0) |
| data | ASCII text, zero-padded to 64 bytes; a register write is its text and terminator only (18 bytes) |

A reply starts with the command byte, then text.

## Commands seen

| `bRequest` | direction | data | meaning |
|---|---|---|---|
| 0x27 `'` | in | `'DLS_VER…` | firmware version |
| 0x29 `)` | in | `)SN=<serial>` | serial number |
| 0x54 `T` | out | `25` | frame rate; sent before each stream start |
| 0x47 `G` | out | `S=C0,R2=3e08,D=27`, then `S=C0,R2=3e09,D=24` | writes a sensor register: bus address, 16-bit register, value. The maker's log calls this pair setting gain 4; it is sent at open and again when the first subscriber arrives. The addresses are where SmartSens sensors keep analogue gain (not verified). |
| 0x48 `H` | out | `0` | unknown; sent before each stream start |
| 0x23 `#` | out | `0` | unknown; once at open |
| 0x22 `"` | out | `80` | unknown; once at open |
| 0x36 `6` | out | `60` | unknown; once at open |
| 0x24 `$`, 0x52 `R`, 0x51 `Q` | out | `1` | unknown; once each at open |

The stream itself is started the ordinary UVC way: probe and commit on interface
1 with format 1, frame 1 and interval 333333. The camera delivers 25 fps.

## What it does not give

- **A brighter colour picture.** With the maker's driver, and so with all of the
  above sent, the colour picture of a dim scene had a median of 5.0 of 255. With
  this driver, which sends none of it, the same scene had 5.3. Whatever the gain
  registers set, it is not the colour sensor's exposure; the depth (infrared)
  sensor's is the likely candidate, and that has not been checked.
- **A way in beside the kernel driver.** uvcvideo passes on only the standard
  UVC request codes (`UVCIOC_CTRL_QUERY`), and usbfs refuses a request to an
  interface that another driver holds. The maker's driver detaches uvcvideo and
  talks to the camera itself. This driver captures through V4L2, so sending any
  of this would mean giving up the kernel's UVC driver.

## Cautions

- **Do not probe.** The firmware does not survive requests it does not expect.
  The version read (0x27) sent as a vendor request, or to a recipient other
  than the interface, came back with stale bytes, a stall or nothing, and after
  a few of those the camera stopped answering and left the bus. The kernel's
  retries and switching the hub port off and on did not bring it back; the
  cable had to be unplugged and plugged in again.
- **Do not raise the unknown numbers.** `80` and `60` could be anything,
  including the power of the infrared projector.
