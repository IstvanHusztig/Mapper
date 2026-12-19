# Result: a camera (visual odometry) for dMapper

Answer to `reports/visual_odometry_brief.md` (discussion of 2026-12-08). The magnetometer plan
(`magnetometer_module_solution.md`) is dropped. Lines marked *(estimate)* are reasoning, not measurements.

## User's answers

- **Q3 Mounting:** there is room at the front of the rig, in or beside the LiDAR cage, for a camera (about 4 × 4 cm)
  plus LEDs, with a clear view forward and to the sides.
- **Q5 Budget:** about €80-150 for camera and lens plus €30-60 for LEDs and driver is fine.
- **Light:** white (visible), not infrared.
- **Power for the LEDs:** from the rig's DeWalt 12 V pack.
- **Camera chosen by the user:** Arducam B0165 (below).

## Chosen hardware

### Camera: Arducam B0165
"OV9281 1MP Monochrome Global Shutter Camera Module with M12 Mount lens for Raspberry Pi"
(https://www.arducam.com/ov9281-mipi-1mp-monochrome-global-shutter-camera-module-m12-mount-lens-raspberry-pi.html):
- OmniVision OV9281, **monochrome, global shutter**, 1280 × 800, 3 µm pixels, no IR-cut filter.
- MIPI CSI-2 to the Pi 5's camera port; Raspberry Pi 5 supported; standard driver (`dtoverlay=ov9281`, libcamera).
- Board 40 × 40 mm. Cables in the box include a 150 mm 22-pin (0.5 mm pitch) cable for the Pi 5.
- **External trigger:** Arducam's trigger guide names the B0165: add `trigger-mode=1` to the `ov9281` overlay in
  `config.txt`. The trigger input is a pad on the board (labelled XVS, FSIN or Trigger depending on the revision);
  locate it on the delivered board. Use a current Raspberry Pi OS kernel: a recent fix makes the sensor reliably
  wait for the trigger (raspberrypi/linux PR #7739; another user runs two triggered OV9281 at 30 Hz on a Pi 5).
- Price about $42 (Arducam); available in Germany (e.g. Antratek).
- Its stock lens (82° diagonal, 70° horizontal) is too narrow and is replaced (next section).

Why not the alternatives:
- InnoMaker IMX296 mono (better sensor, trigger and strobe): not obtainable in Germany at the moment.
- Waveshare OV9281-160 (€35.69 at Eckstein, 160° lens): no trigger pin documented; usable only without trigger
  (fallback, see Timestamps).
- Official Raspberry Pi Global Shutter Camera: colour sensor (IMX296LQR-C), less light per pixel, C/CS lens.
- Arducam IMX291 USB fisheye: rolling shutter, unsuitable on a handheld rig.

### Lens: TREEYE M12 1.4 mm fisheye (AliExpress, TREEYE Official Store, about €27)
- M12 × 0.5 thread, 1.4 mm, made for 1/1.8" sensors, so its image covers the OV9281 fully.
- **Order the "650nm IR Filter" variant** (white light is used; the cut filter keeps the image slightly sharper).
- Field of view on the OV9281 *(estimate, equidistant fisheye model)*: about **157° horizontal, 186° diagonal**.
  This gives a wide overlap with the LiDAR (see Mount).
- **Focus: set close, at about 20-30 cm, then lock it** (glue or lock ring; calibration is lost if focus moves).
  *(estimate: at f/2 with a 2-pixel blur circle the hyperfocal distance is about 16 cm; focused at about 20 cm,
  everything from about 9 cm to infinity is sharp.)* Cave distances range from 10-20 cm in a squeeze to tens of
  metres in a chamber; the corridor recordings' typical 1.3-1.7 m do not apply.
- The front dome stands out: protect it with a short rim, keep the LEDs behind the glass.

### Light (white, pulsed with each frame)
- 3-4 high-power white LEDs behind wide-angle optics or a diffuser, together covering the lens's field of view.
- **Switched by the same pulse from the Pi that triggers the camera** (see Timestamps): on only around the exposure
  (about 1-1.5 ms per frame). At 15 fps that is about 2 % duty cycle, so high peak brightness costs little battery.
- The LED driver must switch on in well under 100 µs *(estimate)*.
- **LEDs 5-10 cm away from the lens axis**, not a ring right around it: light from next to the lens reflects
  straight back off water droplets, breath and dust. LEDs pointing forward and outward, not onto the LiDAR's window.
- Power: DeWalt 12 V pack → constant-current LED driver with an enable input. A buffer capacitor close to the driver
  keeps the current pulses away from the LiDAR's and the Pi's supply.
- The team will see the rig flash 10-20 times a second.

### Mount
- **LiDAR on this rig:** Livox Mid-360S, base screwed to the round vertical front plate, dome pointing forward
  (rotation axis along the walking direction). Field of view 360° × 59°, from −7° to +52° measured from the plane of
  its base (Livox Mid-360S page and dealer specifications). Mounted this way, its ring sweeps round the passage
  (walls, floor, ceiling) and covers directions from about **38° to 97° off the walking direction**, all the way
  round. Straight ahead (0-38°) has no LiDAR points.
- **Camera looking straight forward, no tilt.** With the 1.4 mm fisheye (about ±78° horizontally, more along the
  diagonals) the camera overlaps the LiDAR in a broad ring around the image, on all walls, which is the part that
  matters for travel along the passage.
- **Camera and LEDs on the rim of the front plate, beside the LiDAR, not in front of the dome**, so they stay behind
  the −7° edge of the LiDAR's view and do not shadow its scan. The exact position depends on the height of the
  Mid-360S's optical centre above its base; to be settled when the bracket is built.
- Rigid: on the same plate as the LiDAR, screwed, no rubber. The LiDAR's dome and cage bars at the edge of the image
  are masked once at calibration.
- The Unitree L2 (if used on this rig) has a different field of view: check it separately.

## Recording contract (dLidar side; dMapper reads it)

### Exposure and image settings
- Global shutter, **fixed exposure about 1 ms** *(estimate: at 1.75 m/s, walls at about 1.5 m, about 800 pixels per
  second of motion at the side of a wide image, plus hand rotation; closer walls in a squeeze move faster, but there
  the light is also much stronger, so the exposure can be shorter)*.
- **Fixed analogue gain**, no auto-exposure, no automatic image processing. Exposure and gain logged per session.
- Raw 8 or 10 bit mono, **15 fps** (10-20 allowed).

### Timestamps (the hard requirement: a few ms, same clock as LiDAR and IMU)
- **The Pi generates one pulse per frame** with a hardware timer or PWM at a fixed rate. The same pulse goes to
  - the camera's trigger input (starts the exposure), and
  - the LED driver's enable input (light on for the exposure).
- The Pi records the time of each pulse in its own clock, **the same clock dLidar uses for the LiDAR and IMU data**
  (to confirm which one: CLOCK_MONOTONIC or another).
- Each frame's time = pulse time + **fixed sensor delay** + half the exposure. The sensor delay is constant and is
  measured once at calibration (step 2 below); it must not be assumed zero.
- Frames are matched to pulses by count. libcamera's own frame timestamp is stored as well; its spacing detects a
  missing or extra frame, which must be logged.
- **Fallback without trigger** (e.g. the Waveshare board): the camera runs freely, each frame takes libcamera's
  timestamp, the constant offset is estimated in calibration from gyro against image rotation, and the LEDs stay on
  continuously (much more power and heat).

### Files
Per session, beside the LiDAR file:
- Images: one file per frame (lossless, e.g. PNG) or one lossless container file.
- An index (CSV or binary): `frame_seq, t_pulse_ns, t_frame_ns (pulse + delay + exposure/2), t_libcamera_ns,
  exposure_us, gain`.
- Session header: camera model (Arducam B0165, OV9281), lens (TREEYE 1.4 mm, 650 nm filter), resolution, bit depth,
  frame rate, LED setting, driver/kernel version, and the id of the calibration that applies.

### Storage
1280 × 800 × 1 byte ≈ 1.0 MB per frame; at 15 fps ≈ 15 MB/s ≈ **55 GB per hour** uncompressed *(arithmetic)*. The
brief's "a few GB per half hour" is too low. Options: lossless compression, 10 fps, or a cropped mode. The Pi 5 should
write to NVMe, not an SD card. Decide after the first test recording.

## Calibration procedure (once per rig; check per session)

1. **Lens (intrinsics):** Kalibr with a printed AprilGrid, fisheye model (equidistant / Kannala-Brandt), at the
   locked focus. Record by moving the rig in front of the board in good light, including close range.
2. **Camera to IMU (rotation, position, time offset):** Kalibr camera-IMU calibration with the LiDAR's built-in IMU,
   recorded with the trigger running. The estimated time offset is the sensor delay of the timestamp rule above.
3. **Camera to LiDAR:** chain step 2 with the LiDAR-to-IMU transform from the datasheet. Check by projecting LiDAR
   points onto the images: edges must line up. Refine if needed.
4. **Per session:** a 20-30 s start routine (rest, then a few quick rotations) lets dMapper check the time offset from
   gyro rotation against image rotation. This fits the existing rest at start and end.

## Test recordings to make

| # | Recording | Purpose |
|---|---|---|
| R0 | Calibration: AprilGrid, then camera-IMU motion | Steps 1-3 above |
| R1 | Rig still 30 s, then sharp rotations | Time-offset check; must be within a few ms |
| R2 | The known 105 m corridor, out and back, in the dark with the LEDs | Offline test tool (brief step 1): camera travel along the blind stretch against the accepted trajectory |
| R3 | A cave blind passage, out and back | Same test on rock; the passage fit gives the reference |
| R4 | A cave stretch walked once | The use the passage fit cannot cover |
| R5 | A squeeze (walls at 10-30 cm) | Focus, overexposure and blur at very close range |
| R6 | A large chamber | Shows where the light no longer reaches; dMapper must ignore the camera there |
| — | In every recording: walking at normal pace (1.15-1.75 m/s) | Motion blur check |

Criterion (from the brief): worth building into dMapper if the camera gives travel along a blind passage to about
1 % of the distance or better.

## Open points

- Locate the trigger pad on the delivered B0165 and confirm its logic level against Arducam's wiring guide.
- The height of the Mid-360S's optical centre above its base, to place camera and LEDs just outside its view.
- Which clock dLidar stamps the LiDAR and IMU data with.
- Storage format and rate after the first recording.
