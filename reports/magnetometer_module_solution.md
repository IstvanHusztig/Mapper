# Magnetometer module for dLidar / dMapper: solution to analyse

Outcome of the discussion of 2026-12-08 (follows `reports/distox_discussion_brief.md`).
Lines marked *(estimate)* are reasoning, not measurements; the tests in section 6 confirm or reject them.

## 1. Decision

- Build a **separate magnetometer module** and mount it **in the bottom of the handgrip** of the rig.
- It gives dMapper one thing: an **absolute heading (yaw) that does not drift**, logged continuously with the scan.
- Phone GPS: only to georeference the entrance. Phone compass: dropped.
- A DistoX-type laser device (DistoXBLE kit, DiscoX, self-built SAP6) is a **later, separate step** for distance
  shots on blind stretches. It is not part of this solution.

## 2. Rig layout (from the user's 3D model)

- Front: LiDAR (Livox Mid-360S or Unitree L2) in a cage.
- Middle top: housing (the Pi 5 is assumed to be in it – to confirm), with the handgrip below it.
- Rear: a rail carrying the DeWalt 12 V battery pack. A curved part hangs below the rear of the rail (purpose and
  material to confirm).
- **Magnetometer module: at the bottom of the handgrip.** It is roughly as far from the battery as from the LiDAR,
  and below everything else.
- The rig has steel screws. Fixed steel is a constant distortion and is removed by calibration. Only the screws
  closest to the module matter: replace them with brass, aluminium or nylon where possible (stainless A2/A4 can be
  slightly magnetic).

## 3. Hardware of the module

| Part | Choice | Why |
|---|---|---|
| Magnetometer | PNI RM3100 (first choice) or Memsic MMC5983MA (cheaper test) | Low noise; RM3100 is used in the SAP6 and BRIC5 cave survey tools; MMC5983MA has set/reset offset removal. Not BNO055/BNO085: their automatic background calibration makes the heading jump. |
| Microcontroller | Raspberry Pi Pico 2 W or Pico W | Bluetooth LE to the Pi 5; no cable along the rig. |
| Power | Small LiPo **pouch** cell | Own battery: no high-current wires near the sensor. Pouch cells are wrapped in aluminium foil, not steel, unlike cylindrical cells. |
| Housing | 3D printed, rigid, shock resistant; brass or nylon screws | The bottom of the grip touches the ground and hits rock; the sensor board must not be able to move inside, or the calibration moves with it. |

No magnetic shielding: iron-powder filaments have a relative permeability of only about 2-8 and do not shield;
mu-metal adds its own distortion and changes after knocks.

Rules for the rest of the rig:
- The battery cable (DeWalt → Pi box) runs along the top rail, **twisted** (plus and minus together), and never down
  the grip.
- The Pi stays in a plastic or aluminium housing; no steel housing.
- No watch, rings or magnetic glove parts on the hand holding the grip (moving iron cannot be calibrated away).

## 4. Data interface (dLidar side: separate project; this is the contract dMapper reads)

The Pico streams raw samples at **50-100 Hz** over BLE to the Pi; the Pi writes them next to the scan of the
session.

Per sample:
| Field | Unit | Note |
|---|---|---|
| `seq` | – | Sample counter from the Pico, to detect lost samples. |
| `t_pico_us` | µs | Pico clock at the time of the reading. |
| `t_pi_ns` | ns | Pi clock when the sample was received (same clock as the scan); for the coarse time sync. |
| `mx, my, mz` | µT (or raw counts + gain) | **Raw**, uncalibrated, in the sensor's frame. |
| `temp` | °C | If the sensor gives it; offsets drift with temperature. |

Per session: sensor model and gain/cycle-count setting, sample rate, module firmware version, battery-pack id
(packs may differ magnetically), and optionally the date and approximate location (for the reference field and
the declination).

Do **not** compute heading on the Pico or the Pi: dMapper needs the raw vectors to calibrate afterwards.

## 5. Processing in dMapper

### 5.1 Time alignment
- Coarse: map `t_pico_us` to the Pi clock with a linear fit (offset + drift) over `(t_pico_us, t_pi_ns)` pairs,
  using the lower envelope of the receive delays.
- Fine: in the world frame the Earth's field is constant. For a candidate offset `dt`, compute
  `m_world(t) = R_imu_world(t) · R_ext · m_cal(t + dt)` from the odometry's orientation and pick the `dt` that
  minimises the spread of `m_world`. The rotations while walking give a sharp minimum *(estimate: a few ms)*.

### 5.2 Calibration (from the recording itself)
- Start/end routine of the session: rotate the rig slowly through many orientations for about 30-60 s, away from
  iron. This fits the "short start/end routine" constraint of the field procedure.
- **Hard and soft iron:** ellipsoid fit on the raw vectors of that segment → offset `b` and 3×3 matrix `A`, with
  `m_cal = A · (m_raw − b)`.
- **Mounting rotation `R_ext`** (magnetometer frame → IMU frame) and the field's **dip angle**: solved jointly with
  5.1 from the condition that `m_world` is constant. `R_ext` is fixed for a given rig; store it and only check it per
  session.
- Check after a battery-pack swap: if `b` changes noticeably, keep one calibration per pack (hence the pack id).

### 5.3 Quality gating
- For each sample, compare `|m_cal|` and the dip angle with the reference from the calibration segment (or the
  WMM/IGRF value for the place).
- Mark as anomaly and drop or down-weight samples beyond a threshold (iron-rich rock, ladders, bolts, steel cables,
  rebar in show caves). Start with about ±2 % in magnitude and ±1° in dip *(estimate; tune on data)*.

### 5.4 Heading factor
- Tilt compensation uses the gravity direction from the odometry/IMU, not from the magnetometer.
- Per keyframe or window: yaw measurement `ψ_mag` (averaged over the window, gated samples only) as a **unary yaw
  factor** in the pose graph, with σ from the tests (start at about 0.5-1°) and a robust loss (Huber or Cauchy).
  Keep it a **weak prior**: a few bad readings must not bend the map.
- The constant offset between magnetic north and the map's yaw is one unknown per session (or fixed by
  georeferencing; see 5.5).

### 5.5 Uses, in expected order of benefit
1. **Yaw drift on long one-way passages:** the heading factor bounds the accumulated yaw error.
2. **Blind stretches:** where scan matching fails and only the gyro holds yaw, the magnetometer keeps yaw anchored
   during the passage fit; the fit then only has to solve the travel along the passage.
3. **Gyro bias:** in still periods, the difference between gyro-integrated yaw and magnetometer yaw estimates the
   gyro's yaw bias.
4. **Loop closure:** consistent heading as a filter for loop candidates; reject loops whose implied yaw
   correction disagrees with the magnetometer.
5. **2027 merge of sessions and teams:** all sessions share magnetic north, so the alignment search is translation
   plus a small rotation correction. Other teams' Therion azimuths are also magnetic.
6. **Georeferencing:** GPS fix at the entrance for the position, magnetometer for north (with declination from
   WMM and grid convergence for the map projection).
7. **Diagnostics:** a sudden disagreement between odometry yaw and magnetometer yaw marks a window that probably
   went wrong.

Not helped: roll and pitch (gravity already does that), travel along a passage (needs a distance measurement).

## 6. Tests

| # | Test | How | Pass criterion |
|---|---|---|---|
| T1 | Distance and load | Module fixed, pointing one way. DeWalt pack with its cable at 10/20/30/50 cm; at each distance switch the scanner on and off and log the field. Then the same on the real rig. | Change in the field with load < about **0.05 µT** (≈ 0.15° of heading) at the grip position. |
| T2 | Calibration repeatability | Calibration routine (5.2) outdoors, away from iron, 3 times, and once after a battery-pack swap. | Offsets and resulting heading agree within a few tenths of a degree. |
| T3 | Static stability | Rig still for 10-15 min, scanner running. | Heading drift and noise well below 0.5°. |
| T4 | Walk test | One long one-way walk (≥ 300 m), in a cave or forest. Compare heading changes from the magnetometer with dMapper's yaw. | Gives dMapper's yaw drift per 100 m against the magnetometer's error: decides whether the heading factor (5.4) is worth building. |

Reference numbers *(general values, check for the area)*: the horizontal part of the Earth's field in Germany is
about 20 µT, and the dip is about 65°. A sideways disturbance of 0.35 µT turns the heading by about 1°. Because of
the steep dip, a tilt error becomes roughly twice that error in heading, so the gravity direction and `R_ext` matter
as much as the magnetometer. A single wire carrying 2 A gives about 4 µT at 10 cm (B = µ0·I / 2πr); twisting the
wire pair cancels most of it.

## 7. Analysis tasks for dMapper's agent

1. Define the reader for the log format in section 4 (and agree it with the dLidar side).
2. Implement time alignment (5.1) and calibration (5.2) as an offline tool first; report `dt`, `b`, `A`, `R_ext`,
   dip and the residual spread of `m_world`.
3. Run the T4 comparison: odometry yaw against calibrated magnetometer yaw over the whole walk.
4. Only if T4 shows a benefit: add the heading factor (5.4) to the loop closure and measure the change in loop
   closure error and map consistency.
5. Then evaluate the uses 5.5 (3)-(7).

## 8. Open questions

- Distances on the rig: bottom of the grip → battery, → LiDAR, → bottom of the housing above the grip.
- What is in the housing (the Pi 5?), and what is the curved part below the rear rail (metal? electrical?).
- Material of the frame.
- Does the LiDAR (Mid-360S / L2) produce a varying magnetic field at the grip (motor)? T1 with the LiDAR on and
  off answers it.
- RM3100 or MMC5983MA for the first module.
