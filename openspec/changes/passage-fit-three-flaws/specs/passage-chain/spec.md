## ADDED Requirements

### Requirement: The reference fit reads the IMU and the stations as dMapper does

The Python revisit fit SHALL apply the gyro scale of the settings it is given to the raw gyro samples before its gyro
terms, as dMapper's load does, and SHALL say in its log which scale it applied. The stations step SHALL write its
placement and the witness its displacement and sigma with full digits (round-trip exact), and the fit SHALL read
them so. The gyro term's bias columns SHALL be the exact derivative (as the stage's requirement states).

#### Scenario: A settings file with a gyro scale
- **WHEN** the chain runs with settings whose `gyro_scale_z` is 1.004
- **THEN** the fit's gyro samples about z are the raw ones times 1.004, and its log names the scale

#### Scenario: Full digits
- **WHEN** a station's time is 31.22804 s
- **THEN** the stations file holds 31.22804 (or more digits) and the fit reads that value
