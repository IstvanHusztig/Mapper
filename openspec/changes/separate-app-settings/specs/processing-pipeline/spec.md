# Spec Delta

## ADDED Requirements

### Requirement: Run settings and app settings are kept apart
A setting that can change a result's trajectory, point clouds or processing results SHALL be a run setting, read only from
the built-in defaults, a parameter file or the GUI's settings editor. An app setting SHALL NOT change any of them. The
command line SHALL NOT read the app settings, and SHALL take its diagnostics from the parameter file's
`[lidar_odometry_debug_info]` section. The parameters file saved with a result SHALL record the diagnostics the run
actually used.

#### Scenario: The command line ignores the app settings
- **WHEN** the per-term table is switched on in the GUI's app settings and a command-line run's parameter file leaves it off
- **THEN** the command-line run computes no table

#### Scenario: A result records what ran
- **WHEN** a GUI run had the per-term table on although its parameter file leaves it off
- **THEN** the result's parameters file says `log_window_terms = true`
