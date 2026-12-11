# Spec Delta

## ADDED Requirements

### Requirement: App settings are kept apart from run settings
The GUI SHALL keep its own settings (theme, colour mode, trajectory colouring, point size, edge shading, what the view
shows, the open panels and the log's height, the analysis options) in a file of their own in the user's
application-data folder. It SHALL read the file at start-up and save it when a setting changes. A missing, unreadable or
partly wrong file SHALL leave the default of each setting it doesn't give, with a log message, and SHALL NOT stop the
GUI. Loading a parameter file SHALL NOT change an app setting, and the settings editor SHALL NOT list one.

#### Scenario: The view is remembered
- **WHEN** the user sets the light theme and a point size of 4 pixels, closes dMapper and opens it again
- **THEN** the theme is light and the point size 4 pixels

#### Scenario: A damaged file
- **WHEN** `app_settings.toml` can't be read
- **THEN** the GUI opens with its defaults and the log says why

### Requirement: Analysis runs only when switched on
The GUI SHALL offer the per-term table and the other window diagnostics as analysis options, all off by default, and a
GUI run SHALL compute one only when it was on at the run's start. Diagnostics of the loaded parameter file SHALL NOT
switch anything on in the GUI; when the file switches one on, the log SHALL say that the GUI ignores it. An analysis
option SHALL NOT change the trajectory or the point clouds. The options SHALL NOT be changeable while a run is going. With
the per-term table on, the saved result SHALL also hold `window_terms.csv` and `window_features.csv`.

#### Scenario: Off by default
- **WHEN** a recording is processed in the GUI with no analysis option on
- **THEN** no per-term table is computed and the result folder holds neither CSV file

#### Scenario: The per-term table switched on
- **WHEN** the user switches the per-term table on and processes a recording
- **THEN** the result folder also holds the two CSV files, and the trajectory and point clouds are the same as without

#### Scenario: A parameter file that asks for diagnostics
- **WHEN** the loaded file has `log_window_terms = true` and the option is off in the GUI
- **THEN** the run computes no table and the log says that the file's setting was ignored
