## ADDED Requirements

### Requirement: The Downloader tab
The window SHALL offer the tab type "Downloader" with a table of the columns Download, Process and Recording name, a destination folder under it, and the progress of the copying.

#### Scenario: Process ticked
- **WHEN** the user ticks Process for a scan
- **THEN** Download is ticked too and cannot be unticked until Process is

#### Scenario: Processing starts
- **WHEN** the downloads have ended and scans were ticked for processing
- **THEN** each of them has a Processing tab of its own, the first one running and the others waiting in the table's order

#### Scenario: A scan is being processed
- **WHEN** a download is asked for while a scan is processed
- **THEN** it waits, says so, and goes on when the processing is paused or over
