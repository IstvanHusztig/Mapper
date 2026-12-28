# scan-download Specification

## Purpose
Defines how dMapper fetches finished scans from a dLidar scanner over the network and processes the chosen ones. It never changes anything on the scanner, keeps the password only in the system's password store, and leaves every copy either whole or marked as partial.

## Requirements

### Requirement: Scans are fetched from dLidar over the network
The system SHALL connect to a dLidar with host name or IP address, user name and password, list its scans and copy the chosen ones to a folder on the PC, and SHALL never write, rename or delete anything on dLidar.

#### Scenario: First connection
- **WHEN** the user enters host, user name and password and connects
- **THEN** the scans are listed, and the next time the three need not be entered again

#### Scenario: Another host key
- **WHEN** a known dLidar answers with another host key than before
- **THEN** the password is not sent until the user has accepted the new key

### Requirement: The password is kept only in the system's password store
The system SHALL keep the password only in Windows' password store and SHALL NOT write it to a settings file, a log or a message.

#### Scenario: Forgetting it
- **WHEN** the user chooses "Forget"
- **THEN** the stored password is removed

### Requirement: A dLidar that announces itself can be picked
The system SHALL list the dLidars that announce themselves on the network, and SHALL accept a typed host name or address as well.

#### Scenario: A dLidar with a stored password is clicked
- **WHEN** the user clicks a dLidar found whose password is stored
- **THEN** dMapper connects and lists its scans without asking for anything

#### Scenario: A newer dLidar
- **WHEN** a dLidar announces a version of the download rules that dMapper does not know
- **THEN** a message says that dMapper has to be updated, and a click on it does not connect

#### Scenario: Nothing announces itself
- **WHEN** no dLidar is found on the network
- **THEN** the list is empty and connecting by a typed name or address works

### Requirement: Only finished scans are copied
The system SHALL offer only finished scans, and SHALL wait with copying while dLidar records or saves a scan.

#### Scenario: A recording starts during a copy
- **WHEN** dLidar begins to record while a scan is copied
- **THEN** the copying waits, says why, and goes on after the recording is saved

#### Scenario: An interrupted scan on dLidar
- **WHEN** a scan was interrupted and dLidar has not finished it yet
- **THEN** it cannot be ticked and the reason is shown

### Requirement: A copy is whole or marked as partial
The system SHALL give a copied scan its final folder name only when all its files are complete, SHALL continue an interrupted copy, and SHALL NOT overwrite a folder that exists. A continued copy SHALL read the last 64 MB again and write over them in place, so that the file never gets shorter; within one running dMapper it SHALL instead go on exactly where the connection was lost, counting as written only what is forced to the disk: an interrupted copy SHALL be forced to the disk, and if that fails the last 64 MB SHALL be read again. Each file SHALL be forced to the disk every 32 MB and at its end.

#### Scenario: The connection is lost
- **WHEN** the Wi-Fi drops during a copy and the user starts it again
- **THEN** the copy goes on where it stopped and the result equals dLidar's files

#### Scenario: The connection keeps dropping
- **WHEN** a copy is interrupted again and again, each time before 64 MB more have arrived
- **THEN** the file on the PC never gets shorter and the copy arrives

#### Scenario: A power cut during a copy
- **WHEN** the power is cut during a copy, dMapper is started again and the user starts the copy
- **THEN** the last 64 MB of what was copied are read again and the result equals dLidar's files

#### Scenario: A cut-off point cloud
- **WHEN** the sizes match but the LAZ file does not open to its end
- **THEN** the scan is named as damaged and not processed, the point cloud is deleted on the PC, and the next start copies it again

### Requirement: The PC stays awake
The window SHALL keep the PC from going to sleep by itself while a scan is copied or processed or waits for its turn, and SHALL NOT do so while the run is paused and nothing is copied.

#### Scenario: The user leaves the PC alone
- **WHEN** scans are copied or processed and nobody touches the PC, with its lid open and power connected
- **THEN** it does not go to sleep by itself, and its screen may turn off

### Requirement: Chosen scans are processed after the downloads
The system SHALL process the scans ticked for it once all chosen downloads have ended, one after the other in the table's order.

#### Scenario: One download fails
- **WHEN** one of three scans to be processed cannot be downloaded
- **THEN** it is named with its reason and the other two are processed

#### Scenario: Stopped by the user
- **WHEN** the user stops the downloads
- **THEN** no processing starts
