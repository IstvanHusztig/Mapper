# Download scans from dLidar and process them

## Why

Scans are copied from dLidar to the PC with WinSCP today, then each is loaded in dMapper by hand. The user wants dMapper to
fetch them itself over the Wi-Fi and, where wanted, process them straight away (the user, 2026-12-26). It should be tested
before the release of 27.1a on 8 January 2027 and the presentation on 9 January.

## What changes

- **"Downloader"** is a third type of tab in the dropdown.
- **Connecting:** host name (or IP address), user name and password are entered the first time and remembered, the password
  in Windows' own password store. A dLidar that announces itself on the network can be picked from a list instead of typed
  (the user, 2026-12-26).
- **The table:** Download | Process | Recording name. Ticking Process ticks Download too and locks it.
- **Destination:** a text box under the table for the folder the scans are copied to, with a button that picks one.
- **Processing:** once all chosen downloads are done, every scan ticked for it gets a Processing tab of its own; they run
  one after the other in the table's order, with the default settings file.
- Copied are the point cloud, the IMU file and the timing file; the diagnostic files stay on dLidar.
- dMapper only reads on dLidar: it never writes, renames or deletes there.

Not in this change: deleting or renaming scans on dLidar (done from the phone); choosing the settings per scan in the table;
the batch box (roadmap U7); login with a key; starting or stopping recordings from the PC.

## Capabilities

### New Capabilities
- `scan-download`: finding and reaching a dLidar, which of its scans can be fetched, how they are copied, and what follows.

### Modified Capabilities
- `gui-workflow`: the Downloader tab.

## Impact

- New library in `3rdparty/`: libssh2 (BSD licence), built with Windows' own encryption functions; no other new library.
- New: a port for a remote scanner and the download logic in `src/application`, the SFTP access, the network search and the
  password store in `src/infrastructure`, the tab in `src/presentation/gui`.
- Used: the tabs, the queue of the Processing tabs, the app settings.
- On dLidar's side: it announces itself as `_dlidar._tcp` (built there, on the user's go in that project). Until then the
  list stays empty and the host name is typed; everything else works with dLidar 27.1a as it is.
- No processing result changes: nothing of the odometry, the loop closure or the saving is touched.
