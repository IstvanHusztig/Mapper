# Design

## Context

dLidar keeps every scan in a folder of its own in `~/PointCloudDump`, with one LAZ and one IMU CSV, which is what a Processing
tab loads. Its agent answered dMapper's questions on 2026-12-26; what it said is marked here as from its code, measured on its
Pi, or expected (not tested). The rules both programs share are to be kept in dLidar's `docs/recordings-download.md`.

## Goals / Non-Goals

**Goals:** choosing scans and leaving the PC alone until they are processed; never processing a half copy; never disturbing a
recording.

**Non-Goals:** managing the scanner from the PC; more than one dLidar at a time.

## Decisions

### D1 SFTP with libssh2
SFTP over SSH is the access WinSCP uses and the one dLidar supports; no server is added there. dMapper has no code for it.

| Way | For | Against |
|---|---|---|
| libssh2 in `3rdparty/` (chosen) | BSD licence, C, small; uses Windows' encryption functions (WinCNG), so no OpenSSL | one more library to keep up to date |
| Windows' `sftp.exe` | nothing to add | made for a person typing: the password, progress and errors would have to be worked around |
| libssh, or libssh2 with OpenSSL | more algorithms | a second, large library |

**Not the release 1.11.1:** it has published security flaws (CVE-2026-55200, -55199, -7598 among them) fixed only in the
project's repository; there is no newer release. Taken is the repository's state of 2026-12-25 (commit 8e93749d), noted in
`3rdparty/libssh2/README_dMapper.md`, until a release has the fixes.

What it offers with WinCNG (read in its source): key exchange `ecdh-sha2-nistp256/384/521` and Diffie-Hellman group 14/16/18,
host keys `rsa-sha2-256/512` and `ecdsa-sha2-nistp256`, `aes128/192/256-ctr`, `hmac-sha2-256/512`. All are in the list dLidar's
Pi offers (Debian 12, OpenSSH 9.2, measured there). It has no ed25519 and no chacha20 with WinCNG, and the elliptic curves
have to be switched on (`ENABLE_ECDSA_WINCNG`, off by default). The next card may be Debian 13, whose list nobody has looked at
yet. So nothing is pinned, and a real connection is the first task, before anything is built on it.

### D2 Layers
`src/application`: the port `RemoteScanner` (list a folder, read a file from an offset) and the logic on it: which scans are
finished, whether a recording runs. `src/infrastructure`: the SFTP adapter, the network search, the password store, and
copying into the destination folder with continuing and checking (`scan_copier`), since it is mostly work on files. `src/presentation/gui`: `ScanDownloader` (state and thread, no ImGui) and the panel.
The logic is tested with a scanner in memory, without network.

### D3 Login
Host and user name are kept in the app settings; the password only in Windows' Credential Manager (`CredWriteW`), under the
user's Windows account. It is never written to a file, a log or a message. "Forget" removes it.
The stored password is used only for a dLidar whose host key is known here; without it the password has to be typed.
At the first connection dLidar's host key is stored. If it changes later, dMapper does not send the password; it says that this
is another dLidar or a newly written card, and goes on only when the user accepts the new key.

### D4 Finding dLidar
dLidar announces `_dlidar._tcp` with its station name, port 22, `v=1` and `path=PointCloudDump`. dMapper searches with Windows'
own functions (`DnsServiceBrowse`, no library) while a Downloader tab that is not connected is in front. A click on one
connects at once when Windows holds its password, else it fills in the host (the user, 2026-12-26; a key pair was not taken:
dMapper would have to write to dLidar). One that announces another `v` than 1 gets a message that dMapper has to be updated,
and a click on it does not connect. Typing a name or an IP address stays possible, since guest networks and some hotspots block such announcements. The
path from the network is used only as a folder under the login's home; without one it is `PointCloudDump`.
A dLidar is known by its host key, not by the announced name: two with the same station name are told apart that way.

### D5 Which scans can be ticked
From dLidar's code: a scan is finished when its folder holds `lidarNNNN.laz` and no `points_tempNNNN.bin`; `summaryNNNN.json` is
not required, `*.tmp` is ignored. Folders without a finished scan are shown grey, with the reason on hover. Files lying directly
in `PointCloudDump` (old builds) are not listed. Newest first.

**A recording that runs** shows by any file of an unfinished recording (no `lidarNNNN.laz`, or still a `points_tempNNNN.bin`)
growing between two listings 3 s apart; the points alone don't tell, since with the sensor's dome covered none is written
while the IMU file goes on growing (dLidar's correction, 2026-12-26). Copying
then waits and says so: a copy shares the card and the processor with the recording, and the effect was not measured. It
looks again every 10 s, also during a copy. A leftover that does not grow blocks nothing.

### D6 Copying
- Copied: `lidarNNNN.laz`, `imuNNNN.csv`, `timingNNNN.json` (150-173 MB per minute of Mid-360S scan in three measured scans;
  the whole folder 191-214).
- Into `<name>.part` in the destination; renamed to `<name>` when every size matches and the LAZ has its end (a power cut
  just after saving could leave a cut-off LAZ that looks finished). So a folder without `.part` is always whole.
- An interrupted copy goes on where it stopped, if the scan is still the same: `epoch_offset_ns` of the timing file and the
  sizes. The name does not count, since the phone can change it. A scan without that number starts again.
- A scan already in the destination is marked in the table and not copied again; ticked for processing, it is processed from
  there. Another scan of the same name gets a number behind its name; nothing is ever overwritten.
- Characters Windows does not allow in a folder name are replaced; the table shows dLidar's name.
- The free space is checked before the start.
- A scan that fails is named with its reason, and the others go on. A lost connection stops the copying; Start goes on with it.

### D7 While a scan is processed
Copying waits as the exports do, and goes on when the processing is paused or over: a window at its time limit gives another
result when the PC is busy, so the same scan could come out differently.

### D8 Processing afterwards
Only when all chosen downloads have ended (the user, 2026-12-26) every scan ticked for processing gets a Processing tab with
the default settings file, as "+" gives, and its Start is pressed, in the table's order. The queue that exists runs them one
after the other. A scan whose download failed gets no tab. Stop ends the copying and starts no processing. The Downloader tab
keeps its table and stays usable.

### D9 The table
Three columns, as the user set them. A line above it says whether dMapper is connected; under it are the destination, Start or
Stop, and the progress (scan, megabytes, speed, time left). Process ticked: Download is ticked and grey; Process unticked:
Download can be changed again and stays ticked.

## Risks

- **The library does not get on with dLidar's login** → task 1.1 comes first; if it fails, the user decides on another way.
- **Slower than WinSCP** → measured on the same scan in 1.2; the reading ahead is tuned if so.
- **The announcement comes late on dLidar's side** → typing the host name works without it.
- **The time to 8 January** → groups 1 to 3 work without the announcement; group 4 can follow by itself.
