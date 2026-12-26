# Tasks

## 1. The connection
- [x] 1.1 libssh2 in `3rdparty/` (WinCNG, elliptic curves on; its published security notices checked), and a real connection
  to the user's dLidar: login, list, read (D1). It fails: stop and ask the user
- [x] 1.2 The speed on one scan beside WinSCP's (2026-12-26: 300 MB in at most 13 s, at least 23 MB/s; WinSCP about 20)
- [x] 1.3 The SFTP adapter behind the port `RemoteScanner`; host key and password store (D2, D3)

## 2. Which scans, and copying them
- [x] 2.1 Finished, interrupted and running recordings, tested with a scanner in memory (D5)
- [x] 2.2 Copying into `.part`, continuing, checking, safe folder names, nothing overwritten (D6)
- [x] 2.3 Waiting while dLidar records and while a scan is processed (D5, D7)

## 3. The window
- [x] 3.1 The tab type Downloader: login, table, destination, progress (D9)
- [x] 3.2 The Processing tabs after the downloads (D8)
- [x] 3.3 Clicked through in the real window before it is handed over

## 4. Picking a dLidar from a list
- [x] 4.1 The network search and the list (D4), tested against an announcement of the agreed form
- [x] 4.2 With the real dLidar, once it announces itself (built there, on the user's go)
- [x] 4.3 A click on a found dLidar connects with the stored password; the message to update dMapper for a newer one (D4)

## 5. Check
- [x] 5.1 Structure review (its four faults fixed), C++ tests, step checks
- [ ] 5.2 The user's look with their own dLidar: download, download with processing and the one-click connect worked
  (2026-12-26); a dropped Wi-Fi was tried only in the tests
- [x] 5.3 The user's decision, merge to master (2026-12-27)
- [x] 5.4 Roadmap, guide page and CLAUDE.md (sonetd)
