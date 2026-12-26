# libssh2 as dMapper uses it

Source: https://github.com/libssh2/libssh2, commit `8e93749dc25ebf3db627500078f1c735ac991b56` (2026-12-25), unchanged: `src/`
(without the build files and the OS/400 part), `include/` and `COPYING` (BSD-3-Clause).

Why not the release 1.11.1 (2024-10-16): it has published security flaws (among them CVE-2026-55200, CVE-2026-55199,
CVE-2026-7598) whose fixes are only in the repository; no newer release exists on 2026-12-26. When one does, take it.

Built by dMapper's own `CMakeLists.txt` (target `ssh2`) with Windows' encryption functions (`LIBSSH2_WINCNG`,
`LIBSSH2_ECDSA_WINCNG`), so no OpenSSL. Used only by `src/infrastructure/sftp_scanner.cpp`.
