# Security Policy

## Supported Versions

| Version | Supported |
| :--- | :---: |
| `v2.30.x` (latest release) | :white_check_mark: |
| `< v2.30.00` | :x: |

## Reporting a Vulnerability or ECU Safety Issue

Please do **not** open a public GitHub Issue for security vulnerabilities or potential vehicle/ECU bricking bugs.

Report them privately via either:
- **GitHub Security Advisories:** [Report a vulnerability](https://github.com/AyemKaan/volvo-passthru-cem/security/advisories/new)
- **Email:** `kaanyildirim6000@gmail.com`

Include the version, reproduction steps, affected ECU/adapter (if applicable), and **sanitized** logs only — never send real `VIN`s, `CEM PIN`s, or private vehicle dumps.

## Security Scope

- Localhost HTTP server (`127.0.0.1:8090` binding, CSRF `X-Volvo-Token`, `Host`/`Origin` validation, JSON parsing)
- J2534 DLL path validation (`IsSafeLocalJ2534DllPath`) and `backups/` path traversal protection
- ECU anti-brick guards (`READ_ONLY_SESSION_LOCK`, `SblHwProfile.allowWrite`, `FSEC=0xFE`, `2 KB PBL` protection, `EDC16C34` zone locks, battery voltage & `RPM == 0` checks)
- Binary provenance & code signing — see [CODE_SIGNING_POLICY.md](CODE_SIGNING_POLICY.md)
