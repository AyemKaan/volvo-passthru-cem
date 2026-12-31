# Contributing to Volvo PassThru CEM

Thank you for helping improve **Volvo PassThru CEM**! Every contribution must follow the repository's **GNU GPL-3.0** license (including **Section 7(b)** attribution retaining `Ayem Kaan Yildirim`, `https://kaanyildirim.com/`, and `https://github.com/AyemKaan/volvo-passthru-cem`).

## Building & Testing Locally

1. Install **Visual Studio 2022 Build Tools** with the Desktop C++ `x86` workload.
2. Build with `/MD` (Universal CRT):
   ```bat
   build_server.bat
   ```
3. Run offline self-tests (required before submitting a PR):
   ```bat
   volvo_diag_server.exe --selftest
   ```
   Ensure the final line prints **`ALL_SELFTESTS_PASSED`**.
4. If you edited `index.html`, verify JavaScript syntax (`node --check` on the extracted `<script>` block) and confirm **zero Turkish leaks in `EN` mode** using `L(tr, en)` or `i18n`.

## Safety & Privacy Rules

- **Read-Only First:** Any newly discovered ECU variant (such as `MY2011–2012 PJB 0x4F`) must stay locked under `READ_ONLY_SESSION_LOCK` until independently bench-verified.
- **No Personal Vehicle Data or Binaries:** Never commit `.exe`, `.obj`, `.res`, `.zip`, `.bin`, `.eep`, `.fls`, `backups/`, real `VIN`s, or `CEM PIN` codes.
- **No Proprietary OEM Dumps:** Do not submit copyrighted firmware dumps or third-party proprietary documentation.

## Reporting Results

- Use the **Bug Report** issue form for crashes, driver issues, or UI regressions.
- Use the **Vehicle / J2534 Compatibility** issue form to share read-only test logs from different Volvo models or J2534 interfaces.
