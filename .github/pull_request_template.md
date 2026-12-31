## Summary
<!-- Describe what this PR changes and why. -->

## Checklist
- [ ] Built cleanly with `build_server.bat` (`/MD` Universal CRT)
- [ ] `volvo_diag_server.exe --selftest` prints `ALL_SELFTESTS_PASSED`
- [ ] UI changes pass `node --check` and keep `EN` / `TR` localization clean (`L(tr, en)` / `i18n`)
- [ ] Unverified ECU variants remain locked under `READ_ONLY_SESSION_LOCK`
- [ ] No binaries (`.exe`, `.zip`, `.bin`), personal `VIN`s, `CEM PIN`s, or proprietary dumps included
- [ ] GNU GPL-3.0 Section 7(b) attribution preserved
