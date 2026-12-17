# Changelog

## 1.0.1 — 2026-12-17

### Fixed
- Motor hours were counted at half the real rate: the tachometer signal of the
  4-cylinder engine gives 2 pulses per crankshaft revolution, not 4
  (`RPM_PPR` 4 → 2). Hours counted before this version stay as they are;
  reset the `M` counter after flashing if you want it to start clean.

### Changed
- Firmware version is set in `platformio.ini` (`FW_VERSION`) and printed to Serial at start-up.

## 1.0.0

State at commit `9dd9939` (before versioning): mileage, trips A/B, motor hours,
outside temperature, instant and average fuel consumption from the injector signal.
