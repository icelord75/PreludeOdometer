# Changelog

## 1.0.2 — 2026-12-22

### Fixed
- Injector dead time (`InjDead`) could become 0 instead of 1000 µs, so fuel
  consumption was shown too high (1.5 times with 3 ms pulses). It happened on a
  blank FRAM, when updating from the oldest firmware, and when updating from the
  firmware without fuel consumption if the FRAM had zeros after the settings
  record. A stored 0 is replaced by 1000 once, on the first start of this version;
  reset the average consumption `F` if you were affected.
- Settings are written again if the FRAM did not answer during the save.

### Changed
- The settings record has a new format mark. Settings of older versions are
  converted on the first start; older versions cannot read the new record, so
  after a downgrade check the settings. Mileage, trips and motor hours are not affected.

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
