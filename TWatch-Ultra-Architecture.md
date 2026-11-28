# T-Watch Ultra Firmware Architecture

## Purpose

Build a smartwatch first, with Wardrive Go-compatible wardriving and RF spectrum analysis available as optional applications. The watch must remain useful, responsive, and power-conscious when those applications are not running.

This document describes module boundaries and design constraints, not an implementation checklist or a claim of completed hardware support. The firmware should be a separate project; placing this document in the Piglet repository does not make Piglet its firmware base.

## Development Implementation Status

The independent project is at `../twatch-ultra-field`. It now has an integrated watch firmware entry point, watch face/launcher/timepieces/settings, RTC/GPS synchronization policy and board binding, source selection, internal passive Wi-Fi/BLE drivers, a Piglet BLE client, bounded observation browsing, channel counts, a local accepted-fix track, heuristic identification, SD session journaling/CSV logging, and the LoRa survey/history/waterfall pipeline.

Native/LVGL tests run with address/undefined-behavior sanitizers. Board-targeted compile artifacts, dependency/source hashes and exact compiler arguments are retained under `build-board/`; `build-board/latest.json` points to the latest candidate, not necessarily the deployed image. The earlier prototype was flashed to the connected 16 MB ESP32-S3 after a protected full-flash backup. Its four written segments passed hash verification, and the expected startup marker appeared without reported errors during a 30-second serial check. That verifies programming and basic startup of the prototype only, not the corrective candidate or physical display/touch, radio, GPS, storage, charging, or battery acceptance. Backup and flash records are under `build-flash/`.

Charging is intentionally disabled pending electrical acceptance. The board adapter bypasses vendor automatic flash formatting, gauge initialization and charging defaults. The default image leaves the LoRa survey disabled until the fitted SX1262 regional module/antenna is explicitly confirmed through the build configuration. SX1280 is not implemented in this board binding.

Power management currently dims and turns off the display; MCU light/deep sleep, wrist raise, measured battery life and alarm wake behavior remain release gates. The watch must not be described as daily-wear-ready from compile results.

The corrective coordinator now connects Date & Time, Services, home Wi-Fi and Runs screens to their actual controllers and workers. Date & Time supports manual local/UTC entry, timezone/DST validation, checked RTC/system-clock updates and a separate 24/48-hour manual hold. Services provides masked WiGLE, Wardrift and WDGWars credentials, explicit RAM-only use or a passphrase-unlocked authenticated-encrypted vault. Saving credentials never uploads.

Runs selects closed candidates, performs a credential-free archive/privacy precheck without networking, and requires destination selection plus explicit upload confirmation. The worker supplies SDK certificate trust, DNS, configured STA access and exclusive SD/radio ownership. Results and receipts are per provider; cancellation after transmission retains an unknown-delivery warning. Correlated request identifiers handle cancellation before the first busy publication. Temporary exports are removed only when owned by the current operation, after readers close; original logs and receipts are not deleted. CSV import/recovery engines exist; complete on-watch file management is still pending.

Both final 915-MHz profiles compile with private partition validation. The real ADC/FFT SDR candidate is `../twatch-ultra-field/build-board/export-o5adld_i`, using 2,812,069 of 3,145,728 application bytes and 132,124 bytes of static RAM. Its 127 source fingerprints and seven generated artifacts were verified. All 43 native/LVGL suites pass with address/undefined-behavior sanitizers. Eighteen dummy-only screen renders are reproducible with the `corrective_preview` target. These are software/build checks, not physical watch or authenticated service acceptance.

The corrective candidate was flashed on 2026-11-24 with the private partition table and application only. Independent digest verification passed for both updated segments and the unchanged bootloader/OTA data. The original full backup and a protected pre-update system/application snapshot are retained. NVS, FAT and the alternate application slot were not erased or rewritten by the flasher. The private table preserves NVS/OTA/app/FAT offsets but removes the final coredump partition; startup reported the private-layout guard satisfied. An app-only update or padded full-flash merged image is not a substitute for this deployment procedure.

A 45-second serial startup check reported application, vault, SD and upload tasks ready, without observed panic/watchdog/reset-loop faults. This is not physical display/touch or functional RF/API acceptance. Startup internal heap was only **34,520 bytes free, largest block 15,860 bytes**, below the SDR pre-start guards of 65,536 free/16,384 contiguous bytes. Dynamic memory use therefore remains a concrete blocker to claiming operational SDR, despite the successful link and PSRAM serialization-buffer change. No capture or authenticated upload was attempted. The SDK's expected missing-coredump-partition messages are distinct from a runtime failure.

Biscuit, USB ALFA capture, RTL-SDR, geographic basemap tiles, full upstream classifier/payload parity, and OTA/release hardening are not complete. The current track view is a bounded local lat/lon plot without a basemap. ESP-SDR now has a compatible compiled snapshot backend, but actual capture, transitions, dynamic memory margins, responsiveness and RF behavior remain hardware acceptance gates. This is not yet full Wardrive Go parity.

### Portable Feature Acceptance

- **Watch face/timepieces:** integrated and native-tested; physical touch, alarm, wake and power acceptance remains pending.
- **Manual time:** UI, conversion, checked commits, migration and source/hold policy tested; RTC persistence across real restarts remains pending.
- **API/network settings:** masked editors, encrypted-vault/session behavior, sparse group saves and secret clearing tested; on-watch KDF latency and storage behavior remain pending.
- **WiGLE/Wardrift/WDGWars uploads:** real worker integration compiles; fake-service tests cover request/auth separation, acceptance, duplicates, rejection, cancellation, receipts and cleanup. Authenticated live acceptance is untested; keys must be entered on the watch and upload explicitly confirmed.
- **LoRa survey:** confirmed 915-MHz profile compiles; instantaneous RSSI is separate from SDR and still needs RF acceptance. CAD/hold/advanced controls remain incomplete.
- **ESP-SDR waterfall:** actual ADC/FFT code, logarithmic history, source/channel controls and exclusive-radio transitions compile and have native contract coverage; the image boots, but measured startup internal RAM is below the SDR safety thresholds and no hardware capture has been performed.
- **External sources/full mobile parity:** supported native interfaces are distinct from unimplemented Biscuit/ALFA/RTL drivers, basemap, full payload classifiers, file management and release power/OTA features.

## Product Priorities

1. Reliable timekeeping, readable watch faces, alarms, timers, and predictable wake/sleep behavior.
2. A fluid touch interface with immediate access to the watch face.
3. Optional wardriving using internal radios and compatible external scanners.
4. Optional spectrum analysis and logarithmically compressed waterfall history.

Boot and wake should present the watch face. Wardriving and SDR acquisition must not start automatically by default. Returning home must always be possible without navigating through tool screens. An alarm or critical battery warning takes precedence over an analysis application.

## Hardware Baseline

- ESP32-S3 with 16 MB flash and 8 MB PSRAM.
- 410 × 502 CO5300 QSPI AMOLED and CST9217 capacitive touch.
- RTC, GNSS, microSD, AXP2101 power management, motion sensor, haptics, microphone, and speaker.
- Internal 2.4 GHz Wi-Fi and Bluetooth LE; no native 5/6 GHz Wi-Fi, Bluetooth Classic, or cellular modem.
- Onboard radio variant must be confirmed on the actual watch. LoRa hardware is not a general-purpose SDR.
- USB-C connects to the ESP32-S3. USB host operation is Full-Speed, nominally 12 Mbit/s, not High-Speed.
- The vendor states that the watch cannot supply power to external USB devices.

Externally powered USB devices are within scope. A validated powered OTG/hub arrangement must provide the correct data topology and power routing. A passive splitter is not assumed to support multiple data devices, and simultaneous watch charging must be verified rather than inferred.

## Architectural Layers

The dependency direction is:

**Watch face and applications → shared services → hardware abstraction → board drivers**

Applications do not directly manipulate shared radio, power, filesystem, or display hardware.

### 1. Board Support and Hardware Abstraction

Own display and touch initialization, RTC access, buttons, motion interrupts, battery measurement, charging status, peripheral power rails, GNSS transport, SD access, audio, haptics, and USB role control.

Use vendor-supported initialization as the starting point. Serialize access to shared buses, particularly the SD/LoRa SPI bus. Present capabilities through interfaces so applications do not depend on pin maps or a specific radio revision.

### 2. Watch Core

The Watch Core is the primary product layer and remains logically independent of the tool applications.

- **Time service:** GPS/GNSS-synchronized UTC wall clock with RTC holdover, monotonic elapsed time, and timezone/DST configuration.
- **Watch face:** time, date, battery, charging state, and small indicators for alarms or background collection.
- **Timepieces:** alarms, snooze, countdown timers, stopwatch, and calendar.
- **Wake policy:** buttons, touch, and configurable wrist-raise; prevent accidental touches while asleep.
- **Power policy:** screen dim/off, peripheral shutdown, and selection of sleep depth.
- **Alert service:** prioritized visual, haptic, and optional audible notifications.

Elapsed timers use monotonic time so clock synchronization does not alter their duration. Alarm scheduling must account for sleep, wake sources, timezone changes, and clock corrections.

Tool applications may be suspended to preserve watch operation. They must not block alarm delivery or own the home/back navigation path.

### GPS Time Synchronization

The onboard GNSS receiver is the primary automatic time source. GPS synchronization is a Watch Core service and does not require opening the GPS app or enabling wardriving.

- **Immediate startup:** read the RTC and display time without waiting for satellites. Detect invalid RTC contents and show an unset-time state rather than inventing a date.
- **Validated UTC:** accept fresh receiver-reported UTC date/time only when its time-validity indicators are satisfied. A valid position fix is not required if the receiver independently reports valid UTC. Do not mistake raw GPS system time for UTC or apply a fixed leap-second offset.
- **Clock update:** synchronize the system wall clock and write UTC to the RTC after an accepted update. Record the source, last successful synchronization, and correction magnitude.
- **Battery-aware acquisition:** use a configurable 24–48-hour interval between routine GPS time synchronizations, measured from the last successful synchronization. Attempt an earlier bounded synchronization only when time is unset or the user requests Sync now. When a routine synchronization is due, reuse GNSS data if another app already has the receiver powered. After success or timeout, release the time service's GNSS power request; turn the receiver off only when no other service needs it.
- **Indoor behavior:** retain RTC time when reception is unavailable and back off retries. Never block the watch face, alarms, or navigation while acquiring time. Suppress scheduled acquisition at critical battery levels.
- **Local time:** store system/RTC time in UTC and apply the configured timezone and DST rules for display and local alarms. GPS time alone does not supply a civil timezone; automatic timezone selection from position would require a separate geographic timezone database or service.
- **User controls:** provide Sync now, last-sync status, and manual time/timezone settings. Network time may be an optional fallback, but GPS synchronization must work without a phone or Internet connection.

Publish clock-correction events so alarm scheduling can avoid duplicate or missed triggers according to an explicit policy. Keep stopwatch duration, countdown duration, and waterfall sample age on monotonic time. Session records retain monotonic acquisition timestamps and their UTC mapping so a synchronization correction does not reorder observations.

## UI and Application Shell

Use LVGL with a single UI-owning task. Start with the vendor's display/touch integration, then validate the graphics and acquisition workloads together.

### Navigation

- **Home:** watch face and glanceable watch status.
- **Launcher:** deliberate entry into Wardrive, Spectrum, Sessions, GPS, and Settings.
- **Quick settings:** brightness, sound/haptics, power profile, and active-tool status.
- **Global home/back action:** available from every application.
- **Alert overlay:** alarms and critical system messages above application content.

Built-in applications implement explicit enter, leave, suspend, and resume lifecycles. Leaving an application screen does not implicitly decide whether its acquisition service continues: that behavior is controlled by the selected operating mode and made visible on the watch face.

### Responsiveness

Use bounded lists, reusable drawing buffers, partial redraws, and short transitions. Keep scanning, FFT processing, storage, and HTTPS off the UI task. Transfer state through bounded queues and immutable or double-buffered snapshots.

Target stable 30 fps on common interactive screens, subject to hardware measurement. Higher animation rates are optional, not a prerequisite for correct behavior. Reduce decorative animation before sacrificing touch responsiveness or watch functions.

## Operating Modes and Resource Ownership

A resource manager coordinates radios, USB, storage, acquisition, and power locks.

- **Watch mode — default:** tools stopped, unused radios/peripherals off, normal dim/sleep policy.
- **Wardrive mode — opt-in:** selected sources acquire observations; screen-off collection is an explicit option with increased battery use.
- **Onboard spectrum mode — opt-in:** ESP-SDR owns the internal RF path. Initially exclude internal Wi-Fi/BLE scanning and network uploads.
- **External acquisition mode — opt-in:** external nodes or receivers supply data; concurrency depends on transport, CPU, memory, and bus budgets.

Ordinary internal Wi-Fi/BLE coexistence needs measured scheduling. ESP-SDR's undocumented RF path must not be treated as an ordinary coexistence participant.

Mode transitions stop acquisition safely, flush pending records, release resources, and initialize the next owner. Applications display why a source is paused. Low battery first stops expensive tool workloads and flushes logs, preserving timekeeping and essential alerts where possible.

Continuous acquisition can prevent normal deep sleep. The interface must distinguish display-off collection from genuine low-power watch sleep.

## Wardrive Go Integration

### Built-in App Boundary

Wardrive Go is a native built-in watch application, not the Android app running inside an emulator. Separate its portable data/privacy/export core, app lifecycle controller, LVGL view, and device-source adapters. Upstream-derived behavior must not depend on the watch face or board pin mappings.

The project lives at `../twatch-ultra-field`. The live view retains a bounded contact cache, separately from session logging: privacy-approved observations continue to the logging pipeline even when the live cache fills. The UI labels the retained count as cached, not a complete lifetime/session unique total. Source provenance and queue/drop counters remain explicit. Actual drivers and the integrated image have compile coverage, while radio reception, connections, storage durability and responsiveness still need hardware verification.

### Incorporating Upstream Changes

Pin reviewed Wardrive Go revisions in `upstream/wardrive-go.lock.json`, preserving unmodified reference files and their license. Record each adapted module's upstream paths, native paths, implementation status, and deliberate differences. Track new upstream files as well as changes to existing ones.

Use `tools/check_upstream.py` for a read-only remote or offline comparison. Its report identifies affected adaptations and provides diffs for retained references; it does not modify the baseline or native code. Review behavioral, API, privacy, protocol, asset, and license changes, add regression fixtures, and adapt the relevant native modules.

After review and testing, `tools/pin_upstream.py` can advance reference files and fingerprints from a clean checkout at an explicitly supplied full reviewed commit SHA. It never replaces native application code. Kotlin-to-C++ changes still require deliberate translation; this design makes updates traceable and localized, not automatic merges.

### Scope

Implement a native C/C++ adaptation of relevant Wardrive Go behavior and protocols. Android/Kotlin, Room, Android USB APIs, Wear OS, and Android Auto cannot run directly on the ESP32-S3.

External device integration is part of the app's core scope, not an incidental accessory feature. Maintain a source-audited compatibility matrix distinguishing implemented, hardware-verified, companion-backed, deferred, and unsupported functions.

### Source Manager

Expose a common observation interface for:

- **Internal Wi-Fi:** supported 2.4 GHz scanning.
- **Internal BLE:** advertisement scanning and supported metadata extraction.
- **Piglet:** client/controller for its Wardrive Go-compatible bridge.
- **Biscuit:** adapter for its verified connection and control protocol.
- **USB Wi-Fi:** chipset-specific drivers for selected ALFA or equivalent adapters.
- **Optional companion:** observations that require phone-class hardware or unavailable radios.

Each source reports identity, supported bands/channels, transport, connection state, collection state, timestamps, health, and dropped-record counters. Preserve source provenance when merging observations.

### Piglet and Biscuit Connections

Piglet's existing bridge documents the `iosESP` GATT service and framed `WD:` messages for APs, GPS, capabilities, channel plans, and status. The watch implements the central/client side, including reconnects, framing, subscriptions, and scan control.

Piglet mesh observations can be relayed through its Core; receiving them does not imply that the watch itself implements the Piglet mesh protocol. Biscuit transport and command compatibility require independent verification.

Add USB serial adapters only for interfaces actually exposed by the target nodes. BLE compatibility does not automatically establish USB serial compatibility. Prefer protocol interoperability; copying Piglet source requires a separate license review.

### USB Wi-Fi Adapters

Separate USB enumeration and hotplug handling from chipset initialization, firmware loading, channel control, frame reception, and observation parsing.

Identify adapters by chipset and USB identifiers, not the ALFA brand alone. Wardrive Go includes multiple chipset paths, but recognition in its device list does not establish that every path has complete capture support.

Select initial hardware explicitly and validate Full-Speed enumeration, sustained capture throughput, memory use, and unplug recovery. External power solves supply requirements, not USB bandwidth or driver portability.

A powered hub may allow multiple devices, but hub topology and simultaneous transfers must be tested against the selected ESP-IDF host stack.

### Observation and Session Services

Normalize network/device identifiers, signal strength, channel/frequency, security metadata, first/last seen time, source, and location with fix age and accuracy.

Deduplicate without losing provenance. Apply exclusion zones, blacklists, and `_nomap`/`_optout` policy before persistence/export. Reject or flag stale location rather than silently attaching the last known position.

Provide live counts, lists, details, signal-strength history, and bounded map/route rendering. An RSSI radar is not a direction finder or an accurate range measurement. Device-identification heuristics should show possible matches and confidence rather than certainty.

Persist sessions incrementally to SD and support recovery after interrupted writes. Stream compatible CSV import/export and WiGLE/WDGWars uploads rather than loading whole files into RAM. Keep general RF events separate from network observations.

Cellular observations and unavailable Wi-Fi bands require a compatible external source. An RTL-SDR does not substitute for a Wi-Fi monitor-mode adapter.

## Spectrum and Logarithmic Waterfall

### Receiver Backends

- **Onboard LoRa-radio survey:** stepped instantaneous-RSSI measurements across a supported band, with optional configuration-specific LoRa CAD and single-frequency monitoring. This is a swept energy display, not an I/Q or FFT receiver.
- **Onboard ESP-SDR:** acquire I/Q or spectra from the S3's internal receiver around its supported RF range, primarily near 2.4 GHz. Experimental tuning is not a promise of arbitrary wideband coverage.
- **Direct USB RTL-SDR:** experimental backend, gated on a selected dongle, powered topology, native driver, and sustainable reduced sample rate.
- **External processing host:** optional fallback that hosts the SDR and sends compact spectra/events to the watch.
- **Replay/test source:** deterministic spectra and timestamps for UI development and validation.

At 2.4 MS/s, 8-bit I plus 8-bit Q requires 4.8 MB/s before overhead, exceeding the S3's USB capacity. Reduced-rate direct RTL operation must be demonstrated; normal-rate support must not be advertised.

ESP-SDR requires reserved internal SRAM and version-sensitive RF code. Confirm its linker layout and SDK compatibility before combining it with the watch runtime. PSRAM capacity does not remove these internal-memory constraints.

The reviewed upstream ESP-SDR pin targets ESP-IDF 6.2.0; the watch uses Arduino-ESP32 3.3.10/IDF 5.5.4. Upstream's complete S3 firmware reserves 192 KiB and takes over core 1, so it is not linked wholesale. The compatible experimental extraction instead captures 2048 real 10-bit I/Q samples at 16 MS/s, applies DC removal and eight 256-bin Hann FFT blocks, averages linear power and emits shifted dBFS/bin spectra. There is no synthetic receiver fallback. History uses the nominal 128-microsecond observation exposure, not the entire revisit interval.

The enabled profile reserves `[0x3fcd0000, 0x3fce0000)` before heap startup and verifies the reservation table, PHY/FFT symbols and IRAM placement. A deliberately overlapping linker layout must fail; it does. The disabled profile contains no capture reservation/anchor. The final enabled ELF models 189,624 internal bytes before runtime allocations, not measured free runtime heap. Permanent stacks, SDK allocations and fragmentation still need on-device measurement. SD serialization buffers totaling 43,116 bytes explicitly use PSRAM without internal fallback; RTOS controls, queues and stacks stay internal. Allocation routing, all 17 construction-failure points and unchanged logging bytes are native-tested. The SDR memory gates and watchdogs are not weakened to obtain a build.

### Onboard LoRa-Band Survey

Make the onboard radio the first spectrum-style hardware backend after board bring-up, without depending on USB accessories or ESP-SDR integration.

- Verify the installed transceiver, RF matching and antenna band before exposing presets. SX1262 sub-GHz and SX1280 2.4-GHz variants require separate capability profiles; a regional module is not assumed to cover every frequency its chip can tune.
- Sweep by tuning, allowing the receiver to settle, and sampling instantaneous RSSI during a configurable dwell. In RadioLib 7.4.0's SX126x driver, use `getRSSI(false)` for instantaneous RSSI, not the default last-packet RSSI. Validate settling, bandwidth and sample behavior on the actual radio.
- Offer a live RSSI-versus-frequency trace, peak hold, floor estimates, sampled threshold occupancy, and the same logarithmic-time waterfall. Label amplitude as receiver-reported RSSI estimates in dBm, not calibrated analyzer input power.
- Show frequency step, receiver bandwidth, dwell, sweep duration and revisit rate. The receiver filter measures integrated energy, and successive frequencies are measured at different times. Preserve each bin's sampling interval and validity; do not present a sweep as an instantaneous FFT or fill unobserved intervals with apparent silence.
- Provide a frequency-hold view and optional LoRa CAD using explicit spreading-factor/bandwidth settings. CAD indicates matching LoRa-like activity, not all LoRa traffic or a specific network. Display packet RSSI/SNR/counts only when compatible packets are actually received.
- Keep this mode receive-only. Grant exclusive LoRa-radio ownership, pause any LoRa communication task, and restore its configuration on exit. The separate Wi-Fi/BLE radio need not automatically stop, but concurrent acquisition requires measured CPU/power and shared SD/LoRa/NFC SPI scheduling.
- Preserve watch-first preemption. Validate known carriers, short bursts, missed-event coverage, cancellation, SD contention, configuration restoration, and power consumption on hardware.

The current backend stores instantaneous readings as timestamped point markers with partial-coverage rendering. Their one-microsecond storage support is not a measured receiver integration time or physical airtime. CAD, single-frequency hold controls and peak/floor/occupancy presentation remain extensions beyond the compiled sweep/trace/waterfall path.

The current board build pins RadioLib 7.7.1 through `dependencies.lock.json`. Its adapter issues the instantaneous-RSSI command with explicit SPI status checking instead of relying on a convenience call that discards read errors.

No raw I/Q, wideband FFT, precise continuous airtime, or arbitrary demodulation capability is implied. General band energy is not necessarily LoRa traffic and must not be exported as Wi-Fi or BLE discoveries.

### Processing Pipeline

**Receiver → bounded capture queue → DSP/normalization → spectrum frames → history store → waterfall renderer**

Frames include capture time, center frequency, span, bin count, level units, gain/configuration identity, and coverage/gap information. DSP applies appropriate windowing, FFT, and power aggregation when the backend supplies I/Q.

Swept-RSSI sources also carry per-bin acquisition intervals, receiver bandwidth and measurement type so history aggregation can distinguish sequential energy samples from simultaneous FFT spectra.

Keep acquisition cadence independent of rendering cadence. Report overruns and gaps; never interpolate missing captures in a way that implies measured data exists.

Use the backend's actual level units: dBFS or relative units for applicable SDR spectra, and explicitly receiver-reported RSSI estimates in dBm for the LoRa-radio survey. Do not imply calibrated antenna-input power.

### Logarithmic Time History

The supplied video is the visual reference for flowing trails and compressed history, not a verified specification of its mathematical mapping.

Use horizontal frequency and downward-increasing sample age. Recent activity occupies more vertical space; progressively older activity occupies less.

A suitable mapping is:

`y(age) = H × ln(1 + age / τ) / ln(1 + T / τ)`

Here `H` is plot height, `T` is the displayed history duration, and `τ` controls emphasis on recent history. Clamp ages to the selected range and label age ticks explicitly.

Store recent spectra at high temporal resolution and progressively aggregate older spectra into coarser levels. Preserve peak power and time-weighted mean linear power, converting to logarithmic display levels afterward. Track valid coverage so missing samples do not become false low-power measurements.

Query the time interval represented by each display row instead of repeatedly resizing the previous rendered image. This avoids cumulative blur and timing drift.

Reset or segment history when tuning, span, bin geometry, or gain changes make frames incomparable. Keep captured history distinct from animated transitions.

### Presentation

- Live spectrum trace above the history.
- Conventional intensity waterfall and an optional contour/trail style inspired by the video.
- Visible frequency scale, logarithmic age ticks, level legend, source, and capture health.
- Freeze, inspect, tune, span, palette, and history-duration controls.
- Optional GNSS-tagged RF event markers linked to a session.

Frequency-axis scaling is a separate control from logarithmic time scaling. Standard RF channel inspection can use a linear frequency axis even when history age is logarithmic.

Store compact spectrum history/events by default. Raw I/Q recording is a separate, bandwidth-budgeted capability, not an assumed feature.

## Shared Reliability and Security Services

- **Storage:** serialized writes, bounded buffering, SD removal handling, and recoverable session files.
- **Settings:** versioned configuration and migration.
- **Credentials:** protected configuration, no secrets in logs/exports, and certificate-validated HTTPS.
- **Updates/recovery:** image-size-validated partitioning, rollback strategy, and a recovery path when normal USB debugging is unavailable.
- **Diagnostics:** frame latency, queue depth, sample drops, heap/PSRAM use, battery draw, and reset reasons.

The S3 USB OTG and USB Serial/JTAG controllers share the internal PHY. Do not assume host accessories and normal USB debugging can operate together on the same port. Recovery must not depend solely on a running UI or working radio application.

## Validation Boundaries

Watch-first acceptance includes GPS-to-system/RTC synchronization, rejection of stale or invalid receiver time, RTC holdover without satellite reception, correct timezone/DST display, alarms across clock corrections and supported sleep states, reliable wake/home actions, and measured idle battery consumption with tools disabled.

Tool acceptance includes sustained scan/log operation without UI stalls, explicit radio contention, source reconnects, USB unplug recovery, and graceful low-battery shutdown.

Waterfall tests use timestamped synthetic bursts, constant carriers, and deliberate capture gaps to verify time compression, peak preservation, aggregation, and labeling. Final throughput, responsiveness, power, and thermal claims require tests on the actual watch and selected peripherals.

## Licensing and References

Wardrive Go is GPL-3.0; ESP-SDR is GPL-3.0-or-later; LilyGoLib is MIT. Preserve applicable notices and review dependencies, firmware blobs, datasets, and assets before distribution. Do not assume Piglet's CC BY-NC-SA implementation can be copied into the combined firmware.

- [T-Watch Ultra hardware](https://github.com/Xinyuan-LilyGO/LilyGoLib/blob/master/docs/hardware/lilygo-t-watch-ultra.md)
- [Vendor quick start and LVGL integration](https://wiki.lilygo.cc/products/t-watch-series/t-watch-ultra/quick-start)
- [Wardrive Go](https://github.com/RocketGod-git/wardrive-go), reviewed revision `b30f16fb3b31807b2526678db2de12c377e09ff6`
- [ESP-SDR](https://github.com/ESPARGOS/esp-sdr), reviewed revision `3ab3b65bb62f2d9427ee33c2c3b627427e729294`
- [ESP32-S3 USB Host documentation](https://docs.espressif.com/projects/esp-usb/en/latest/esp32s3/usb_host.html)
- [RadioLib 7.4.0 SX126x RSSI and CAD API](https://github.com/jgromes/RadioLib/blob/7.4.0/src/modules/SX126x/SX126x.h)
- Local Piglet protocol reference: `Arduino Files/Piglet/WardriveGoBLE.h`
