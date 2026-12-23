# Changelog

## v3.12 (2026-12-23)

### New Features
- **Core-boot 20-second connect window before going headless** -- a board with `meshModeOnBoot=core` used to tear down its home WiFi connection and go fully headless into ESP-Now almost immediately after boot uploads finished, leaving no way to reach the Web UI (e.g. to turn Core mode back off, or wipe the SD card) without pulling the SD card. If the boot-time STA connection to the home network succeeded, the device now shows a 20-second "Entering Core Mode" countdown (with the IP to browse to) before tearing down STA. Loading the Web UI at any point during that window cancels Core auto-start for the rest of that boot entirely, so the already-existing Mesh Mode on Boot dropdown and Delete All button can be used -- no new Web UI controls were needed for this. Boards with no home network configured are unaffected (go straight into Core mode exactly as before, since there's no network to offer the window over). Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

### Bug Fixes
- **Intermittent "esp-aes: Failed to allocate memory" TLS connect failures (Test API Key buttons, uploads, self-update checks)** -- mbedTLS's own per-session buffers (TLS record read/write buffers, X.509 cert parsing, ECDHE/RSA handshake scratch space) were allocated from the same general internal-RAM pool that `MALLOC_CAP_DMA` is carved from -- the narrow region the hardware AES/crypto driver needs for its own small per-operation DMA descriptor. Every TLS session's worth of mbedTLS buffers competing with that pool was the root cause of the existing retry-loop workarounds around `client.connect()` throughout the upload/test-key/self-update code. mbedTLS's allocator is now redirected to PSRAM at boot (falling back to internal RAM if PSRAM is briefly exhausted, so this can never turn a would-have-succeeded allocation into a failure), freeing substantially more headroom in that pool -- the same fix already applied to ArduinoJson's own allocations (see `JsonPsramAllocator.h`), just one layer deeper. The existing connect retry loops and DMA-heap diagnostic logging are left in place as a safety net. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware. Fix identified by a Discord community member.

---

## v3.11 (2026-11-18)

### Bug Fixes
- **v3.10's gzip SD-recovery retry could still silently give up after a single successful recovery** -- `sdTryRecover()` is rate-limited to one real recovery attempt per 4 seconds; calling it again sooner silently returned `false` with no log output, indistinguishable from "recovery ran and failed." In the field, a per-file-open recovery inside a merge would succeed, but the outer retry's own call to `sdTryRecover()` moments later landed inside that same 4-second window and was silently rate-limited -- so the gated `if (attempt < 2 && sdTryRecover()) continue;` retry logic never fired a second attempt, even though the card was already healthy. `sdTryRecover()` now logs when a call is skipped for being rate-limited, and the gzip retry paths in `GzipDeflate.cpp` (and TDongle's inline copy) always retry once regardless of that return value, since a rate-limited skip doesn't mean the card is actually broken. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.
- **Files already uploaded to WDGoWars kept retrying forever** -- WDGoWars' real duplicate-upload signal is HTTP `409` with `"error":"duplicate_upload"` in the body (meaning this exact file, byte-for-byte, was already uploaded), but `uploadFileToWdgwars()` only ever treated HTTP `202` as success; a `409` fell through to the generic failure path. Since `markServiceDone()` is only called on success, the file's WDGoWars ledger entry was never marked done, so it was resubmitted -- and rejected as a duplicate again -- on every subsequent boot indefinitely. A `409` with the `duplicate_upload` error is now treated as a successful/already-synced outcome. (This is a different signal shape than Wardrift's duplicate marker, which is HTTP `200` with `"duplicate":true` -- not confused with it.) Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

### Technical Changes
- **Boot-time "Update available" prompt countdown shortened from 20 seconds to 10 seconds** -- confirmed the countdown itself never runs scanning, uploads, or the web server (all begin strictly after it elapses or the device reboots into download mode on a button press), so this only shortens how long boot pauses waiting for a press. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

---

## v3.10 (2026-11-18)

### Bug Fixes
- **WiGLE's merged-archive upload and some WDGoWars files could still fail silently after v3.09's SD-recovery fix** -- `sdTryRecover()` does a full SD unmount/remount, which invalidates every *other* already-open file handle on the card, not just the one being retried. `gzipCompressMergedFilesToFile()` opens its output file once, up front, before iterating source files; if a recovery fired mid-merge to fix one source file's open failure, that already-open output handle was left stale by the remount underneath it, so every subsequent write to it failed -- the merge kept failing even when the per-file recovery it logged had reported success. The same silent-write-failure mode could also skip a WDGWars file with no log line at all right after a prior recovery, since a write failure inside the gzip compressor was never logged to begin with. Since WiGLE never succeeded, no file could ever satisfy "every configured service done," so batches kept reporting 0 files moved even when WDGoWars/Wardrift uploads were individually succeeding. `gzipCompressFileToFile()` and `gzipCompressMergedFilesToFile()` now retry the *entire* compression (fresh output file included) once via `sdTryRecover()` if it fails for any reason, and every failure path now logs instead of failing silently. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

---

## v3.09 (2026-11-18)

### Bug Fixes
- **A single SD-bus hiccup mid-batch could fail every remaining file in a large upload batch** -- after sustained heavy SD I/O (e.g. a batch of 15+ pending CSVs), the SD/SPI bus can transiently wedge, a known condition already self-healed elsewhere via a full unmount/remount (`sdTryRecover()`): every raw upload function (WiGLE/WDGoWars/Wardrift) already retries through it. The gzip-compression helpers (`gzipCompressFileToFile()`, used for WDGoWars; `gzipCompressMergedFilesToFile()`, used for WiGLE's merged archive) and the upload-status ledger writer never did, so whenever gzip uploads were enabled (the default), one wedged-bus moment could silently fail the WiGLE archive and every subsequent WDGoWars file for the rest of that boot's batch, and could also lose a just-succeeded upload's ledger entry (causing a needless re-upload next boot). All three now retry once via the same SD recovery path as the rest of the upload pipeline. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

### Technical Changes
- **Repository cleanup** -- removed ~150MB of compiled build artifacts (`.elf`/`.map`/`.bin`/etc.) that had been accidentally committed across all three sketches' `build/` output directories; `build/` is now gitignored so this can't recur. Removed a leftover debug block from `wigleTestToken()` that dumped WiFi/DNS internals on every check. Refreshed several stale comments (the top-of-file header in `Piglet.ino`, which still described a single-board WiGLE-only version of the firmware; the battery-test feature's "uncomment to enable" comments, which haven't reflected reality since it became runtime-gated via the `batteryTest` config key). No functional changes from this section.

---

## v3.08 (2026-11-16)

### Technical Changes
- **Removed the WDGoWars background job-tracking system entirely** -- following up v3.07's fix (which stopped polling the dead `/api/v2/upload-job/<id>` status endpoint but still kept jobs queued for up to 5 minutes before silently dropping them unconfirmed), there was no remaining reason to track submitted jobs at all: WDGoWars has no working API to check an import's outcome after the fact. A successful upload (HTTP 202) is now simply reported as accepted immediately, with its `job_id` logged for manual reference; nothing is queued or checked in the background anymore. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

---

## v3.07 (2026-11-15)

### Bug Fixes
- **WiGLE "Test Token" could fail constantly even with a valid token** -- the check tried 3 candidate endpoint paths in sequence, but 2 of them (`/api/v2/profile`, `/api/v2/user/profile`) don't exist on WiGLE's API and always 404 regardless of token validity, confirmed live against `api.wigle.net`. Every check wasted a full extra TLS handshake (sometimes two) on these guaranteed-dead endpoints before ever reaching the one real path -- on this chip's narrow `MALLOC_CAP_DMA` heap pool, each additional back-to-back TLS session meaningfully raised the odds the whole check would fail with a memory/connect error before a real pass/fail answer was ever reached. Now hits WiGLE's documented `/api/v2/profile/user` endpoint directly -- one TLS session instead of up to three. A TLS connect failure also no longer falsely reports the token as "Invalid"; it's now reported as "Unknown," since a dropped connection isn't evidence the token itself is bad.
- **WDGoWars upload-status polling connected to a dead endpoint on every pending job, every few seconds, for up to 5 minutes** -- the background job-status check polled `GET /api/v2/upload-job/<id>` with the device's API key, but that path doesn't accept API-key auth at all: confirmed live, it unconditionally redirects to a login page regardless of the header, since it's a web-session-only route rather than a machine API endpoint. Every poll was therefore a guaranteed-dead TLS connection that could never resolve a real result, adding unnecessary TLS/memory pressure on top of the self-update and upload paths already competing for the same narrow heap pool. The upload itself was never affected by this (success/failure is already known from the initial upload response) -- only the later "did the import finish OK" confirmation was. Pending jobs are no longer polled over the network; they're tracked for a few minutes for logging purposes only and dropped once that window elapses, same as before but without the wasted connections. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

---

## v3.06 (2026-11-15)

### Bug Fixes
- **Self-update re-flashed the same firmware on every single boot** -- `fwInstallFromSD()` flashed the staged `/Firmware/<board>.ota.bin` image via `Update.h` and rebooted on success, but never deleted that file from the SD card. Boot's staged-install check only looks at whether the file still exists, so it kept finding the same already-installed image on every subsequent boot and re-flashing it again, forever. The staged file is now deleted immediately after a successful flash, before the reboot. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

---

## v3.05 (2026-11-15)

### New Features
- **Boot now pauses for an on-device "Update available" prompt** -- when `fwCheckForUpdate()` finds a newer release at boot, the device immediately shows the "Update!" banner with a live 20-second countdown, pausing the rest of the boot sequence (GPS init, boot uploads, Web UI start, scanning). Pressing the button during that window saves the pending-download marker and reboots straight into the dedicated download-only boot mode, the same action already available from the status page. If the countdown elapses with no press, the prompt is dismissed and the boot sequence continues normally -- the status page keeps showing the same banner for the rest of the session, so the update can still be started later. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

---

## v3.04 (2026-11-14)

### New Features
- **Self-update now runs as a dedicated, memory-optimized boot mode** -- pressing the on-device "Download & Install" button no longer downloads firmware in the current session. Instead it saves the resolved release asset URL to the SD card and reboots into a dedicated download-only boot mode that skips GPS, the boot-upload flow, mesh preload, and the normal Web UI entirely, so the download's HTTPS connection is the very first (and only) TLS operation of that boot -- giving it the healthiest possible slice of the ESP32-C5's narrow DMA-capable heap instead of inheriting whatever the version-check's own TLS call already used up earlier in the session. Live progress (stage + percentage) is shown on the OLED/TFT throughout; the device installs and reboots automatically on success, or falls back to a normal boot if it ultimately can't connect.
- **Firmware downloads wait for memory to settle and retry automatically** -- before attempting the HTTPS connection, the device now pauses WiFi scanning, WDGoWars background job polling, and GPS diagnostic serial logging (all confirmed to compete for the same narrow `MALLOC_CAP_DMA` heap pool), and waits up to 30 seconds for that pool to recover before connecting. If an attempt still fails, it now automatically retries the whole sequence (up to 12 attempts, 8 seconds apart) instead of giving up on the first error -- important since the on-device boot-mode flow has nobody watching a browser to click "try again".
- **GPS coordinates are validated before being cached or logged** -- exact 0,0 ("Null Island", a real location in the Gulf of Guinea and almost certainly a GPS-less placeholder for this device), out-of-range, and non-finite values are now rejected at three layers (the position cache, scan logging, and a final backstop in the CSV writer), so a bad or missing fix can never end up written as a bogus location.
- **"Delete Staged Firmware Files" Web UI button** -- clears a stuck or partial download from `/Firmware/` on the SD card without needing to pull the card, via a new `/update/clearFirmware` endpoint.

### Bug Fixes
- **On-device update screen text could overlap and hide the download percentage** -- the download-only boot mode's OLED/TFT status text chained lines with auto-advancing cursors (OLED) or let long status strings word-wrap into the line below (T-Dongle C5's narrower screen), so a long stage message (e.g. "Waiting for memory to free up (29s)...") could push the percentage line off-screen or draw directly over it. Each line now has its own fixed position, is truncated to what actually fits the screen width, and disables text wrap, so the layout stays stable and the live download percentage (plus KB counts on the main Piglet's larger OLED) is always visible, matching the detail already shown on the Serial console.

Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

---

## v3.03 (2026-11-05)

### Bug Fixes
- **Firmware self-update check could fragment the heap enough to break the install that followed it** -- `fwCheckForUpdate()` buffered GitHub's entire API response via `http.getString()`. GitHub serves that response with chunked transfer-encoding (no `Content-Length`), and in that case `getString()` skips pre-reserving its internal buffer and grows it incrementally as chunks arrive -- the same unreserved-`String` fragmentation pattern fixed in the Web UI's JSON handlers in v3.02, just in a different, less-frequently-exercised code path. This response can run several KB (full release notes + asset list) and runs immediately before `fwInstallUpdate()`'s own sequence of TLS downloads, so the fragmentation it left behind directly caused those downloads to fail with `SSL - Memory allocation failed`, even though total free heap looked fine. The response is now buffered into a pre-reserved `StreamString` (single allocation) instead. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

---

## v3.02 (2026-11-05)

### New Features
- **Self-update from GitHub Releases** -- every board (main Piglet, T-Dongle C5, PigletNode) now checks `github.com/Hamspiced/piglet`'s releases at boot (STA-connected boot only) and shows the result in a new **Firmware Update** Web UI card. A single **Install Update** click downloads the board's own firmware image over HTTPS and flashes it via the ESP32's native OTA mechanism, then reboots automatically. In the same pass, the other two boards' images are staged to `/Firmware/` on the SD card for the mesh-push feature below. PigletNode has no Web UI/SD card and does not get self-update; it remains a push-only OTA target. Ported from the design in olosnoks' `warhog` project.
- **Core-pushed mesh node OTA updates** -- a Piglet acting as mesh Core can push a firmware image to any connected node (PigletNode, T-Dongle C5, or a headless/XIAO Piglet) over the existing ESP-Now link, no USB required. The Core reads `/Firmware/<Board>.ota.bin` images from its own SD card at boot, and the Web UI's new **Mesh Nodes** panel (Core mode only) lists connected nodes with an **Update** button and live transfer progress. The node verifies a SHA-256 of the whole image before switching boot partition, so an interrupted or corrupted transfer leaves it running its old firmware. A 1-byte board-type code, added to the existing Piglet-to-Piglet identification marker, prevents pushing the wrong board's image to a node -- every Piglet variant shares the same ESP32-C5 silicon, so the image's own chip ID alone can't tell PigletNode/Piglet/TDongleC5_Piglet apart. Ported from olosnoks' `warhog` project's Core-to-node OTA engine.
- **`/Firmware/` SD card convention** -- the Core-push feature's staging folder, holding one `.ota.bin` file per board type. The self-update feature keeps it current automatically; it can also be populated manually by copying a release's assets onto the SD card, for offline/no-home-network setups. Each file is deleted before a new one is written, so an interrupted write can't leave a corrupt hybrid file behind.
- **On-device "Update Nodes through Core?" prompt** -- a Piglet or T-Dongle C5 Piglet node reports its firmware version to its Core on every discovery handshake and heartbeat. When a connected XIAO-based node (Piglet or TDongleC5_Piglet) is running different firmware than the Core, the Core's own screen shows a confirm prompt with a 30-second countdown; a single button press on that page confirms the push (instead of advancing to the next page), and letting it time out skips that node for the rest of the session. Multiple mismatched nodes queue and are pushed one at a time. Push progress (node MAC, percent complete) is also shown on-screen.
- **Auto-update for headless PigletNode nodes** -- a new **Auto-Update Headless PigletNode Nodes** Web UI toggle (`autoUpdateHeadlessNodes`, default off) lets a Core silently push a staged `PigletNode.ota.bin` to any connected headless PigletNode running different firmware, with no on-device confirmation (PigletNode has no screen). Retried at most once per node per session. XIAO-based nodes always use the on-screen confirm prompt instead, regardless of this setting. Recommended for use with an SD card rated at least 16GB for sustained-write reliability.
- **"Store Piglet Node Firmware" Web UI button** -- downloads the latest `PigletNode.ota.bin` release asset to `/Firmware/` on demand, independent of whether the Core's own firmware is already current. Previously, a Core already on the latest release never resolved any release asset URLs (self-update checks for a *newer* version only), so there was no way to stage node firmware without first being out of date yourself. The Core also now reloads its staged images into PSRAM immediately after a successful stage, so a freshly downloaded image is usable without a reboot.
- **Manual per-node channel-range overrides** -- a new **Channel Overrides** panel in the Web UI's Mesh Nodes card lets an operator pin a specific node (matched by MAC) to a fixed channel range instead of the automatic even split across connected nodes -- useful for a node with a directional antenna aimed at a specific band. Overrides are persisted to `/mesh_channel_overrides.cfg` on the Core's SD card and survive a reboot.

### Bug Fixes
- **Web UI left open could eventually crash the device (`abort()` in a newlib lock allocation)** -- every JSON-emitting Web UI endpoint (`/status.json`, `/update/status`, `/mesh/nodes.json`, `/mesh/channelOverrides`) built its response into an empty `String` and let `serializeJson()` grow it via repeated reallocation. With a browser tab left open, `/status.json` alone is polled every 1.5 seconds indefinitely, so this fragmented the internal heap a little more on every single poll until a small FreeRTOS mutex allocation (used by a lazily-initialized newlib lock) could no longer find a large enough contiguous block, crashing the device -- reproducible simply by leaving the Web UI open, regardless of which page or action triggered it. Each JSON response `String` now pre-reserves its exact needed size via `measureJson()` before serialization, eliminating the incremental reallocation. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

### Known Issues
- **ESP32 Arduino core 3.3.11 and 3.3.12 break Arduino IDE auto-reset on the XIAO ESP32-C5** -- uploads silently fail to connect unless you manually hold **BOOT**, tap **RESET**, then release **BOOT**. This is a regression in the native-USB handling of those core versions, not something in Piglet's own code. Use core **3.3.10** (the version this project's releases are built with) via Arduino IDE's Boards Manager to avoid it.

### Configuration
- New config option: `autoUpdateHeadlessNodes` -- auto-push staged firmware to out-of-date headless PigletNode nodes with no on-device confirmation (default: false).

### Breaking Changes
- **Partition scheme changed from `huge_app` to `default_8MB`** -- OTA updates (both self-update and Core-pushed mesh updates) require two app partitions, which the old single-app `huge_app` scheme doesn't have. Every existing board needs **one more full USB/web-flasher reflash** with the new partition scheme before it can receive any OTA update; this can't be done over the air, since the partition table itself is what's changing. A board still on the old scheme cleanly reports "NODE HAS NO OTA SLOT" if a Core tries to push to it, rather than failing silently. The new scheme (3MB APP / 1.5MB SPIFFS per OTA slot) has more headroom than the old 3.00MB single-app slot, so this is a safe, no-functionality-lost change.
- Release/web-flasher builds now compile with `PartitionScheme=default_8MB`; `release-firmware.yml` also publishes each board's plain app image under a stable name (`Piglet.ota.bin`, `TDongleC5_Piglet.ota.bin`, `PigletNode.ota.bin`) as an additional release asset, which the self-update and Core-push features fetch by name.

### Security Notes
- Mesh-push OTA only accepts updates from a node's already-paired Core MAC address -- a source-address check, not authentication; a spoofed MAC in ESP-Now range could in principle push firmware. The SHA-256 check is integrity-only (corruption/truncation), not a signature (authenticity). This matches the existing trust model of Piglet's ESP-Now mesh, which has no built-in authentication either. Self-update downloads use the same `WiFiClientSecure::setInsecure()` TLS posture as every other upload in this codebase (no certificate pinning).

---

## v2.84 (2026-10-30)

### New Features
- **Biscuit mesh nodes get a yield-ranked channel list** — when a real Biscuit Node is assigned 5 GHz channels, the Core now tracks how many scan records each 5 GHz channel has actually produced (a smoothed per-channel yield estimate) and lists the most productive channels first in the `channels=...` config it sends. The exact set and count of channels a node is assigned is unchanged from before -- only the order within that assignment changes -- so this is a no-op for real-JCMK and Piglet-to-Piglet nodes, which are assigned channels over a different, unaffected wire format. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware. Contributed by Skonsolo.

### Web Flasher
- **Install/flash progress now shows in a modal** — clicking **Install** (single-board flasher) or **Flash all** (batch flasher) now pops up a modal dialog showing live progress instead of an inline panel, and shows a clear "done" screen on completion reminding you to unplug the board from USB and power it back on (or power-cycle it) to boot the new firmware. Contributed by Skonsolo.

---

## v2.83 (2026-10-30)

### Bug Fixes
- **Status page play/pause icon didn't reflect double-press pause** -- the icon's own local copy of the scan-eligibility logic never accounted for `statusPagePaused`, so double-pressing to pause scanning on the Status page left the icon showing PLAY even though scanning was genuinely paused (scanning itself was gated correctly; this was a display-only bug). The icon now reuses the same `allowScanForOled` value `loop()` already computes from the real eligibility logic, instead of recomputing an incomplete copy of it.
- **Triple-press easter eggs (e.g. the pig page's sasquatch) were hard to land** -- the multi-click window was anchored to the *first* tap, so all 3 taps had to land inside one fixed window measured from tap 1, giving a 3-tap sequence much less per-tap timing tolerance than a 2-tap one. Multi-click detection is now a sliding window: each new tap just needs to land within the window of the *previous* tap, so a 3-tap sequence gets the same per-tap forgiveness as a 2-tap one. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

### Technical Changes
- **Release/web-flasher builds now compile with PSRAM enabled** -- `release-firmware.yml`'s FQBN had `PSRAM=disabled`, contradicting the README's own "CRITICAL: enable PSRAM" build instructions. Besides the documented TLS/HTTPS upload risk, this was also starving NimBLE of heap badly enough to break the Wardrive Go BLE bridge on release-downloaded or web-flashed boards. Does not affect boards built locally with PSRAM already enabled in the Arduino IDE.

---

## v2.82 (2026-10-29)

### Bug Fixes
- **Double-pressing to disable the Wardrive Go BLE bridge could stall the board** -- the toggle called a full `NimBLEDevice::deinit()` to tear down the BT stack, which can block the main loop for a long time (or hang outright) while a phone is actively linked and Wi-Fi/ESP-NOW is also busy on the shared radio. It also unconditionally deleted the GATT server/advertising objects even if that teardown didn't actually complete, which could corrupt the bridge's BLE state for the rest of the session and plausibly explains reports of the board not being reliably recognized by the app after being toggled. The double-press toggle now only stops advertising and drops any linked phone, leaving the BT stack initialized so turning it back on is instant; the full stack teardown is reserved for actually leaving the Mesh Node/Core page, and now always disconnects any linked phone first so it doesn't have to fight a live connection while shutting down. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

### Technical Changes
- **Wardrive Go reported firmware version format changed** -- the `fw=` field in `WD:CAPS`/`info` now reports Piglet's version as `1<major>.<minor>.00` (e.g. `12.82.00` for Piglet v2.82) instead of `<major>.<minor>.00`. The leading `1` keeps the number well above the real WardriveESP release line (currently 1.x), so the app's version-based "outdated firmware" check never triggers. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

---

## v2.81 (2026-10-29)

### Bug Fixes
- **Mesh Node didn't actually restrict scanning to the Wardrive Go app's selected channels** — the app's `-ch`/`ch` channel selection was only applied as a filter on which AP sightings got forwarded over BLE; the Node's own scan loop kept cycling through its full assigned channel range regardless. A Node now physically scans only the app-selected channels when the app has narrowed the plan (a real Biscuit Core channel assignment still takes priority if both are somehow active at once), and the Mesh page's "Ch:" line now shows that selection — scrolling it if too long to fit — instead of always showing the mesh-assigned range or "all". Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.
- **Core + Wardrive Go bridge silently dropped 5 GHz APs relayed from dual-band nodes on non-C5 Core hardware** — the bridge computed its advertised channel capability from the Core's *own* radio, but a Core never scans itself, it only relays what its Nodes report. A non-dual-band Core (S3/C6) would therefore filter out every 5 GHz AP forwarded by a dual-band C5 Node, since those channels weren't in the Core's own "supported" list. A Core now always advertises and forwards the full channel set regardless of its own hardware, so it relays every AP its Nodes send it (still subject to an explicit app channel narrowing). Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

---

## v2.8 (2026-10-28)

### New Features
- **Wardrive Go BLE bridge protocol refinements** -- following up the bridge below: the board now reports a protocol-compatible firmware version (`fw=1.7.1` in `WD:CAPS`, decoupled from Piglet's own version) so the app doesn't flag it as needing an update it has no way to deliver; requests a faster 30-50 ms BLE connection interval right after linking, matching the official WardriveESP firmware's throughput tuning; and now reports the real scan bands/channels (`bands=2g,5g` and the full channel list on C5 hardware, instead of a hardcoded 2.4 GHz-only list) and honors the app's channel selection -- `-ch` on `wdstream start`, or the `ch`/`ch all` command -- by only forwarding AP sightings on the requested channels. The channel selection resets to every supported channel on disconnect, matching the official protocol. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.
- **Wardrive Go BLE bridge** — while on the Mesh Node or Core page, the device can advertise a RocketGod "iosESP" BLE bridge (service UUID `47686F73-7445-5350-4272-696467655376`, advertised as `iosESP-XXXX`) so the Wardrive Go / WarBLE Go phone app can pair and plot APs live on its map. A Node pushes its own scan finds plus its own GPS fix; a Core pushes every node-forwarded AP plus its own GPS fix. Enable with the new **Wardrive Go BLE Bridge** toggle in the Web UI's Configuration card (`wardriveGoBridge`, default off) — the bridge is only ever active on the Mesh Node/Core page and is fully torn down when leaving it. The Mesh page's hold-button hint is replaced with a `WG: off / advertising / connected` status line while the toggle is on. While on the Mesh page, double-pressing the button also toggles the bridge immediately and persists the new state to `/wardriver.cfg`, without needing the Web UI. A solo Node (no mesh coordinator in range) now scans and feeds the bridge even without ever pairing with a Core, instead of sitting idle on "Searching..." and sending nothing — background Core-search broadcasts are unaffected, so a real coordinator can still be picked up later. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware. Contributed by Skonsolo.

### Configuration
- New config option: `wardriveGoBridge` — advertise the Wardrive Go / WarBLE Go BLE bridge while on the Mesh Node/Core page (default: false).

### Bug Fixes
- **Wardrift uploads could incorrectly mark a failed upload as successful** — per an updated revision of the Wardrift API docs, an HTTP `409` response from `POST /v1/ingest/signals` no longer means "duplicate file" (that code is now reserved for the separate multipart upload endpoint); a genuine duplicate instead comes back as HTTP `200` with `"duplicate":true` in the body. The firmware previously treated any `409` as a successful duplicate and moved the file to `/uploaded` — which could silently discard a file that actually failed to upload (e.g. a real conflict) instead of leaving it for retry. Uploads now only treat `200` as success, and specifically detect `"duplicate":true` for a clearer "Already uploaded" status message. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.
- **Wardrift success message showed no signal count** — the upload-success message looked for an `accepted_signals` field, but that field only appears in the separate async queued-upload response; the synchronous endpoint used here reports the count as `item_count`. The success message now reads the correct field. Applied to both firmware variants.
- **Wardrift "Test API Key" could misreport a valid key as invalid** — the test payload is an empty (header-only) CSV, which the Wardrift API now explicitly rejects for having no observations (expected to return HTTP `400`) — but only after authentication succeeds. The test previously treated any non-200/401/403 response as inconclusive; it now also recognizes `400` as a valid-key signal, since the server only gets far enough to reject empty content once the key has been accepted. Applied to both firmware variants.

### Improvements
- **Wardrift uploads fail fast on oversized files** — the Wardrift API caps `POST /v1/ingest/signals` uploads at 10 MiB (10,485,760 bytes). CSVs larger than that are now skipped for Wardrift immediately, with a clear "File too large for Wardrift" status, instead of streaming the whole file only to receive a guaranteed `413` from the server. The file is still attempted on WDGoWars and WiGLE, which have higher limits. Applied to both firmware variants.
- **CSV log rotation now guarantees files actually fit Wardrift's 10 MiB cap** — the only previous rotation trigger was a 100,000-row count, estimated at ~12 MB per file and tuned for WDGoWars' 15 MB limit; a long drive with no connectivity could still produce a single CSV larger than Wardrift's 10 MiB cap, which the fast-fail check above would then always skip for that service. Log rotation now also tracks the actual bytes written to the active CSV and rotates at 9 MiB -- comfortably under all three services' limits -- so every rotated file is reliably uploadable to Wardrift. The row-count cap remains as a secondary safeguard. Applied to both firmware variants.

---

## v2.7 (2026-10-13)

### New Features
- **Wardrift upload support** — a third upload service alongside WiGLE and WDGoWars. Add a Wardrift API key (`wdk_...`, from wardrift.net) in the Web UI's Configuration card to enable it; a new "Wardrift" section provides a Test API Key button and an Upload All CSVs button. The CSV file is uploaded as-is -- raw body, no multipart wrapper or per-row parsing -- to `POST /v1/ingest/signals` with an `X-API-Key` header, `Content-Type: text/csv`, and an `X-File-Name` header. The Test button posts a header-only (0-data-row) CSV to the same endpoint as a safe live key check. Runs 2nd in the upload chain (after WDGoWars, before WiGLE) for both the boot auto-upload and the per-file "Upload" button in the SD Card Files list; a file is moved to `/uploaded` if Wardrift accepts it, or if the server reports it as an already-uploaded duplicate. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

### Configuration
- New config option: `wardriftApiKey` — Wardrift API key, sent as `X-API-Key` (empty by default, disables Wardrift uploads).

### Bug Fixes
- **Device could boot straight into Mesh Node mode on its own** — on the XIAO ESP32-C5, the user button shares GPIO0 with the chip's BOOT/flash-mode strapping pin. Right after flashing, auto-reset noise from the host tool's DTR/RTS sequence (or a serial monitor re-opening the port) could produce a burst of transient low pulses on GPIO0 as soon as the firmware started running. With no guard against this, each pulse was read as a real button press, and enough of them in a row could silently advance the page all the way to the Mesh Node page and activate it without any user input. Button input is now ignored for a short settle window right after boot to absorb this noise. Applied to the main Piglet firmware, the T-Dongle C5 standalone firmware, and PigletNode.

---

## v2.635 (2026-10-09)

### Bug Fixes
- **Per-file "Upload" button never moved the file when only WDGoWars was configured** — the single-file upload button in the SD Card Files list only ever attempted a WiGLE upload and moved the file to `/uploaded` solely on WiGLE success. If a WDGoWars API key was set but no WiGLE token was configured, that WiGLE attempt always failed immediately ("No token set"), so the file was uploaded to WDGoWars successfully but never moved out of `/logs`. This endpoint now mirrors the batch upload flow: it tries WDGoWars first (if configured), then WiGLE, and moves the file if either succeeds. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

### New Features
- **Upload When Home Network Seen toggle** — the home-network auto-return/upload behavior is now a configurable option (`uploadOnNetworkSeen`, default enabled) instead of always-on, via a new Web UI dropdown. On the main Piglet firmware it is also mutually exclusive with **Auto-Start Wardriving After Uploads**: enabling that option always forces this one off (both client-side in the Web UI and server-side on save/load), since the two behaviors conflict — one disconnects from home Wi-Fi for good after boot, the other wants to reconnect to it mid-drive. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware (T-Dongle C5 does not have Auto-Start Wardriving After Uploads, so only the toggle applies there).

### Diagnostics
- **File size logged for every upload** — `uploadFileToWigle()` and `uploadFileToWdgwars()` now print the CSV's size in MB (and raw bytes) to Serial right before sending it, for both single-file and batch uploads on the main Piglet firmware and the T-Dongle C5 standalone firmware.

### Configuration
- New config option: `uploadOnNetworkSeen` — connect + upload automatically when the home SSID is seen while wardriving (default: true).

---

## v2.63 (2026-10-07)

### New Features
- **Network Whitelist** — up to 10 SSIDs can now be configured to be scanned but never written to the WiGLE CSV log. Matching is exact and case-sensitive; whitelisted networks still count toward the Found totals, they're simply skipped when logging. Manage the list from the web UI's Configuration card ("Network Whitelist" textarea, one SSID per line) or directly via the new `ssidWhitelist1`–`ssidWhitelist10` keys in `/wardriver.cfg`. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.
- **Home network auto-return** — if the configured `homeSsid` is seen in a scan result while wardriving, the device now stops scanning, connects to it, and automatically uploads pending CSVs (same upload flow used at boot), instead of only connecting at boot. Normal wardriving resumes automatically once the connection is lost (e.g. driving back out of range), using the existing STA-disconnect recovery logic. Connection attempts are rate-limited to once per 30 seconds to avoid repeated retries while lingering near the edge of range. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

### Bug Fixes
- **Mesh Node interop with plain-reply Biscuit Cores** — a Biscuit Core running in unencrypted-reply mode ("encrypt=0") uses a different post-discovery handshake (admin ack / channel-config ack control messages, type 15 and 11) and sends its channel assignment as a raw channel list rather than the standard JCMK admin message. A Piglet Node now detects this mode from the CORE_REPLY, completes the extra handshake, honors the Biscuit-assigned channel list for scanning, and rewrites auth-mode strings into Biscuit's bracketed format (e.g. `[WPA2_PSK]`) when forwarding scan results. Also identifies itself to the Core with a `Piglet:<version>` tag in its text field so coordinator UIs can recognize Piglet nodes distinctly. Applied to the main Piglet firmware, the T-Dongle C5 standalone firmware, and PigletNode. Contributed by Hedge of Biscuit Shop (PR #16).

### Configuration
- New config options: `ssidWhitelist1` through `ssidWhitelist10` — SSIDs excluded from CSV logging (empty by default).

---

## v2.62 (2026-09-28)

### Upload Speed
- **Faster SD card clock** — boot now negotiates the fastest working SD-over-SPI clock from a descending ladder (up to 20 MHz) instead of a fixed 8 MHz/4 MHz fallback, and logs the speed it settles on. Since every upload streams its CSV straight off the SD card, this directly cuts the SD-read portion of upload time for large files, in addition to speeding up scan-result writes during a drive. Also fixes a T-Dongle C5-specific bug where its clock probe iterated slowest-first and returned on first success — meaning it was effectively always running the SD card at 100 kHz instead of anywhere near its real capability. A new `sdMaxSpiHz` config option (default 20000000) lets you cap it lower if your wiring shows SD write errors at the higher speed.
- **Lower-overhead SD logging** — `appendWigleRow()` (the per-network CSV writer) now builds each row in a fixed stack buffer via `snprintf` instead of chaining ~10 Arduino `String` concatenations per row, cutting heap churn during dense scans so uploads that follow aren't competing with a fragmented heap.

### Bug Fixes
- **Cascading "File does not exist" errors during large batch uploads** — after enough sustained SD read/write activity in a single session (e.g. uploading dozens of large CSVs back-to-back), the SD/SPI bus could wedge into a state where every subsequent `SD.exists()`/`SD.open()` call failed, even though the files were still fully intact on the card. Previously this looked like every remaining file in the batch had vanished (`File does not exist`, `could not open ... assuming it HAS data`), when in fact only the SD bus itself needed a reset. Upload and file-move code now detects this condition and attempts a full SD re-mount before giving up on a file — if the remount succeeds, the file is found and processed normally instead of being skipped for the rest of the session. Recovery attempts are rate-limited (~4s) so a genuinely dead card doesn't get hammered on every file.
- **Mesh Node scan results not reliably reaching the Core** — a Node's `HEARTBEAT` and scan-result `TEXT` messages were broadcast over ESP-Now even after the Core was already known, instead of being sent directly (unicast) to it. Broadcast 802.11/ESP-Now frames have no link-layer acknowledgment or retry, so a dropped broadcast is silently lost with no way for either side to detect it — the Node's local "Sent" counter still increments because it only reflects that `esp_now_send()` was *called*, not that the frame was actually delivered. This could make a Node look completely healthy (Core linked, Found/Sent counts climbing) while none of its results ever reached the Core. Node-to-Core `HEARTBEAT`/`TEXT` messages now unicast directly to the already-paired Core's MAC, which gains real link-layer retry/ACK.
- **Mesh Node never detected a silent Core** — unlike the Biscuit protocol's own timeout handling, a Piglet acting as a mesh Node had no way to notice its Core had gone silent (rebooted, moved out of range, etc.) and would keep scanning/sending into the void indefinitely. Node mode now tracks time since the Core was last heard from and returns to actively searching for a Core after 30 seconds of silence.

### New Features
- **Deterministic transmit-slot scheduling for Piglet-to-Piglet mesh nodes** — when a Piglet acting as Core coordinates other Piglets acting as Nodes, each Node now gets an exclusive, non-overlapping time slot in which to send its found networks, instead of every node returning to the shared ESP-NOW channel opportunistically and risking collisions with other active nodes. A short marker exchanged during the existing discovery handshake lets Core and Node positively confirm they're both genuine Piglets before this activates — real JCMK hardware and Biscuit nodes/cores are completely unaffected and keep working exactly as before. Scanning itself is untouched by this: each node keeps scanning its assigned channels at full pace regardless of slot timing; only sending already-found results is deferred to the node's own slot.

### Improvements
- **Cooperative yielding during large scan batches** — added `yield()` calls at the existing periodic flush points (now every 16 lines instead of 25) and inside the scan-result loop, so a large batch of results doesn't monopolize the CPU without giving WiFi, GPS parsing, and the web server a chance to run.

### Diagnostics
- Added an ESP-Now send-status callback that tracks genuine radio-level delivery failures (as opposed to just "attempted") in a new counter, shown as `Fail:` next to `Sent:` on the mesh Node's on-device page. A climbing `Fail` count with a healthy `Sent` count now makes actual transmission failures visible in the field instead of looking identical to success.

### Configuration
- New config option: `sdMaxSpiHz` — SD-over-SPI clock ceiling in Hz (default 20000000). Lower it if you see SD write errors/corruption on marginal wiring. Requires reboot.

---

## v2.59 (2026-09-14)

### Bug Fixes
- **WDGoWars upload delay** — Uploading to WDGoWars queues the file for async server-side processing (HTTP 202 + job ID), but the firmware was blocking for up to 45 seconds per file (15 poll attempts, 3 s apart) waiting for that job to finish before advancing progress, moving the file to `/uploaded`, or refreshing the display. Since WiGLE uploads run right after WDGoWars for the same file, they appeared delayed too, and the OLED/TFT/web UI progress looked frozen the whole time since nothing refreshed it during the poll. The upload now reports success as soon as the file is accepted (202 + job ID) and checks the job result in the background instead of blocking; progress, file moves, and the display all update immediately. A best-effort check is still run before intentionally dropping the WiFi connection (`autoStartAfterUpload`, entering mesh Core mode) so quick jobs are still confirmed when possible.

### Technical Changes
- WDGoWars job polling moved out of `uploadFileToWdgwars()` into a background queue serviced from `loop()` (`wdgwarsServicePendingJobs()`), with a bounded best-effort drain (`wdgwarsDrainPendingJobs()`) used right before STA teardown. Applied to both the main Piglet firmware and the T-Dongle C5 standalone firmware.

---

## v2.58 (2026-07-23)

### Bug Fixes
- **GPS stale/incorrect coordinates** — Fixed a bug where the last-known position cache only updated when scan results were processed *and* networks were found. Driving through an area with no networks froze the cached position; when the fix was later lost those stale (potentially distant) coordinates were written to CSV. The cache now updates every loop iteration, decoupled from scan processing.
- **GPS bad-fix cache poisoning** — Low-quality re-acquisitions (e.g. brief fixes emerging from a tunnel or under heavy tree cover) no longer overwrite a good cached position. A quality gate now requires HDOP ≤†10 and ≥ 3 satellites before accepting a location into the cache.
- **GPS cache expiry** — Cached positions older than 3 minutes are discarded rather than used indefinitely. Networks logged after a 3-minute GPS outage correctly appear at 0,0 (null island) instead of an arbitrarily stale location.

### New Features
- **XIAO ESP32-C3 board support** — The main Piglet firmware now supports the Seeed XIAO ESP32-C3. Set `board=c3` in `/wardriver.cfg` or select **XIAO C3** in the Web UI Board dropdown; also auto-detected from the chip model string at boot. 2.4 GHz only; optional I2C OLED on D4/D5; no dedicated button (GPIO9 conflicts with SPI MISO — wire one externally to any free GPIO if needed).

### Improvements
- **GPS boot wiring check** — After `GPSSerial.begin()`, firmware waits 2 s and reports whether any data arrived: `chars=0` means RX is not connected to GPS TX; checksum errors indicate a baud-rate mismatch. Applied to both main and T-Dongle C5 firmware.
- **GPS 10-second health log** — While waiting for a GPS fix, a diagnostic line prints every 10 s showing chars processed, checksum pass/fail counts, and satellite count — immediately distinguishes no-data (wiring) from data-but-no-fix (sky view) situations.
- **GPS RX buffer increased to 512 bytes** — Prevents UART overflow during WiFi scan blocking windows at 9600 baud.

### T-Dongle C5
- All GPS fixes above applied to the T-Dongle C5 standalone firmware.

---

## v2.57 (2026-06-24)

### New Features
- **Auto-Start Wardriving After Uploads** (`autoStartAfterUpload`): new config option that disconnects from home Wi-Fi immediately after boot uploads complete and begins scanning without delay. Previously the device held the STA connection open, which paused scanning until the link dropped naturally. Configurable via web UI or `wardriver.cfg`. Disabled by default.

  > **Note:** Once enabled, the web UI is not reachable on the home network after boot (device disconnects immediately after uploading). To disable it, either power on away from the home network so the Wardriver AP broadcasts — connect to it and visit `http://192.168.4.1` — or remove the SD card and set `autoStartAfterUpload=false` in `wardriver.cfg` directly.

### Bug Fixes
- **Mesh node mode on S3 / C6**: nodes no longer attempt to scan 5 GHz channels (36–177) on 2.4 GHz-only hardware. Previously those scan attempts failed silently and wasted ~80 ms each per cycle; the node now skips channels > 14 when not running on a C5.

### T-Dongle C5
- Synced mesh WiFi init fix: `enterCoreMode()` and `enterNodeMode()` now use `WiFi.mode(WIFI_OFF) → WIFI_STA` (full deinit/reinit) instead of `WiFi.disconnect`. Matches the XIAO fix that restored Core/Node connectivity.
- Added `[CORE] RX CORE_REQUEST` diagnostic print in `jcmkOnRecv` and channel-verification prints in both enter functions.

---

## v1.3-beta (2026-02-23)

### New Features
- **WiGLE Upload History Tracking**: Web UI now displays upload statistics (new networks discovered, total networks) for uploaded files
- **Automatic Boot Upload with Quota Management**: Configurable `maxBootUploads` setting (default: 25) to control how many files upload automatically at boot
- **24-Hour History Caching**: Upload history API calls are cached for 24 hours to conserve WiGLE API quota (25 calls/day limit)
- **On-Demand History Refresh**: History automatically refreshes in web UI when cache expires (only when connected to home network)

### Improvements
- **Optimized Upload Performance**: Removed token pre-checks and reduced timeouts for faster batch uploads
- **Enhanced WiFi Stability**: Scanning now properly pauses when connected to home network to prevent connection drops
- **Web Server Startup Timing**: Web server now starts after WiGLE operations complete to avoid resource conflicts
- **Improved Configuration Management**: Added `maxBootUploads` and `speedUnits` configuration options
- **Better Status Display**: Config form in web UI now properly displays all saved values including WiGLE token

### Bug Fixes
- Fixed scanning interference causing 100% ping loss when connected to home WiFi
- Fixed web UI configuration display issues (all fields now populate correctly)
- Fixed chunked encoding errors in `/status.json` and `/files.json` endpoints
- Corrected WiGLE token display (now shows actual token instead of "(set)")
- Fixed JSON buffer overflow issues in files endpoint

### Technical Changes
- Increased JSON buffer for files endpoint from 4KB to 8KB to handle upload statistics
- Switched from HTTP/1.1 to HTTP/1.0 for WiGLE API compatibility
- Added proper `client.flush()` to ensure complete data transmission
- Reduced upload timeout from 60s to 25s for better reliability
- History parsing now uses incremental JSON parsing to reduce memory fragmentation

### Configuration
- New config option: `maxBootUploads` - Max CSV files to upload at boot (0-25, default: 25)
- Updated config option: `speedUnits` - Display speed in km/h or mph
- Config file now saves `maxBootUploads` setting to `/wardriver.cfg`

### Requirements
- **CRITICAL**: PSRAM must be enabled in Arduino IDE for reliable TLS/HTTPS uploads
  - ESP32-C5/C6: Use OPI PSRAM
  - ESP32-S3: Use QSPI PSRAM
- Arduino-ESP32 core v3.0.0 or later
- Updated library dependencies documented in README

### Known Issues
- ESP32-C5/C6 require PSRAM enabled or TLS connections will fail due to insufficient heap
- Initial boot may show "Failed to allocate dummy cacheline for PSRAM" warning (can be ignored)

### Migration Notes
- No breaking changes from v1.2
- Existing `/wardriver.cfg` files are compatible
- New `maxBootUploads` setting will default to 25 if not present in config

---

## v1.2 (Previous Release)
- Initial stable release with basic wardriving functionality
- SD card CSV logging
- Web UI for file management
- Manual WiGLE upload support
