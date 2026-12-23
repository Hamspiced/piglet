/*
 * Piglet Wardriver -- Seeed XIAO ESP32-S3/C5/C6 (SSD1306 OLED + Web UI)
 *
 * WiFi scan (2.4GHz, plus 5GHz on the dual-band ESP32-C5) -> WiGLE-format
 * CSV on SD, GPS-tagged per row. Uploads pending CSVs to WiGLE, WDGoWars,
 * and/or Wardrift over HTTPS, whichever services have credentials
 * configured. Self-updates from GitHub Releases and can push firmware to
 * ESP-Now mesh nodes while acting as a mesh Core. Boots SoftAP (192.168.4.1)
 * for initial config / Web UI access if no home WiFi is configured or
 * reachable; otherwise connects STA, runs boot uploads, then wardrives.
 *
 * Pin mapping is board-specific and auto-detected by chip model at boot
 * (overridable via the `board` config key) -- see PinMapDefs.h.
 *
 * This is the primary multi-board sketch; TDongleC5_Piglet/ and
 * PigletNode/ are separate single-file ports for other hardware and do
 * not share code with this sketch.
 */

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <sys/time.h>
#include <esp_sleep.h>
#include "esp_heap_caps.h"
#include "mbedtls/platform.h"

#if defined(CONFIG_IDF_TARGET_ESP32S3)
  #include <driver/rtc_io.h>
#endif

#include "Globals.h"
#include "Config.h"
#include "GPS.h"
#include "SDUtils.h"
#include "Display.h"
#include "PigWorld.h"
#include "WiFiManager.h"
#include "Scanner.h"
#include "WigleUpload.h"
#include "UploadState.h"
#include "WebUI.h"
#include "MeshNode.h"
#include "WardriveGoBLE.h"
#include "FirmwareUpdate.h"

// -------- Battery Test --------
// Always compiled in; actually enabled/disabled at runtime via the
// `batteryTest` config key -- see battery_test.h.
#include "battery_test.h"

// ---------------- TLS memory (PSRAM) ----------------
// mbedTLS's own per-session buffers (TLS record read/write buffers, X.509
// cert parsing, ECDHE/RSA handshake scratch space) normally come from the
// same general internal-RAM pool that MALLOC_CAP_DMA is carved from -- the
// narrow region the hardware AES/crypto driver needs for its own small
// per-operation DMA descriptor, separate from this. Every TLS session's
// worth of mbedTLS buffers competing with that pool is exactly what causes
// the intermittent "esp-aes: Failed to allocate memory" connect failures
// already worked around elsewhere via retry loops (see logDmaHeap() in
// WigleUpload.cpp/FirmwareUpdate.cpp). Same fix already applied to
// ArduinoJson's allocations (see JsonPsramAllocator.h) -- redirecting
// mbedTLS's much larger buffers to PSRAM frees far more headroom in that
// pool. Falls back to internal RAM if PSRAM is briefly exhausted, so this
// can never turn a would-have-succeeded allocation into a failure.
static void* tlsCallocPsram(size_t n, size_t size) {
  void* p = heap_caps_calloc(n, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!p) p = heap_caps_calloc(n, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  return p;
}
static void tlsFreeAny(void* p) { heap_caps_free(p); }

// ---------------- Deep Sleep ----------------
static const uint32_t LONG_PRESS_MS = 2000;

static void enterDeepSleep() {
  Serial.println("[SLEEP] Long press detected – entering deep sleep...");

  // Flush & close the active CSV log
  closeLogFile();

  // Disconnect WiFi cleanly
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);

  // Show message on OLED
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(16, 24);
  display.print("Sleep...");
  display.display();
  delay(600);

  // Configure wake source (button press = LOW on INPUT_PULLUP)
  #if defined(CONFIG_IDF_TARGET_ESP32S3)
    rtc_gpio_pullup_en((gpio_num_t)pins.btn);
    rtc_gpio_pulldown_dis((gpio_num_t)pins.btn);
    esp_sleep_enable_ext0_wakeup((gpio_num_t)pins.btn, 0);  // wake on LOW
  #elif defined(CONFIG_IDF_TARGET_ESP32C6) || defined(CONFIG_IDF_TARGET_ESP32C5)
    esp_deep_sleep_enable_gpio_wakeup(1ULL << pins.btn, ESP_GPIO_WAKEUP_GPIO_LOW);
  #else
    esp_sleep_enable_ext0_wakeup((gpio_num_t)pins.btn, 0);  // fallback
  #endif

  // Turn off display
  display.ssd1306_command(SSD1306_DISPLAYOFF);

  Serial.println("[SLEEP] Goodnight.");
  Serial.flush();

  esp_deep_sleep_start();  // never returns – wake triggers reset
}

// ---------------- Button ----------------
static void onPageChange(uint8_t oldPage, uint8_t newPage) {
  if (newPage == 3) {
    Serial.println("[PAGE] Entered pause page -> scanning paused");
  } else if (oldPage == 3) {
    Serial.println("[PAGE] Left pause page -> scanning resumed");
  }

  // Clear status-page pause when leaving page 0
  if (oldPage == 0 && statusPagePaused) {
    statusPagePaused = false;
    Serial.println("[PAGE] Left status page -> status pause cleared");
  }

  // Entering pig page -> reset animation position
  if (newPage == 4) {
    pig.x = 0;
    pig.dx = 1;
    pig.phase = 0;
  }

  // Mesh node page lifecycle — always enter as Node; long-press activates Core.
  // Page 6 (PigWorld) is a passive companion page right after Mesh -- pages 5
  // and 6 together form one "mesh zone" so the session only tears down when
  // actually leaving both of them, not when hopping from 5 to 6 to view it.
  if (newPage == 5) enterNodeMode();
  bool leavingMeshZone = (oldPage == 5 || oldPage == 6) && (newPage != 5 && newPage != 6);
  if (leavingMeshZone) {
    if (meshCoreActive) exitCoreMode();
    else                exitNodeMode();
  }

  Serial.print("[PAGE] ");
  Serial.print(oldPage);
  Serial.print(" -> ");
  Serial.println(newPage);
}

static const uint32_t DOUBLE_PRESS_MS = 350;  // max gap between presses for double-press

// On XIAO ESP32-C5, the user button shares GPIO0 with the BOOT/flash-mode
// strapping pin. esptool's DTR/RTS auto-reset sequence (and some serial
// monitors re-opening the port right after upload) can produce a burst of
// transient low pulses on GPIO0 in the first moment loop() starts running.
// Without a guard, pollButton() would interpret each pulse as a real press
// and could walk currentPage all the way to the mesh node page on its own.
// Ignore all button input for a short settle window right after boot to
// absorb that noise; set once near the end of setup().
static const uint32_t BTN_BOOT_SETTLE_MS = 1500;
static uint32_t btnBootSettleUntilMs = 0;

static void pollButton() {
  static uint32_t lastDebounce = 0;
  static int lastState = HIGH;
  static bool latched = false;
  static uint32_t pressStartMs = 0;
  static bool longPressTriggered = false;

  // Multi-click detection -- sliding window: each new click only needs to
  // land within DOUBLE_PRESS_MS of the PREVIOUS click, not of the very first
  // one. Anchoring the window to the first click made a 3-tap trigger (e.g.
  // the pig page's sasquatch easter egg) much harder to land than a 2-tap
  // one, since all 3 taps had to fit inside one fixed window measured from
  // tap 1 -- a sliding window gives the same per-tap timing tolerance no
  // matter how many taps are in the sequence.
  static uint8_t  clickCount = 0;
  static uint32_t lastClickMs = 0;

  if (millis() < btnBootSettleUntilMs) return;

  int s = digitalRead(pins.btn);

  if (s != lastState) {
    lastDebounce = millis();
    lastState = s;
  }

  if ((millis() - lastDebounce) > 40) {
    if (s == LOW) {
      if (!latched) {
        pressStartMs = millis();
        longPressTriggered = false;
        latched = true;
      }
      // While held, check for long press
      if (latched && !longPressTriggered &&
          (millis() - pressStartMs >= LONG_PRESS_MS)) {
        longPressTriggered = true;
        clickCount = 0;  // cancel any pending click
        if (currentPage == 5) {
          // Mesh page: toggle Core / Node instead of sleeping
          if (meshCoreActive) {
            exitCoreMode();
            enterNodeMode();
          } else {
            exitNodeMode();
            enterCoreMode();
          }
        } else {
          enterDeepSleep();  // never returns
        }
      }
    } else {
      // Released
      if (latched && !longPressTriggered) {
        uint32_t now = millis();
        if (clickCount > 0 && (now - lastClickMs) > DOUBLE_PRESS_MS) {
          clickCount = 0;  // previous sequence timed out -- start a fresh one
        }
        clickCount++;
        lastClickMs = now;
      }
      latched = false;
      longPressTriggered = false;
    }
  }

  // Evaluate once the window has elapsed since the most recent click
  if (clickCount > 0 && (millis() - lastClickMs) > DOUBLE_PRESS_MS) {
    if (clickCount >= 3 && currentPage == 4) {
      sasquatchStart();
    } else if (clickCount == 2 && currentPage == 4) {
      pigTwerkStart();
    } else if (clickCount == 2 && currentPage == 6) {
      // Double press on the PigWorld companion page -> fireworks + happy hop
      pigWorldCelebrate();
    } else if (clickCount >= 2 && currentPage == 0) {
      // Double press on status page -> toggle scan pause
      statusPagePaused = !statusPagePaused;
      Serial.print("[BTN] Double press -> status page scan ");
      Serial.println(statusPagePaused ? "PAUSED" : "RESUMED");
    } else if (currentPage == 0 && fwDownloaded && !fwDownloading && !fwInstalling) {
      // Download finished, status page is showing "Restart to install" --
      // a single press restarts now. The actual install runs automatically
      // at next boot (see setup()), not here, so it never competes with
      // anything else for memory.
      Serial.println("[BTN] Press -> restarting to install firmware update");
      ESP.restart();
    } else if (currentPage == 0 && fwUpdateAvailable && !fwDownloading && !fwDownloaded && !fwInstalling) {
      // Status page is showing the "Firmware update available" banner.
      // Rather than download in-session, save the already-resolved asset
      // URL and reboot into a dedicated download-only boot mode (see
      // runFirmwareUpdateBootMode()) -- fwCheckForUpdate() already spent
      // this boot's pristine DMA-capable heap pool on the version check, so
      // any in-session download would inherit that already-degraded pool
      // no matter how long after boot it ran. A fresh boot gives the
      // download its own untouched pool instead.
      Serial.println("[BTN] Press -> saving pending update and rebooting into download mode");
      fwSavePendingDownload();
      display.clearDisplay();
      display.setTextColor(SSD1306_WHITE);
      display.setTextSize(1);
      display.setCursor(0, 20);
      display.println("Rebooting to");
      display.println("download update...");
      display.display();
      delay(500);
      ESP.restart();
    } else if (clickCount >= 2 && currentPage == 5) {
      // Double press on Mesh Node/Core page -> toggle the Wardrive Go BLE
      // bridge immediately (mesh mode is already active on this page) and
      // persist the setting, so it also auto-starts on this page after a
      // reboot -- same effect as flipping the Web UI toggle and saving.
      cfg.wardriveGoBridge = !cfg.wardriveGoBridge;
      saveConfigToSD();
      if (cfg.wardriveGoBridge) wardriveGoBleBegin(meshCoreActive);
      else                      wardriveGoBleSuspend();
      Serial.print("[BTN] Double press -> Wardrive Go bridge ");
      Serial.println(cfg.wardriveGoBridge ? "ENABLED" : "DISABLED");
    } else if (currentPage == 5 && meshCoreActive && coreUpdatePromptStatus().promptActive) {
      // "Update Nodes through Core?" prompt showing -- a press here confirms
      // it instead of cycling to the next page, since the prompt itself is
      // using this page's normal single-press action.
      coreUpdatePromptConfirm();
      Serial.println("[BTN] Press -> mesh update prompt confirmed");
    } else {
      // Single press -> cycle page (once, regardless of extra clicks)
      uint8_t oldPage = currentPage;
      currentPage = (currentPage + 1) % PAGE_COUNT;
      onPageChange(oldPage, currentPage);
    }
    clickCount = 0;
  }
}

// ================================================================
//  Dedicated download-only boot mode
//  Entered instead of the normal rest of setup()/loop() when a pending-
//  download marker is found on the SD card (saved by the status page's
//  button press -- see pollButton()). Skips fwCheckForUpdate(), GPS, the
//  normal boot-upload flow, mesh preload, and the normal Web UI entirely,
//  so the download's TLS session is the very first (and only) TLS
//  operation this boot performs, giving it the healthiest possible
//  MALLOC_CAP_DMA heap pool instead of inheriting whatever a Check-for-
//  Update call already left behind. Never returns: every path ends in
//  ESP.restart(), either into the newly installed firmware on success, or
//  back to a normal boot on failure/giving up.
// ================================================================
static void runFirmwareUpdateBootMode(bool lcdOk) {
  Serial.println("[BOOT] Pending download found -- entering dedicated download-only boot mode");

  // Each line gets its own fixed Y position (not chained println() calls)
  // and is truncated to what actually fits in 128px at text size 1 (21
  // chars) with wrap explicitly disabled -- fwDownloadStage in particular
  // can run well past that (e.g. "Waiting for memory to free up (29s)..."),
  // and letting it wrap pushed later lines down/off-screen and made the
  // whole layout look like it was overlapping.
  auto showMsg = [&](const String& l1, const String& l2 = "", const String& l3 = "") {
    if (!lcdOk) return;
    auto trunc = [](String s) -> String {
      if (s.length() > 21) s = s.substring(0, 21);
      return s;
    };
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setTextWrap(false);
    display.setCursor(0, 8);  display.print(trunc(l1));
    display.setCursor(0, 28); display.print(trunc(l2));
    display.setCursor(0, 48); display.print(trunc(l3));
    display.display();
  };

  showMsg("Connecting to WiFi", "for firmware update...");

  WiFi.mode(WIFI_STA);
  bool staOk = connectSTA(15000);
  if (!staOk) {
    Serial.println("[BOOT] Download mode: STA connect failed -- returning to normal boot");
    showMsg("WiFi connect failed.", "Returning to normal", "boot...");
    fwClearPendingDownload();
    delay(2000);
    ESP.restart();
  }

  if (!fwResumePendingDownload()) {
    Serial.println("[BOOT] Download mode: could not resume pending download -- returning to normal boot");
    fwClearPendingDownload();
    delay(1000);
    ESP.restart();
  }

  uint32_t lastDisp = 0;
  while (true) {
    fwDownloadTick();

    if (millis() - lastDisp > 300) {
      lastDisp = millis();
      String pct = "";
      if (fwDownloadTotalBytes > 0) {
        int p = (int)(((uint64_t)fwDownloadedBytes * 100) / fwDownloadTotalBytes);
        // Mirrors the Serial log's "Downloaded NN% (x / y bytes)" line, just
        // compacted to KB so it fits the screen.
        pct = String(p) + "%  " + String(fwDownloadedBytes / 1024) + "/" + String(fwDownloadTotalBytes / 1024) + "KB";
      }
      showMsg("Updating firmware...", fwDownloadStage, pct);
    }

    if (fwDownloaded) {
      Serial.println("[BOOT] Download mode: download complete -- installing");
      showMsg("Download complete.", "Installing...", "Do not power off.");
      // Clear the pending-download marker before attempting the install --
      // if the install itself fails or is interrupted, the normal boot's
      // own staged-install check (which deletes a bad file on failure)
      // takes over from here instead of this mode re-downloading from
      // scratch.
      fwClearPendingDownload();
      fwInstallFromSD();  // restarts on success; only returns on failure
      Serial.printf("[BOOT] Download mode: install failed: %s -- returning to normal boot\n", fwInstallError.c_str());
      showMsg("Install failed.", "Returning to normal", "boot...");
      delay(2000);
      ESP.restart();
    }

    if (!fwDownloading && fwDownloadError.length() > 0) {
      Serial.printf("[BOOT] Download mode: gave up -- %s -- returning to normal boot\n", fwDownloadError.c_str());
      showMsg("Update failed:", fwDownloadError, "Returning to normal boot");
      fwClearPendingDownload();
      delay(3000);
      ESP.restart();
    }

    delay(10);
  }
}

// ================================================================
//  Boot-time "update available" prompt
//  Shown immediately when fwCheckForUpdate() finds a newer release --
//  pauses the rest of the boot sequence (GPS init, boot uploads, Web UI
//  start, scanning) for a short window so someone standing at the device
//  can press the button right away to start the download, instead of
//  having to first find the status page once normal operation begins.
//  A press here does the same thing as the status page's single-press
//  action for this banner (see pollButton()): save the pending-download
//  marker and reboot into runFirmwareUpdateBootMode(). If the window
//  elapses with no press, the prompt is dismissed and the boot sequence
//  continues untouched -- fwUpdateAvailable stays true, so the status
//  page keeps showing the same banner for the rest of this session (see
//  drawPageStatus()).
// ================================================================
static const uint32_t FW_BOOT_PROMPT_MS = 10000;

static void waitForUpdatePromptOrTimeout(bool lcdOk) {
  if (pins.btn < 0) return;  // no button on this board -- nothing to wait on

  Serial.println("[BOOT] Firmware update available -- pausing boot for button press...");

  uint32_t start        = millis();
  int      lastRaw      = digitalRead(pins.btn);
  uint32_t lastChangeMs = start;
  uint32_t lastDrawnSec = 0xFFFFFFFF;  // force an immediate first draw

  while (millis() - start < FW_BOOT_PROMPT_MS) {
    uint32_t elapsed  = millis() - start;
    uint32_t secsLeft = (FW_BOOT_PROMPT_MS - elapsed + 999) / 1000;

    if (secsLeft != lastDrawnSec && lcdOk) {
      lastDrawnSec = secsLeft;
      display.clearDisplay();
      display.setTextColor(SSD1306_WHITE);
      display.setTextSize(2);
      display.setCursor(0, 0);
      display.print("Update!");
      display.setTextSize(1);
      display.drawFastHLine(0, OLED_YELLOW_H - 1, OLED_W, SSD1306_WHITE);
      display.setCursor(0, OLED_YELLOW_H + 2);
      display.print("New version: ");
      display.println(fwAvailableVersion);
      display.println();
      display.print("Press btn to dl (");
      display.print(secsLeft);
      display.println("s)");
      display.display();
    }

    int raw = digitalRead(pins.btn);
    if (raw != lastRaw) {
      lastRaw      = raw;
      lastChangeMs = millis();
    } else if (raw == LOW && (millis() - lastChangeMs) > 40) {
      // Debounced press -- same action as the status page's single-press
      // handler for this banner (see pollButton()).
      Serial.println("[BOOT] Button pressed during update prompt -- saving pending download and rebooting");
      fwSavePendingDownload();
      if (lcdOk) {
        display.clearDisplay();
        display.setTextColor(SSD1306_WHITE);
        display.setTextSize(1);
        display.setCursor(0, 20);
        display.println("Rebooting to");
        display.println("download update...");
        display.display();
      }
      delay(500);
      ESP.restart();
    }

    delay(10);
  }

  Serial.println("[BOOT] Update prompt timed out -- continuing normal boot");
}

// ================================================================
//  Core-boot "entering Core mode" window
//  Shown only when meshModeOnBoot=Core AND the boot-time STA connection to
//  the home network succeeded. A Core-only board is about to go fully
//  headless into ESP-Now (STA torn down, Web UI unreachable) right after
//  this -- this window gives an operator a chance to reach the Web UI
//  (already running at this point, over the home network) before that
//  happens. Counts down CORE_BOOT_CONNECT_MS; the instant handleRoot()
//  serves a request (see webUiClientSeen, set in WebUI.cpp), the countdown
//  is abandoned and this returns false -- Core auto-start is skipped for
//  the rest of this boot, and normal operation continues instead, so an
//  operator can use the Web UI's existing Mesh-Mode-on-Boot dropdown or
//  Delete All button without anything new having to be built for that.
//  Returns true if the window elapsed with no request observed, meaning
//  the caller should proceed into Core mode exactly as before.
// ================================================================
static const uint32_t CORE_BOOT_CONNECT_MS = 20000;

static bool waitForCoreBootWindowOrTimeout(bool lcdOk) {
  Serial.println("[BOOT] Core mode: 20s window to reach Web UI before going headless...");
  webUiClientSeen = false;

  uint32_t start        = millis();
  uint32_t lastDrawnSec = 0xFFFFFFFF;  // force an immediate first draw

  while (millis() - start < CORE_BOOT_CONNECT_MS) {
    server.handleClient();  // Web UI is already running -- actually serve requests here

    if (webUiClientSeen) {
      Serial.println("[BOOT] Web UI accessed during Core connect window -- cancelling Core auto-start");
      if (lcdOk) {
        display.clearDisplay();
        display.setTextColor(SSD1306_WHITE);
        display.setTextSize(2);
        display.setCursor(0, 0);
        display.print("Core Mode");
        display.setTextSize(1);
        display.drawFastHLine(0, OLED_YELLOW_H - 1, OLED_W, SSD1306_WHITE);
        display.setCursor(0, OLED_YELLOW_H + 2);
        display.println("Web UI active --");
        display.println("Core on hold.");
        display.println();
        display.println("Change Mesh Mode or");
        display.println("Delete All in Web UI,");
        display.println("or reboot to retry.");
        display.display();
      }
      return false;
    }

    uint32_t elapsed  = millis() - start;
    uint32_t secsLeft = (CORE_BOOT_CONNECT_MS - elapsed + 999) / 1000;

    if (secsLeft != lastDrawnSec && lcdOk) {
      lastDrawnSec = secsLeft;
      display.clearDisplay();
      display.setTextColor(SSD1306_WHITE);
      display.setTextSize(2);
      display.setCursor(0, 0);
      display.print("Core Mode");
      display.setTextSize(1);
      display.drawFastHLine(0, OLED_YELLOW_H - 1, OLED_W, SSD1306_WHITE);
      display.setCursor(0, OLED_YELLOW_H + 2);
      display.print("Entering in ");
      display.print(secsLeft);
      display.println("s");
      display.println();
      display.println("Web UI reachable at:");
      display.println(WiFi.localIP());
      display.display();
    }

    delay(10);
  }

  Serial.println("[BOOT] Core connect window elapsed -- proceeding to Core mode");
  return true;
}

// ================================================================
//  setup()
// ================================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.printf("[BOOT] Reset reason: %d\n", (int)esp_reset_reason());

  // Must happen before anything touches TLS (fwCheckForUpdate(), any
  // upload/test-key call, etc.) and must only ever be set once per boot.
  if (psramFound()) {
    mbedtls_platform_set_calloc_free(tlsCallocPsram, tlsFreeAny);
    Serial.println("[BOOT] mbedTLS allocations -> PSRAM");
  }

  esp_sleep_wakeup_cause_t wakeup = esp_sleep_get_wakeup_cause();
  if (wakeup == ESP_SLEEP_WAKEUP_EXT0 || wakeup == ESP_SLEEP_WAKEUP_GPIO) {
    Serial.println("[BOOT] Woke from deep sleep (button press)");
  }

  networksFound2G = 0;
  networksFound5G = 0;

  // --- Bootstrap pins by chip so we can bring up SD and read config ---
  pins = detectPinsByChip();
  Serial.print("[PINS] Bootstrap (chip-detected) pinmap: ");
  Serial.println(pins.name);

  Serial.println();
  Serial.println("=== Piglet Wardriver Boot ===");

  // =========================
  // Phase 1: SD bring-up using bootstrap pins (chip-detected)
  // =========================
  bool cfgLoaded = false;

  Serial.println("[SD] Initializing SPI + SD (bootstrap pins)...");
  Serial.print("[SD] SPI pins SCK=");
  Serial.print(pins.sd_sck);
  Serial.print(" MISO=");
  Serial.print(pins.sd_miso);
  Serial.print(" MOSI=");
  Serial.print(pins.sd_mosi);
  Serial.print(" CS=");
  Serial.println(pins.sd_cs);

  SPI.begin(pins.sd_sck, pins.sd_miso, pins.sd_mosi, pins.sd_cs);

  // Negotiate the fastest working SD clock (descending ladder, capped by
  // cfg.sdMaxSpiHz) instead of a fixed speed.
  sdOk = sdBeginBestClock(pins.sd_cs);

  Serial.print("[SD] SD.begin (bootstrap pins): ");
  Serial.println(sdOk ? "OK" : "FAIL");

  // Attempt to load config if SD came up on bootstrap pins
  if (sdOk) {
    cfgLoaded = loadConfigFromSD();
    Serial.print("[CFG] Import (bootstrap pins): ");
    Serial.println(cfgLoaded ? "OK" : "SKIPPED/FAIL");
  } else {
    Serial.println("[CFG] Import skipped (bootstrap SD FAIL)");
  }

  // =========================
  // Phase 2: Select FINAL pins from config + chip detect
  // =========================
  PinMap finalPins = pickPinsFromConfig();

  Serial.print("[PINS] Config board=");
  Serial.print(cfg.board);
  Serial.print(" -> final pinmap: ");
  Serial.println(finalPins.name);

  // Did anything relevant change?
  bool pinsChanged =
    (finalPins.sd_cs   != pins.sd_cs)   ||
    (finalPins.sd_sck  != pins.sd_sck)  ||
    (finalPins.sd_miso != pins.sd_miso) ||
    (finalPins.sd_mosi != pins.sd_mosi) ||
    (finalPins.sda     != pins.sda)     ||
    (finalPins.scl     != pins.scl)     ||
    (finalPins.gps_rx  != pins.gps_rx)  ||
    (finalPins.gps_tx  != pins.gps_tx)  ||
    (finalPins.btn     != pins.btn);

  // Commit final pins now
  pins = finalPins;

  if (pinsChanged || !sdOk) {
    Serial.println("[SD] (Re)initializing SPI + SD on FINAL pins...");

    SPI.begin(pins.sd_sck, pins.sd_miso, pins.sd_mosi, pins.sd_cs);

    sdOk = sdBeginBestClock(pins.sd_cs);

    Serial.print("[SD] SD.begin (final pins): ");
    Serial.println(sdOk ? "OK" : "FAIL");
  }

  // If SD is OK NOW but we couldn't load config earlier, load it now
  if (sdOk && !cfgLoaded) {
    cfgLoaded = loadConfigFromSD();
    Serial.print("[CFG] Import (final pins): ");
    Serial.println(cfgLoaded ? "OK" : "SKIPPED/FAIL");

    // Config might change cfg.board; re-pick pins if needed
    PinMap cfgPins = pickPinsFromConfig();
    bool pinsChangedAgain =
      (cfgPins.sd_cs   != pins.sd_cs)   ||
      (cfgPins.sd_sck  != pins.sd_sck)  ||
      (cfgPins.sd_miso != pins.sd_miso) ||
      (cfgPins.sd_mosi != pins.sd_mosi) ||
      (cfgPins.sda     != pins.sda)     ||
      (cfgPins.scl     != pins.scl)     ||
      (cfgPins.gps_rx  != pins.gps_rx)  ||
      (cfgPins.gps_tx  != pins.gps_tx)  ||
      (cfgPins.btn     != pins.btn);

    if (pinsChangedAgain) {
      Serial.print("[PINS] Config load changed pinmap -> ");
      Serial.println(cfgPins.name);

      pins = cfgPins;

      Serial.println("[SD] Re-init SPI + SD after config pinmap change...");
      SPI.begin(pins.sd_sck, pins.sd_miso, pins.sd_mosi, pins.sd_cs);

      sdOk = sdBeginBestClock(pins.sd_cs);

      Serial.print("[SD] SD.begin (post-config pins): ");
      Serial.println(sdOk ? "OK" : "FAIL");
    }
  }

  // Mesh Core OTA images: load once now (PSRAM-resident) so that entering
  // Core mode later via long-press -- with no reboot in between -- already
  // has whatever /Firmware/*.ota.bin images are on the card ready to push.
  coreOtaPreload();

  // =========================
  // Phase 3: Init Button + OLED + GPS using FINAL pins
  // =========================
  if (pins.btn >= 0) pinMode(pins.btn, INPUT_PULLUP);
  Serial.print("[BTN] Init");
  if (pins.btn >= 0) { Serial.print(" OK (GPIO "); Serial.print(pins.btn); Serial.print(", INPUT_PULLUP)"); }
  else Serial.print(" skipped (btn=-1, no button on this board)");
  Serial.println();

  // I2C OLED (final pins)
  Serial.println("[LCD] Initializing I2C + SSD1306 (final pins)...");
  pinMode(pins.sda, INPUT_PULLUP);
  pinMode(pins.scl, INPUT_PULLUP);
  delay(50);

  Wire.begin(pins.sda, pins.scl);
  Serial.print("[I2C] SDA="); Serial.print(pins.sda);
  Serial.print(" SCL="); Serial.println(pins.scl);
  Serial.print("[I2C] SDA level="); Serial.print(digitalRead(pins.sda));
  Serial.print(" SCL level="); Serial.println(digitalRead(pins.scl));
  Wire.setClock(100000);

  bool lcdOk = false;
  lcdOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (!lcdOk) {
    Serial.println("[LCD] 0x3C failed, trying 0x3D...");
    lcdOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  }

  if (lcdOk) {
    Serial.println("[LCD] SSD1306 init OK");
    display.setRotation(cfg.rotateScreen180 ? 2 : 0);
    showSplashScreen();
  } else {
    Serial.println("[LCD] SSD1306 init FAIL at 0x3C and 0x3D");
  }

  // Dedicated download-only boot mode: the status page's button press now
  // saves the resolved asset URL and reboots instead of downloading
  // in-session (see pollButton()), so this check must run before anything
  // else gets a chance to use TLS (including the normal fwCheckForUpdate()
  // call further down). Never returns if taken.
  if (fwHasPendingDownload()) {
    runFirmwareUpdateBootMode(lcdOk);
  }

  // Resume an on-device firmware update staged by a previous session: the
  // "Download & Install" on-device flow (status page button press) writes
  // this board's own release asset to /Firmware/ and asks the user to
  // restart rather than installing immediately, so the install itself never
  // competes with anything else for memory -- see drawPageStatus()/
  // pollButton() for the download/restart side of this flow. fwInstallFromSD()
  // normally requires fwDownloaded to already be true (set by this session's
  // own download); after a fresh boot that in-RAM flag is gone, so set it
  // here once the file's presence on SD is confirmed. A failed install
  // (corrupt/partial file) deletes it so a bad image can't block every boot.
  if (sdOk && SD.exists(fwOwnAssetPath())) {
    Serial.println("[BOOT] Staged firmware update found -- installing...");
    if (lcdOk) {
      display.clearDisplay();
      display.setTextColor(SSD1306_WHITE);
      display.setTextSize(1);
      display.setCursor(0, 20);
      display.println("Installing firmware");
      display.println("update...");
      display.println();
      display.println("Do not power off.");
      display.display();
    }
    fwDownloaded = true;
    if (!fwInstallFromSD()) {
      // fwInstallFromSD() only returns on failure -- success calls
      // ESP.restart() internally and never comes back here.
      Serial.printf("[BOOT] Staged firmware install failed: %s -- removing file\n", fwInstallError.c_str());
      SD.remove(fwOwnAssetPath());
      fwDownloaded = false;
    }
  }

  // GPS UART (final pins)
  Serial.println("[GPS] Initializing UART...");
  Serial.print("[GPS] Pins RX=");
  Serial.print(pins.gps_rx);
  Serial.print(" TX=");
  Serial.print(pins.gps_tx);
  Serial.print(" Baud=");
  Serial.println(cfg.gpsBaud);

  GPSSerial.setRxBufferSize(512);  // 512 bytes ≈ 530 ms at 9600 baud; avoids overflow during WiFi scans
  GPSSerial.begin(cfg.gpsBaud, SERIAL_8N1, pins.gps_rx, pins.gps_tx);
  Serial.println("[GPS] UART started");

  // GPS connection check — wait up to 2 s for any bytes from the module.
  // Diagnosis key:
  //   chars=0            -> RX not connected (check GPS TX wire)
  //   chars>0, failed>0  -> baud rate mismatch or signal noise
  //   chars>0, failed=0  -> UART wired correctly; fix comes once outside with signal
  {
    Serial.println("[GPS] Checking wiring...");
    uint32_t gpsCheckEnd = millis() + 2000;
    while (millis() < gpsCheckEnd) {
      while (GPSSerial.available()) gps.encode(GPSSerial.read());
      delay(10);
    }
    uint32_t chars     = gps.charsProcessed();
    uint32_t sentences = gps.passedChecksum();
    uint32_t failed    = gps.failedChecksum();
    if (chars == 0) {
      Serial.printf("[GPS] WARNING: No data on RX=GPIO%d\n"
                    "[GPS]   -> Check GPS TX wire is on GPIO%d\n"
                    "[GPS]   -> Check GPS module is powered (3.3V on QWIIC)\n",
                    pins.gps_rx, pins.gps_rx);
    } else if (failed > sentences) {
      Serial.printf("[GPS] Data on RX but high checksum errors (chars=%lu ok=%lu fail=%lu)\n"
                    "[GPS]   -> Likely wrong baud rate (currently %lu) or signal noise\n",
                    chars, sentences, failed, (unsigned long)cfg.gpsBaud);
    } else {
      Serial.printf("[GPS] UART OK — chars=%lu sentences=%lu failed=%lu\n",
                    chars, sentences, failed);
    }
  }

  // WiFi setup: mesh boot with a home network connects STA first for auto-upload,
  // then hands off to mesh. Mesh boot with no home network skips STA/AP entirely.
  // Normal wardriving boot tries STA and falls back to AP.
  WiFi.mode(WIFI_STA);
  bool staOk = false;
  {
    String mm = cfg.meshModeOnBoot; mm.toLowerCase();
    bool coreBoot    = (mm == "core");
    bool nodeBoot    = (mm == "node");
    bool hasHomeSsid = (cfg.homeSsid.length() > 0);

    if (nodeBoot) {
      // Node mode always skips STA/AP — go straight to mesh.
      Serial.println("[BOOT] meshModeOnBoot=node — skipping STA/AP");
    } else if (coreBoot && !hasHomeSsid) {
      // Core with no home network — skip STA/AP, go straight to mesh.
      Serial.println("[BOOT] meshModeOnBoot=core, no homeSsid — skipping STA/AP");
    } else {
      staOk = connectSTA(12000);
      if (!staOk) {
        WiFi.setAutoReconnect(false);
        WiFi.persistent(false);
        WiFi.disconnect(true, true);
        delay(100);
        if (!coreBoot) {
          // Normal wardriving: fall back to AP for web UI access.
          startAP();
        } else {
          // Core boot: STA failed, skip AP — proceed to mesh mode.
          Serial.println("[BOOT] meshModeOnBoot=core, STA failed — skipping AP");
        }
      }
    }
  }

  lastStaStatus = WiFi.status();

  // Self-update check: boot-only, separate from the mid-drive "home network
  // seen" auto-upload path (checkHomeNetworkReturn() in WiFiManager.cpp).
  // Silent/non-fatal if offline -- never delays the boot-upload block below.
  if (staOk) {
    fwCheckForUpdate();
    // Measures the heap state left behind once fwCheckForUpdate()'s locals
    // (its TLS session + response buffer) have fully destructed -- this is
    // exactly the state the first subsequent web request will contend with,
    // so it directly tests whether that check is what starves it. Also
    // tracks the MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT pool specifically --
    // this is the exact capability set FreeRTOS's own allocator (pvPortMalloc,
    // which backs xQueueCreateMutex) requires, and a prior crash happened
    // with a large MALLOC_CAP_INTERNAL-only largest-block still reported
    // available, suggesting the two pools may diverge on this chip.
    Serial.printf("[FWUPD] Post-check heap: free=%u largestBlock=%u largestBlock8bit=%u\n",
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
                  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));

    if (fwUpdateAvailable) {
      waitForUpdatePromptOrTimeout(lcdOk);
    }
  }

  // Boot upload: WDGoWars first (if key set), then WiGLE (if token set),
  // then move files. Requires STA connection and SD card.
  {
    bool hasWigle = cfg.wigleBasicToken.length() > 0;
    bool hasWdg   = cfg.wdgwarsApiKey.length()   > 0;

    if (staOk && sdOk && (hasWigle || hasWdg)) {
      Serial.print("[UPLOAD] STA connected. Services: ");
      if (hasWdg)   Serial.print("WDGoWars ");
      if (hasWigle) Serial.print("WiGLE ");
      Serial.println();
      Serial.printf("[HEAP] Free: %d bytes\n", ESP.getFreeHeap());

      if (cfg.maxBootUploads != 0) {
        // -1 = no limit, positive = capped; pass directly (uploadAllCsvsToWigle treats -1 as unlimited)
        int limit = cfg.maxBootUploads;  // -1 or positive
        if (limit == -1)
          Serial.println("[UPLOAD] Auto-uploading ALL CSVs (no limit)...");
        else
          Serial.printf("[UPLOAD] Auto-uploading CSVs (max %d)...\n", limit);

      uint32_t uploaded = uploadAllPending(limit);
        Serial.printf("[UPLOAD] Done: %d files moved\n", uploaded);
        Serial.printf("[UPLOAD] Post-upload heap: free=%u largestBlock=%u largestBlock8bit=%u\n",
                      (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                      (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
                      (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));

      } else {
        Serial.println("[UPLOAD] Auto-upload disabled (maxBootUploads=0). Use web UI.");
      }
    } else {
      Serial.println("[UPLOAD] Upload not attempted (STA/SD not ready or no tokens set).");
    }
  }

  // Auto-start wardriving: if enabled, drop the STA link after uploads so
  // scanning begins immediately. shouldPauseScanning() returns true while
  // WL_CONNECTED, so without this the device waits for STA to time out.
  // Skipped when meshModeOnBoot is set (mesh mode handles its own teardown).
  {
    String mm = cfg.meshModeOnBoot; mm.toLowerCase();
    bool meshBoot = (mm == "core" || mm == "node");
    if (cfg.autoStartAfterUpload && staOk && !meshBoot) {
      Serial.println("[BOOT] autoStartAfterUpload: disconnecting STA — wardriving begins now");
      WiFi.setAutoReconnect(false);
      WiFi.persistent(false);
      WiFi.disconnect(true, false);  // eraseap=false keeps NVS credentials
      delay(100);
      WiFi.mode(WIFI_STA);           // idle STA ready for scanning
      staOk = false;                 // suppress STA IP print below
      scanningEnabled = true;
    }
  }

  // Now start web server after WiGLE operations are complete
  startWebServer();

  if (staOk) {
    Serial.print("[WEB] STA IP: ");
    Serial.println(WiFi.localIP());
  } else if (apWindowActive) {
    Serial.print("[WEB] AP IP: ");
    Serial.println(WiFi.softAPIP());
    Serial.println("[WEB] AP UI: http://192.168.4.1/");
  }

  // Purge any header-only CSVs left over from previous sessions, and drop
  // any per-file upload-ledger entries for files no longer in /logs.
  if (sdOk) {
    Serial.println("[SD] Cleaning up empty CSVs...");
    deleteEmptyCsvs();
    pruneUploadState();
  }

  // Create a fresh log for this run
  if (sdOk) {
    bool lfOk = openLogFile();
    Serial.print("[SD] Log file create: ");
    Serial.println(lfOk ? "OK" : "FAIL");
  } else {
    Serial.println("[SD] Log file create skipped (SD FAIL).");
  }

  // Battery test (configurable)
  if (sdOk && cfg.batteryTest) {
    batteryTestInit();
    Serial.println("[BATT] Battery test enabled");
  }

  // Auto-start mesh mode if meshModeOnBoot=Core|Node.
  // Core mode: STA was used for upload above and must be torn down so
  // ESP-Now can start cleanly on the admin channel without interference.
  // Node mode: STA was already skipped.
  {
    String mm = cfg.meshModeOnBoot;
    mm.toLowerCase();
    if (mm == "node") {
      Serial.println("[BOOT] meshModeOnBoot=Node — entering Mesh Node mode");
      currentPage = 5;  // mesh page on XIAO
      enterNodeMode();
    } else if (mm == "core") {
      // Give an operator a reachable window before this board goes fully
      // headless into ESP-Now Core mode (STA torn down below, Web UI no
      // longer reachable) -- only possible if STA actually connected to the
      // home network above. If the Web UI is accessed during that window,
      // Core auto-start is skipped entirely for this boot; the existing Web
      // UI already has what's needed from there (Mesh Mode on Boot dropdown
      // + Save & Reboot, Delete All), so nothing new is built for that.
      bool proceedToCore = !staOk || waitForCoreBootWindowOrTimeout(lcdOk);

      if (proceedToCore) {
        // Tear down STA cleanly before entering Core — the STA connection
        // (if any) was only needed for auto-upload and must not remain active
        // or ESP-Now channel control will conflict with the STA home channel.
        if (WiFi.status() == WL_CONNECTED || WiFi.getMode() != WIFI_OFF) {
          Serial.println("[BOOT] Tearing down STA before Core mode");
          WiFi.disconnect(true, true);
          WiFi.mode(WIFI_OFF);
          delay(150);
        }
        Serial.println("[BOOT] meshModeOnBoot=Core — entering Mesh Core mode");
        currentPage = 5;
        enterCoreMode();
      } else {
        Serial.println("[BOOT] Core auto-start cancelled -- Web UI was accessed during the connect window");
      }
    }
  }

  updateOLED(0);

  // Arm the button boot-settle guard now, right as loop() is about to start —
  // this is when any lingering post-flash GPIO0 noise would otherwise be
  // misread as real button presses (see pollButton()).
  btnBootSettleUntilMs = millis() + BTN_BOOT_SETTLE_MS;

  Serial.println("=== Boot complete ===");
}

// ================================================================
//  loop()
// ================================================================
void loop() {
  // Web server
  server.handleClient();

  // Track AP client presence and enforce AP window. The window does NOT
  // auto-extend on connect; the user must click "Stay" in the WebUI prompt
  // to push it out to the 5 min budget.
  if (apWindowActive && WiFi.getMode() == WIFI_AP_STA) {
    if (WiFi.softAPgetStationNum() > 0) {
      if (!apClientSeen) {
        Serial.println("[WIFI] AP client connected");
        apClientSeen = true;
      }
    }
  }
  stopAPIfAllowed();

  // GPS parsing
  while (GPSSerial.available()) gps.encode(GPSSerial.read());

  bool prevFix = gpsHasFix;
  gpsHasFix = gps.location.isValid() && gps.location.age() < 2000;

  if (gpsHasFix != prevFix) {
    Serial.print("[GPS] Fix state changed -> ");
    Serial.println(gpsHasFix ? "LOCKED" : "NO FIX");
    if (gpsHasFix) {
      Serial.print("[GPS] Lat=");
      Serial.print(gps.location.lat(), 6);
      Serial.print(" Lon=");
      Serial.println(gps.location.lng(), 6);
    }
  }

  // Update last-known-good position every loop — decoupled from scan results
  // so it stays current even when no networks are found.
  // Quality gate: HDOP ≤ 10 and ≥ 3 satellites guards against brief bad fixes
  // (e.g. re-acquisition after a tunnel) overwriting a good cached position.
  if (gpsHasFix) {
    float hdop = gps.hdop.isValid()       ? gps.hdop.hdop()           : 99.0f;
    int   sats = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;
    if (hdop <= 10.0f && sats >= 3 && gpsCoordIsValid(gps.location.lat(), gps.location.lng())) {
      lastLat        = gps.location.lat();
      lastLon        = gps.location.lng();
      lastAlt        = gps.altitude.isValid() ? gps.altitude.meters() : 0.0;
      lastAcc        = hdop;
      lastGpsValid   = true;
      lastGpsValidMs = millis();
    }
  }

  // GPS health log every 10 s until fix acquired. Skipped during a firmware
  // download: each burst of Serial.printf() over the native USB-Serial/JTAG
  // CDC interface measurably dipped MALLOC_CAP_DMA largest-free-block in
  // field testing (the USB peripheral's own internal buffers compete for
  // the same DMA-capable heap pool TLS needs), right when that pool is
  // already under the most pressure.
  if (!gpsHasFix && !fwDownloading) {
    static uint32_t lastGpsDiagMs = 0;
    if (millis() - lastGpsDiagMs >= 10000) {
      lastGpsDiagMs = millis();
      uint32_t chars  = gps.charsProcessed();
      uint32_t ok     = gps.passedChecksum();
      uint32_t failed = gps.failedChecksum();
      int      sats   = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;
      Serial.printf("[GPS] chars=%lu ok=%lu fail=%lu sats=%d fix=NO\n",
                    chars, ok, failed, sats);
      if (chars == 0)
        Serial.printf("[GPS]   No data — RX=GPIO%d not receiving. Check GPS TX wire.\n",
                      pins.gps_rx);
      else if (failed > ok)
        Serial.printf("[GPS]   Checksum errors dominate — check baud rate (%lu bps)\n",
                      (unsigned long)cfg.gpsBaud);
    }
  }

  float speedKmph = gps.speed.isValid() ? gps.speed.kmph() : 0.0f;

  // Feed heading smoothing buffer when course is valid and we're moving enough
  if (gpsHasFix &&
      gps.course.isValid() &&
      gps.course.age() < 2000 &&
      gps.speed.isValid() &&
      gps.speed.kmph() >= HEADING_MIN_SPEED_KMPH) {
    headingFeed(gps.course.deg());
  }

  // Apply display units preference
  float speedDisplay = speedKmph;
  const char* speedUnitLabel = "km/h";
  if (cfg.speedUnits == "mph") {
    speedDisplay = speedKmph * 0.621371f;
    speedUnitLabel = "mph";
  }

  static bool timeSet = false;
  if (!timeSet &&
      gps.date.isValid() && gps.time.isValid() &&
      gps.date.age() < 5000 && gps.time.age() < 5000) {

    struct tm t {};
    t.tm_year = gps.date.year() - 1900;
    t.tm_mon  = gps.date.month() - 1;
    t.tm_mday = gps.date.day();
    t.tm_hour = gps.time.hour();
    t.tm_min  = gps.time.minute();
    t.tm_sec  = gps.time.second();

    time_t epoch = makeUtcEpochFromTm(&t);
    struct timeval now = { .tv_sec = epoch, .tv_usec = 0 };
    settimeofday(&now, nullptr);

    timeSet = true;
    Serial.println("[TIME] System time set from GPS (UTC)");
  }

  // Button
  pollButton();

  // OLED refresh
  static uint32_t lastOled = 0;
  if (currentPage == 4) {
    // Pig page: animation runs at its own framerate (~90ms)
    pigAnimTick();
  } else if (currentPage == 6) {
    // PigWorld companion page: self-paced to 20 fps; pushes its own frame
    if (pigWorldTick()) display.display();
  } else if (millis() - lastOled > 500) {
    lastOled = millis();
    updateOLED(speedDisplay);  // also dispatches page 5 (mesh node)
  }

  // Skip STA transition handler in mesh mode — it calls WiFi.disconnect(wifioff=true)
  // which stops the WiFi driver and deinits ESP-Now.
  if (!meshNodeActive && !meshCoreActive) {
    handleStaTransitions();
    checkHomeNetworkReturn();
  }

  // Drive an in-progress firmware download one bounded step at a time. A
  // no-op unless the Web UI's "Download & Install Firmware" modal has
  // started a transfer.
  fwDownloadTick();

  // Scanning – page-aware logic
  // Mesh node page (and its PigWorld companion page, 6) handles its own
  // scan via nodeModeTick()/coreModeTick(); skip normal path. The mesh
  // session must keep ticking while page 6 is on screen too, or it would
  // stop processing ESP-Now traffic/heartbeats/timeouts despite still
  // being "active" per onPageChange()'s mesh-zone handling above.
  if (currentPage == 5 || currentPage == 6) {
    if (meshCoreActive) coreModeTick();
    else                nodeModeTick();
  } else {
    autoPaused = shouldPauseScanning();
    wifi_mode_t m = WiFi.getMode();
    bool apActive = (m == WIFI_AP || m == WIFI_AP_STA);

    bool allowScan;
    if (fwDownloading) {
      // A firmware download is actively holding a TLS session open --
      // fully stop scanning (overriding even a user scan override) rather
      // than just throttling it, so the radio and heap aren't also
      // servicing scan traffic while the download's TLS session needs
      // every spare byte of the DMA-capable heap pool.
      allowScan = false;
    } else if (currentPage == 3) {
      // Pause page: always stop scanning
      allowScan = false;
    } else if (currentPage == 0) {
      // Status page: respect AP/STA pause + double-press pause
      allowScan = scanningEnabled && sdOk && !statusPagePaused &&
                  !apActive && (userScanOverride || !autoPaused);
    } else {
      // Pages 1 (networks), 2 (nav), 4 (pig): respect AP/STA pause
      allowScan = scanningEnabled && sdOk && !apActive && (userScanOverride || !autoPaused);
    }
    allowScanForOled = allowScan;

    if (allowScan) {
      doScanOnce();
    }
  }

  // Battery test tick -- no-op unless cfg.batteryTest enabled it in setup()
  batteryTestTick();

  delay(10);
}
