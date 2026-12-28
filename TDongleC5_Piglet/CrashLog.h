#pragma once
#include <Arduino.h>
#include <SD.h>
#include <time.h>
#include "esp_attr.h"
#include "esp_core_dump.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include "esp_system.h"

enum CrashStage : uint8_t {
  CRASH_STAGE_BOOT,
  CRASH_STAGE_WIFI,
  CRASH_STAGE_CSV_CLEANUP,
  CRASH_STAGE_UPLOAD,
  CRASH_STAGE_OPEN_LOG,
  CRASH_STAGE_MESH_START,
  CRASH_STAGE_LOOP,
  CRASH_STAGE_DISPLAY,
  CRASH_STAGE_NETWORK,
  CRASH_STAGE_SCAN,
  CRASH_STAGE_IDLE,
  CRASH_STAGE_COUNT
};

static const char* const CRASH_STAGE_NAMES[CRASH_STAGE_COUNT] = {
  "boot", "wifi", "csv-cleanup", "upload", "open-log", "mesh-start", "loop", "display",
  "network", "scan", "idle"
};

struct CrashState {
  uint32_t magic;
  uint32_t boots;
  uint32_t uptimeMs;
  uint32_t utc;
  uint32_t freeHeap;
  uint32_t minHeap;
  uint32_t largestDma;
  uint32_t stage;
  uint32_t checksum;
};

static const uint32_t CRASH_STATE_MAGIC   = 0x50494731;
static const uint32_t CRASH_LOG_MAX_BYTES = 256UL * 1024UL;
static const uint8_t  CRASH_DUMP_SLOTS    = 10;
static const char*    CRASH_DIR          = "/crash";
static const char*    CRASH_LOG_PATH     = "/crash/crash.log";
static const char*    CRASH_LOG_OLD_PATH = "/crash/crash.old.log";

RTC_NOINIT_ATTR static CrashState crashState;
static CrashState crashPrev;
static bool       crashPrevValid = false;

static const char* crashResetReasonName(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON:    return "power-on-or-brownout";
    case ESP_RST_EXT:        return "external";
    case ESP_RST_SW:         return "software";
    case ESP_RST_PANIC:      return "panic";
    case ESP_RST_INT_WDT:    return "interrupt-watchdog";
    case ESP_RST_TASK_WDT:   return "task-watchdog";
    case ESP_RST_WDT:        return "other-watchdog";
    case ESP_RST_DEEPSLEEP:  return "deep-sleep";
    case ESP_RST_BROWNOUT:   return "brownout";
    case ESP_RST_USB:        return "usb";
    case ESP_RST_JTAG:       return "jtag";
    case ESP_RST_PWR_GLITCH: return "power-glitch";
    case ESP_RST_CPU_LOCKUP: return "cpu-lockup";
    case ESP_RST_SDIO:       return "sdio";
    case ESP_RST_EFUSE:      return "efuse";
    default:                 return "unknown";
  }
}

static bool crashResetWasCrash(esp_reset_reason_t reason) {
  return reason == ESP_RST_PANIC || reason == ESP_RST_INT_WDT || reason == ESP_RST_TASK_WDT ||
         reason == ESP_RST_WDT || reason == ESP_RST_CPU_LOCKUP;
}

static uint32_t crashChecksum(const CrashState& state) {
  const uint32_t* words = (const uint32_t*)&state;
  uint32_t sum = 0x9E3779B9;
  for (size_t i = 0; i < offsetof(CrashState, checksum) / sizeof(uint32_t); i++) {
    sum = ((sum << 5) | (sum >> 27)) ^ words[i];
  }
  return sum;
}

static void crashSampleSystem(CrashState& state) {
  time_t utc = time(nullptr);
  state.utc        = (utc > 1700000000) ? (uint32_t)utc : 0;
  state.freeHeap   = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  state.minHeap    = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
  state.largestDma = heap_caps_get_largest_free_block(MALLOC_CAP_DMA);
}

static void crashCommit(CrashState& next) {
  next.checksum = crashChecksum(next);
  vTaskSuspendAll();
  crashState = next;
  xTaskResumeAll();
}

static void crashLogStage(CrashStage stage) {
  CrashState next = crashState;
  next.stage    = stage;
  next.uptimeMs = millis();
  if (stage < CRASH_STAGE_LOOP) crashSampleSystem(next);
  crashCommit(next);
}

static void crashLogTick() {
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  CrashState next = crashState;
  next.stage     = CRASH_STAGE_LOOP;
  next.uptimeMs  = now;
  if (now - lastMs >= 250) {
    lastMs = now;
    crashSampleSystem(next);
  }
  crashCommit(next);
}

static void crashDumpPath(uint8_t slot, char* out, size_t outSize) {
  snprintf(out, outSize, "%s/dump_%02u.bin", CRASH_DIR, (unsigned)slot);
}

static bool crashSaveDump(char* pathOut, size_t pathSize) {
  size_t addr = 0, size = 0;
  if (esp_core_dump_image_get(&addr, &size) != ESP_OK) return false;

  uint8_t slot = 0;
  for (uint8_t i = 0; i < CRASH_DUMP_SLOTS; i++) {
    crashDumpPath(i, pathOut, pathSize);
    if (!SD.exists(pathOut)) { slot = i; break; }
  }
  crashDumpPath(slot, pathOut, pathSize);

  File out = SD.open(pathOut, FILE_WRITE);
  if (!out) return false;
  uint8_t buf[512];
  bool ok = true;
  for (size_t done = 0; ok && done < size; done += sizeof(buf)) {
    size_t n = min(sizeof(buf), size - done);
    ok = esp_flash_read(nullptr, buf, addr + done, n) == ESP_OK && out.write(buf, n) == n;
  }
  out.close();
  if (ok) {
    File check = SD.open(pathOut, FILE_READ);
    ok = check && check.size() == size;
    if (check) check.close();
  }
  if (!ok || esp_core_dump_image_erase() != ESP_OK) { SD.remove(pathOut); return false; }

  char nextPath[24];
  crashDumpPath((slot + 1) % CRASH_DUMP_SLOTS, nextPath, sizeof(nextPath));
  SD.remove(nextPath);
  return true;
}

static void crashPrintReset(Print& out, const char* firmware) {
  esp_reset_reason_t reason = esp_reset_reason();
  out.printf("boot=%lu fw=%s reset=%s(%d) rom=%d", (unsigned long)crashState.boots, firmware,
             crashResetReasonName(reason), (int)reason, (int)esp_rom_get_reset_reason(0));
  if (!crashPrevValid) {
    out.print(" | before: not available");
    return;
  }
  char utc[24] = "unknown";
  if (crashPrev.utc) {
    time_t t = crashPrev.utc;
    struct tm tmUtc;
    gmtime_r(&t, &tmUtc);
    strftime(utc, sizeof(utc), "%Y-%m-%dT%H:%M:%SZ", &tmUtc);
  }
  out.printf(" | before: utc=%s uptime_ms=%lu stage=%s heap=%lu heap_min=%lu dma_largest=%lu",
             utc, (unsigned long)crashPrev.uptimeMs,
             crashPrev.stage < CRASH_STAGE_COUNT ? CRASH_STAGE_NAMES[crashPrev.stage] : "?",
             (unsigned long)crashPrev.freeHeap, (unsigned long)crashPrev.minHeap,
             (unsigned long)crashPrev.largestDma);
}

static void crashPrintDump(Print& out) {
  out.print(crashResetWasCrash(esp_reset_reason()) ? " | crash:" : " | earlier-crash:");
  esp_core_dump_summary_t* summary = (esp_core_dump_summary_t*)calloc(1, sizeof(esp_core_dump_summary_t));
  if (summary && esp_core_dump_get_summary(summary) == ESP_OK) {
    out.printf(" task=%.16s pc=0x%08lx ra=0x%08lx cause=0x%lx addr=0x%08lx",
               summary->exc_task, (unsigned long)summary->exc_pc,
               (unsigned long)summary->ex_info.ra, (unsigned long)summary->ex_info.mcause,
               (unsigned long)summary->ex_info.mtval);
  }
  free(summary);
  char why[120] = "";
  if (esp_core_dump_get_panic_reason(why, sizeof(why)) == ESP_OK) out.printf(" why=\"%s\"", why);
}

static void crashLogBegin() {
  crashPrev      = crashState;
  crashPrevValid = crashPrev.magic == CRASH_STATE_MAGIC && crashPrev.checksum == crashChecksum(crashPrev);

  memset(&crashState, 0, sizeof(crashState));
  crashState.magic = CRASH_STATE_MAGIC;
  crashState.boots = crashPrevValid ? crashPrev.boots + 1 : 1;
  crashLogStage(CRASH_STAGE_BOOT);
}

static void crashLogWrite(bool sdReady, const char* firmware) {
  bool hasDump = esp_core_dump_image_check() == ESP_OK;

  Serial.print("[CRASH] ");
  crashPrintReset(Serial, firmware);
  if (hasDump) crashPrintDump(Serial);
  Serial.println();

  if (!sdReady) return;
  SD.mkdir(CRASH_DIR);

  File log = SD.open(CRASH_LOG_PATH, FILE_APPEND);
  if (log && log.size() > CRASH_LOG_MAX_BYTES) {
    log.close();
    SD.remove(CRASH_LOG_OLD_PATH);
    SD.rename(CRASH_LOG_PATH, CRASH_LOG_OLD_PATH);
    log = SD.open(CRASH_LOG_PATH, FILE_APPEND);
  }
  if (!log) return;

  crashPrintReset(log, firmware);
  if (hasDump) {
    crashPrintDump(log);
    log.flush();
    char path[24];
    log.printf(" dump=%s", crashSaveDump(path, sizeof(path)) ? path : "not-saved");
  }
  log.println();
  log.close();
}
