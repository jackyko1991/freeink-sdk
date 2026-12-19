#include "UsbMassStorage.h"

#if FREEINK_CAP_USB_MSC

#include <Arduino.h>
#include <USB.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <atomic>
#include <cstring>

#include "esp32-hal-tinyusb.h"

extern "C" bool tud_suspended(void);
extern "C" bool tud_disconnect(void);

// TinyUSB MSC device callbacks, implemented here instead of through arduino's
// USBMSC class (which this replaces; nothing else may link USBMSC). Compared
// with USBMSC this:
//   * reports one LUN (USBMSC answers GET_MAX_LUN with the LUN *count*, so the
//     host also probes an empty second disk),
//   * answers SYNCHRONIZE CACHE (USBMSC fails it) and reports "medium not
//     present" properly while the card is not shown,
//   * overlaps card access with USB transfer: a background read-ahead keeps
//     the next 16 KB ready while the host receives the current block, and
//     consecutive host writes are gathered and put on the card by a writer
//     task while the next block arrives. Buffered writes are flushed on
//     SYNCHRONIZE CACHE, eject and end(). Measured on the T5S3 (USB 1.1 full
//     speed, SD over SPI at 40 MHz): reads 0.65 -> 0.81 MB/s, writes 0.69 ->
//     0.94 MB/s, data verified by checksum.

namespace freeink {
namespace {

constexpr uint16_t kBlock = 512;
constexpr uint32_t kReadAheadSectors = 32;  // 16 KB per window, two windows
constexpr uint32_t kWriteSlotSectors = 64;  // 32 KB per slot, two slots

FsBlockDeviceInterface* volatile gDev = nullptr;
volatile bool gMedia = false;
uint32_t gBlockCount = 0;
UsbMassStorage* volatile gOwner = nullptr;
std::atomic<int> gBusy{0};
SemaphoreHandle_t gCardMtx = nullptr;

// Statistics (diagnostics only).
std::atomic<uint32_t> gReads{0}, gWrites{0}, gReadFails{0}, gWriteFails{0}, gHits{0};
std::atomic<uint32_t> gReadKb{0}, gWriteKb{0};

struct BusyScope {
  BusyScope() { gBusy.fetch_add(1); }
  ~BusyScope() { gBusy.fetch_sub(1); }
};

// ---- read-ahead -------------------------------------------------------------
struct RSlot {
  uint8_t* buf = nullptr;
  uint32_t lba = 0, n = 0, seq = 0;
  bool valid = false;
};
RSlot gR[2];
uint32_t gRSeq = 0;
volatile uint32_t gPrefetchLba = UINT32_MAX;
TaskHandle_t gPrefetchTask = nullptr;

void invalidateRead(uint32_t lba, uint32_t n) {
  for (auto& r : gR)
    if (r.valid && lba < r.lba + r.n && lba + n > r.lba) r.valid = false;
}

bool covered(uint32_t lba) {
  for (auto& r : gR)
    if (r.valid && lba >= r.lba && lba < r.lba + r.n) return true;
  return false;
}

void prefetchLoop(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const uint32_t lba = gPrefetchLba;
    FsBlockDeviceInterface* dev = gDev;
    if (!dev || lba >= gBlockCount) continue;
    xSemaphoreTake(gCardMtx, portMAX_DELAY);
    if (!covered(lba) && gR[0].buf && gR[1].buf) {
      RSlot& r = (gR[0].seq <= gR[1].seq) ? gR[0] : gR[1];
      uint32_t n = kReadAheadSectors;
      if (lba + n > gBlockCount) n = gBlockCount - lba;
      r.valid = false;
      if (dev->readSectors(lba, r.buf, n)) {
        r.lba = lba;
        r.n = n;
        r.seq = ++gRSeq;
        r.valid = true;
      }
    }
    xSemaphoreGive(gCardMtx);
  }
}

void requestPrefetch(uint32_t lba) {
  if (!gPrefetchTask || covered(lba)) return;
  gPrefetchLba = lba;
  xTaskNotifyGive(gPrefetchTask);
}

// ---- write-behind -----------------------------------------------------------
struct WSlot {
  uint8_t* buf = nullptr;
  uint32_t lba = 0, n = 0, seq = 0;
  volatile int state = 0;  // 0 free, 1 filling, 2 sealed, 3 writing
};
WSlot gW[2];
uint32_t gWSeq = 0;
volatile uint32_t gLastAppendMs = 0;
SemaphoreHandle_t gWMtx = nullptr;
SemaphoreHandle_t gWSpace = nullptr;
TaskHandle_t gWriterTask = nullptr;

void writerLoop(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2));
    WSlot* todo = nullptr;
    xSemaphoreTake(gWMtx, portMAX_DELAY);
    for (auto& w : gW)
      if (w.state == 1 && millis() - gLastAppendMs >= 2) w.state = 2;  // host went quiet: seal
    for (auto& w : gW)
      if (w.state == 2 && (!todo || w.seq < todo->seq)) todo = &w;
    if (todo) todo->state = 3;
    xSemaphoreGive(gWMtx);
    if (!todo) continue;
    FsBlockDeviceInterface* dev = gDev;
    xSemaphoreTake(gCardMtx, portMAX_DELAY);
    const bool ok = dev && dev->writeSectors(todo->lba, todo->buf, todo->n);
    invalidateRead(todo->lba, todo->n);  // a prefetch may have read the old data
    xSemaphoreGive(gCardMtx);
    if (!ok) {
      gWriteFails++;
      // The host was already told this data was written: stop the session.
      if (gOwner) gOwner->markIoError();
    }
    xSemaphoreTake(gWMtx, portMAX_DELAY);
    todo->state = 0;
    xSemaphoreGive(gWMtx);
    xSemaphoreGive(gWSpace);
  }
}

bool writesPending() {
  for (auto& w : gW)
    if (w.state != 0) return true;
  return false;
}

// Wait (bounded, ~5 s) until every acknowledged write is on the card.
// False if writes are still pending when the wait ends.
bool drainWrites() {
  if (!gWriterTask) return true;
  for (int i = 0; i < 5000; i++) {
    xSemaphoreTake(gWMtx, portMAX_DELAY);
    for (auto& w : gW)
      if (w.state == 1) w.state = 2;
    const bool pending = writesPending();
    xSemaphoreGive(gWMtx);
    if (!pending) return true;
    xTaskNotifyGive(gWriterTask);
    vTaskDelay(1);
  }
  return false;
}

int32_t doRead(uint32_t lba, uint8_t* out, uint32_t ns) {
  FsBlockDeviceInterface* dev = gDev;
  if (!dev) return -1;
  if (!drainWrites()) return -1;  // reads must see every acknowledged write
  xSemaphoreTake(gCardMtx, portMAX_DELAY);
  bool ok = false, hit = false;
  uint32_t slotEnd = 0;
  for (auto& r : gR) {
    if (r.valid && lba >= r.lba && lba + ns <= r.lba + r.n) {
      memcpy(out, r.buf + (lba - r.lba) * kBlock, ns * kBlock);
      r.seq = ++gRSeq;
      slotEnd = r.lba + r.n;
      ok = hit = true;
      break;
    }
  }
  if (!hit) ok = dev->readSectors(lba, out, ns);
  xSemaphoreGive(gCardMtx);
  if (hit) gHits++;
  if (ok) requestPrefetch(hit ? slotEnd : lba + ns);  // stay one window ahead
  return ok ? static_cast<int32_t>(ns * kBlock) : -1;
}

int32_t doWrite(uint32_t lba, const uint8_t* in, uint32_t ns) {
  if (ns > kWriteSlotSectors) return -1;
  for (;;) {
    xSemaphoreTake(gWMtx, portMAX_DELAY);
    WSlot* f = nullptr;
    for (auto& w : gW)
      if (w.state == 1) f = &w;
    if (f && f->lba + f->n == lba && f->n + ns <= kWriteSlotSectors) {
      memcpy(f->buf + f->n * kBlock, in, ns * kBlock);
      f->n += ns;
      if (f->n == kWriteSlotSectors) f->state = 2;
    } else {
      if (f) f->state = 2;
      WSlot* freeSlot = nullptr;
      for (auto& w : gW)
        if (w.state == 0) freeSlot = &w;
      if (!freeSlot) {
        xSemaphoreGive(gWMtx);
        xTaskNotifyGive(gWriterTask);
        xSemaphoreTake(gWSpace, pdMS_TO_TICKS(50));
        continue;
      }
      freeSlot->lba = lba;
      freeSlot->n = ns;
      freeSlot->seq = ++gWSeq;
      memcpy(freeSlot->buf, in, ns * kBlock);
      freeSlot->state = (ns == kWriteSlotSectors) ? 2 : 1;
    }
    gLastAppendMs = millis();
    xSemaphoreGive(gWMtx);
    xSemaphoreTake(gCardMtx, portMAX_DELAY);
    invalidateRead(lba, ns);
    xSemaphoreGive(gCardMtx);
    xTaskNotifyGive(gWriterTask);
    return static_cast<int32_t>(ns * kBlock);
  }
}

// True when every acknowledged write is on the card and the card is synced.
bool syncCard() {
  drainWrites();
  FsBlockDeviceInterface* dev = gDev;
  if (!dev) return false;
  xSemaphoreTake(gCardMtx, portMAX_DELAY);
  const bool synced = dev->syncDevice();
  xSemaphoreGive(gCardMtx);
  return synced && gWriteFails.load() == 0 && !writesPending();
}

bool allocBuffers() {
  if (!gCardMtx) gCardMtx = xSemaphoreCreateMutex();
  if (!gWMtx) gWMtx = xSemaphoreCreateMutex();
  if (!gWSpace) gWSpace = xSemaphoreCreateCounting(8, 0);
  // Internal RAM first; PSRAM when an open book has fragmented it. TinyUSB
  // copies with the CPU, SPI cards are fed by the CPU and the IDF SDMMC
  // driver bounces non-DMA buffers, so PSRAM is only slower.
  const auto alloc = [](size_t bytes) {
    void* p = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!p) p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return static_cast<uint8_t*>(p);
  };
  for (auto& r : gR)
    if (!r.buf) r.buf = alloc(kReadAheadSectors * kBlock);
  for (auto& w : gW)
    if (!w.buf) w.buf = alloc(kWriteSlotSectors * kBlock);
  if (!gCardMtx || !gWMtx || !gWSpace || !gW[0].buf || !gW[1].buf) return false;
  if (!gPrefetchTask) xTaskCreatePinnedToCore(prefetchLoop, "msc_ra", 3072, nullptr, 5, &gPrefetchTask, 1);
  if (!gWriterTask) xTaskCreatePinnedToCore(writerLoop, "msc_wr", 3072, nullptr, 5, &gWriterTask, 1);
  return gPrefetchTask && gWriterTask;
}

// Register the MSC interface before the core starts USB (static init runs
// before setup(), and USB.begin() happens before setup() with CDC on boot).
uint16_t loadDescriptor(uint8_t* dst, uint8_t* itf) {
  uint8_t str_index = tinyusb_add_string_descriptor("SD Card");
  uint8_t ep_num = tinyusb_get_free_duplex_endpoint();
  TU_VERIFY(ep_num != 0);
  uint8_t descriptor[TUD_MSC_DESC_LEN] = {
      TUD_MSC_DESCRIPTOR(*itf, str_index, ep_num, (uint8_t)(0x80 | ep_num), CFG_TUD_ENDPOINT_SIZE)};
  *itf += 1;
  memcpy(dst, descriptor, TUD_MSC_DESC_LEN);
  return TUD_MSC_DESC_LEN;
}

struct Registrar {
  Registrar() { tinyusb_enable_interface(USB_INTERFACE_MSC, TUD_MSC_DESC_LEN, loadDescriptor); }
} gRegistrar;

void notReady(uint8_t lun) { tud_msc_set_sense(lun, SCSI_SENSE_NOT_READY, 0x3A, 0x00); }

}  // namespace
}  // namespace freeink

using namespace freeink;

// ---- TinyUSB MSC callbacks ---------------------------------------------------
uint8_t tud_msc_get_maxlun_cb(void) { return 0; }  // one disk

void tud_msc_inquiry_cb(uint8_t, uint8_t vendor_id[8], uint8_t product_id[16], uint8_t product_rev[4]) {
  memcpy(vendor_id, "FreeInk ", 8);
  memcpy(product_id, "SD Card         ", 16);
  memcpy(product_rev, "1.0 ", 4);
}

bool tud_msc_test_unit_ready_cb(uint8_t lun) {
  if (lun != 0 || !gMedia) {
    notReady(lun);
    return false;
  }
  return true;
}

void tud_msc_capacity_cb(uint8_t lun, uint32_t* block_count, uint16_t* block_size) {
  *block_count = (lun == 0 && gMedia) ? gBlockCount : 0;
  *block_size = kBlock;
}

bool tud_msc_start_stop_cb(uint8_t, uint8_t, bool start, bool load_eject) {
  if (!start && load_eject) {  // the computer's "Eject"
    if (!syncCard()) {
      if (gOwner) gOwner->markIoError();
      return false;  // the data is not safe on the card: refuse
    }
    gMedia = false;
    if (gOwner) gOwner->markEjected();
  }
  return true;
}

int32_t tud_msc_read10_cb(uint8_t lun, uint32_t lba, uint32_t offset, void* buffer, uint32_t bufsize) {
  BusyScope busy;
  if (lun != 0 || !gMedia || bufsize % kBlock) return -1;
  const int32_t r = doRead(lba + offset / kBlock, static_cast<uint8_t*>(buffer), bufsize / kBlock);
  gReads++;
  if (r < 0) {
    gReadFails++;
    if (gOwner) gOwner->markIoError();
  } else {
    gReadKb += bufsize / 1024;
    if (gOwner) gOwner->markAccessed();
  }
  return r;
}

int32_t tud_msc_write10_cb(uint8_t lun, uint32_t lba, uint32_t offset, uint8_t* buffer, uint32_t bufsize) {
  BusyScope busy;
  if (lun != 0 || !gMedia || bufsize % kBlock) return -1;
  const int32_t r = doWrite(lba + offset / kBlock, buffer, bufsize / kBlock);
  gWrites++;
  if (r > 0) {
    gWriteKb += bufsize / 1024;
    if (gOwner) gOwner->markAccessed();
  } else if (gOwner) {
    gOwner->markIoError();
  }
  return r;
}

int32_t tud_msc_scsi_cb(uint8_t lun, uint8_t const scsi_cmd[16], void*, uint16_t) {
  if (lun != 0 || !gMedia) {
    notReady(lun);
    return -1;
  }
  switch (scsi_cmd[0]) {
    case SCSI_CMD_PREVENT_ALLOW_MEDIUM_REMOVAL:
      return 0;
    case 0x35:  // SYNCHRONIZE CACHE (10): put buffered writes on the card
      if (syncCard()) return 0;
      if (gOwner) gOwner->markIoError();
      tud_msc_set_sense(lun, SCSI_SENSE_MEDIUM_ERROR, 0x0C, 0x00);  // write error
      return -1;
    default:
      tud_msc_set_sense(lun, SCSI_SENSE_ILLEGAL_REQUEST, 0x20, 0x00);
      return -1;
  }
}

bool tud_msc_is_writable_cb(uint8_t lun) { return lun == 0; }

// ---- public API -----------------------------------------------------------------
namespace freeink {

bool UsbMassStorage::begin(FsBlockDeviceInterface* dev) {
  if (_active || dev == nullptr) return false;
  const uint32_t sectors = dev->sectorCount();
  if (sectors == 0) return false;  // no card / not mounted
  if (!allocBuffers()) return false;
  for (auto& r : gR) r.valid = false;
  gBlockCount = sectors;
  gDev = dev;
  gOwner = this;
  _state.store(UsbMassStorageState::WaitingForHost);
  _hostSeen.store(false);
  gReads = 0;
  gWrites = 0;
  gReadFails = 0;
  gWriteFails = 0;
  gHits = 0;
  gReadKb = 0;
  gWriteKb = 0;
  if (!USB.begin()) {  // no-op when the core already started USB (CDC on boot)
    gDev = nullptr;
    gOwner = nullptr;
    return false;
  }
  gMedia = true;
  _active = true;
  return true;
}

bool UsbMassStorage::end() {
  if (!_active) return true;
  gMedia = false;
  tud_disconnect();
  // Let a callback already running on the TinyUSB task finish (bounded), then
  // flush everything the host was told is written.
  for (int i = 0; i < 200 && gBusy.load() > 0; ++i) delay(5);
  if (!syncCard()) {
    markIoError();
    return false;  // keep the session: the caller must not reset the card
  }
  gDev = nullptr;
  gOwner = nullptr;
  _active = false;
  _state.store(UsbMassStorageState::Idle);
  _hostSeen.store(false);
  return true;
}

UsbMassStorageState UsbMassStorage::state() const {
  if (!_active) return UsbMassStorageState::Idle;
  const auto current = _state.load();
  if (current == UsbMassStorageState::Ejected) return current;
  if (!tud_mounted()) {
    return _hostSeen.load() ? UsbMassStorageState::Disconnected : UsbMassStorageState::WaitingForHost;
  }
  if (current == UsbMassStorageState::IoError) return current;
  _hostSeen.store(true);
  auto expected = UsbMassStorageState::WaitingForHost;
  _state.compare_exchange_strong(expected, UsbMassStorageState::Connected);
  return _state.load();
}

bool UsbMassStorage::hostConnected() const {
  const auto current = state();
  return current == UsbMassStorageState::Connected || current == UsbMassStorageState::Accessed;
}

bool UsbMassStorage::disconnectHost() const {
  if (!_active) return false;
  gMedia = false;
  return tud_disconnect();
}

bool UsbMassStorage::hostSuspended() const { return _active && tud_mounted() && tud_suspended(); }

void UsbMassStorage::markAccessed() const {
  auto current = _state.load();
  while (current != UsbMassStorageState::Ejected && current != UsbMassStorageState::IoError &&
         current != UsbMassStorageState::Accessed) {
    if (_state.compare_exchange_weak(current, UsbMassStorageState::Accessed)) return;
  }
}

void UsbMassStorage::markEjected() const { _state.store(UsbMassStorageState::Ejected); }

// Latches the error and stops further card I/O until end()/begin().
void UsbMassStorage::markIoError() const {
  gMedia = false;
  _hostSeen.store(true);
  _state.store(UsbMassStorageState::IoError);
}
uint32_t UsbMassStorage::writtenKb() { return gWriteKb.load(); }

void UsbMassStorage::logStats(void (*out)(const char* line)) {
  char buf[160];
  snprintf(buf, sizeof(buf), "MSC reads %lu (%lu KB, %lu cached, fail %lu) writes %lu (%lu KB, fail %lu)",
           (unsigned long)gReads.load(), (unsigned long)gReadKb.load(), (unsigned long)gHits.load(),
           (unsigned long)gReadFails.load(), (unsigned long)gWrites.load(), (unsigned long)gWriteKb.load(),
           (unsigned long)gWriteFails.load());
  out(buf);
}

}  // namespace freeink

#endif  // FREEINK_CAP_USB_MSC
