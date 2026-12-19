// Host test for the TinyUSB MSC engine: drives the device callbacks the way
// the USB task does, against an in-memory card. Background read-ahead and
// write-behind run on real threads (see stubs/freertos).
#include <Arduino.h>
#include <USB.h>
#include <esp32-hal-tinyusb.h>

#include <array>
#include <atomic>
#include <cassert>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <mutex>

#include "UsbMassStorage.h"

std::atomic<bool> mounted{true};
std::atomic<bool> suspended{false};
std::atomic<unsigned> disconnects{0};
std::atomic<uint8_t> lastSenseKey{0};
extern "C" bool tud_mounted() { return mounted; }
extern "C" bool tud_suspended() { return suspended; }
extern "C" bool tud_disconnect() {
  ++disconnects;
  return true;
}
extern "C" bool tud_msc_set_sense(uint8_t, uint8_t key, uint8_t, uint8_t) {
  lastSenseKey = key;
  return true;
}

namespace {

constexpr uint32_t kSectors = 256;
constexpr uint32_t kBlock = 512;

struct Card final : FsBlockDeviceInterface {
  std::mutex mutex;
  std::array<uint8_t, kSectors * kBlock> data{};
  std::atomic<bool> readOk{true}, writeOk{true}, syncOk{true};
  std::atomic<unsigned> reads{0}, writes{0}, syncs{0};
  bool readSector(Sector_t sector, uint8_t* buffer) override { return readSectors(sector, buffer, 1); }
  bool readSectors(Sector_t sector, uint8_t* buffer, size_t count) override {
    std::lock_guard<std::mutex> lock(mutex);
    ++reads;
    if (!readOk) return false;
    assert(sector + count <= kSectors);
    std::memcpy(buffer, data.data() + sector * kBlock, count * kBlock);
    return true;
  }
  bool writeSector(Sector_t sector, const uint8_t* buffer) override { return writeSectors(sector, buffer, 1); }
  bool writeSectors(Sector_t sector, const uint8_t* buffer, size_t count) override {
    std::lock_guard<std::mutex> lock(mutex);
    ++writes;
    if (!writeOk) return false;
    assert(sector + count <= kSectors);
    std::memcpy(data.data() + sector * kBlock, buffer, count * kBlock);
    return true;
  }
  Sector_t sectorCount() override { return kSectors; }
  bool syncDevice() override {
    ++syncs;
    return syncOk;
  }
  uint8_t at(uint32_t sector) {
    std::lock_guard<std::mutex> lock(mutex);
    return data[sector * kBlock];
  }
};

using Sector = std::array<uint8_t, kBlock>;
Sector filled(uint8_t value) {
  Sector s;
  s.fill(value);
  return s;
}

int32_t hostWrite(uint32_t lba, Sector s) { return tud_msc_write10_cb(0, lba, 0, s.data(), kBlock); }
int32_t hostRead(uint32_t lba, Sector& s) { return tud_msc_read10_cb(0, lba, 0, s.data(), kBlock); }
int32_t hostSync() {
  const uint8_t cmd[16] = {0x35};  // SYNCHRONIZE CACHE (10)
  return tud_msc_scsi_cb(0, cmd, nullptr, 0);
}
bool hostEject() { return tud_msc_start_stop_cb(0, 0, false, true); }

using State = freeink::UsbMassStorageState;

// Runs first: the engine allocates its buffers once and keeps them.
void buffersFallBackToPsram() {
  noInternalRam = true;
  freeink::UsbMassStorage storage;
  Card card;
  assert(storage.begin(&card));
  assert(spiramAllocs == 4);  // two read-ahead and two write slots
  assert(hostWrite(9, filled(0x3C)) == kBlock);
  Sector back{};
  assert(hostRead(9, back) == kBlock && back == filled(0x3C));
  assert(hostSync() == 0 && card.at(9) == 0x3C);
  assert(storage.end());
  noInternalRam = false;
}

void startFails() {
  freeink::UsbMassStorage storage;
  Card card;
  USB.beginOk = false;
  assert(!storage.begin(&card));
  assert(!storage.active());
  USB.beginOk = true;
}

void writeIsReadBackAndSynced() {
  freeink::UsbMassStorage storage;
  Card card;
  assert(storage.begin(&card));
  assert(storage.state() == State::Connected);
  assert(tud_msc_test_unit_ready_cb(0));
  assert(hostWrite(5, filled(0xA5)) == kBlock);
  // A read must see an acknowledged write even before it reaches the card.
  Sector back{};
  assert(hostRead(5, back) == kBlock && back == filled(0xA5));
  const unsigned syncs = card.syncs;
  assert(hostSync() == 0);
  assert(card.at(5) == 0xA5 && card.syncs == syncs + 1);
  assert(storage.state() == State::Accessed);
  assert(storage.end());
  assert(!storage.active());
}

void endFlushesPendingWrites() {
  freeink::UsbMassStorage storage;
  Card card;
  assert(storage.begin(&card));
  assert(hostWrite(7, filled(0x11)) == kBlock);
  const unsigned before = disconnects;
  assert(storage.end());
  assert(disconnects == before + 1);
  assert(card.at(7) == 0x11);
}

void ejectFlushesAndEndsAccess() {
  freeink::UsbMassStorage storage;
  Card card;
  assert(storage.begin(&card));
  assert(hostWrite(9, filled(0x22)) == kBlock);
  const unsigned syncs = card.syncs;
  assert(hostEject());
  assert(card.at(9) == 0x22 && card.syncs > syncs);
  assert(storage.ejected() && storage.state() == State::Ejected);
  const unsigned writes = card.writes;
  assert(hostWrite(10, filled(0x33)) == -1);
  assert(card.writes == writes);
  assert(!tud_msc_test_unit_ready_cb(0));
  assert(storage.end());
}

// The host was told the data was written: a card failure afterwards must stop
// the session, refuse a clean eject and make end() report the loss.
void lostWriteLatchesError() {
  freeink::UsbMassStorage storage;
  Card card;
  assert(storage.begin(&card));
  card.writeOk = false;
  assert(hostWrite(3, filled(0x44)) == kBlock);  // acknowledged, then lost
  assert(hostSync() == -1);
  assert(storage.state() == State::IoError);
  const unsigned reads = card.reads;
  Sector s{};
  assert(hostRead(0, s) == -1);
  assert(hostWrite(4, filled(0x55)) == -1);
  assert(card.reads == reads);
  assert(!hostEject());
  assert(storage.state() == State::IoError);
  card.writeOk = true;
  assert(!storage.end());
  assert(storage.active());
}

void failedSyncRefusesEjectThenRetries() {
  freeink::UsbMassStorage storage;
  Card card;
  assert(storage.begin(&card));
  assert(hostWrite(2, filled(0x66)) == kBlock);
  card.syncOk = false;
  assert(!hostEject());
  assert(storage.state() == State::IoError);
  assert(!storage.ejected());
  assert(!storage.end());
  assert(storage.active());
  card.syncOk = true;
  assert(storage.end());  // nothing was lost: the flush can be retried
  assert(card.at(2) == 0x66);
}

void readFailureLatchesError() {
  freeink::UsbMassStorage storage;
  Card card;
  assert(storage.begin(&card));
  card.readOk = false;
  Sector s{};
  assert(hostRead(20, s) == -1);
  assert(storage.state() == State::IoError);
  card.readOk = true;
  const unsigned reads = card.reads;
  assert(hostRead(20, s) == -1);
  assert(card.reads == reads);
  assert(storage.end());
}

void hostStateFollowsBus() {
  freeink::UsbMassStorage storage;
  Card card;
  assert(storage.begin(&card));
  suspended = true;
  assert(storage.hostSuspended());
  assert(storage.state() == State::Connected);
  suspended = false;
  mounted = false;
  assert(storage.state() == State::Disconnected);
  mounted = true;
  assert(storage.end());
}

}  // namespace

int main() {
  buffersFallBackToPsram();
  startFails();
  writeIsReadBackAndSynced();
  endFlushesPendingWrites();
  ejectFlushesAndEndsAccess();
  lostWriteLatchesError();
  failedSyncRefusesEjectThenRetries();
  readFailureLatchesError();
  hostStateFollowsBus();
  std::cout << "PASS: PSRAM buffer fallback, write-behind read-back and flush, eject, latched "
               "write/sync/read errors, flush retry, bus state\n";
  std::cout.flush();
  std::_Exit(0);  // the engine's worker threads run forever, as on the device
}
