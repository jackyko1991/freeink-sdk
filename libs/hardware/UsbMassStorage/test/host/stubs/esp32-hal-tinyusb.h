#pragma once
// Host stand-in for the TinyUSB device API and Arduino's TinyUSB glue.
#include <cstdint>
#include <cstdlib>
#include <cstring>

#define MALLOC_CAP_INTERNAL 1
#define MALLOC_CAP_8BIT 2
#define MALLOC_CAP_SPIRAM 4
// Tests set noInternalRam to make internal-RAM allocations fail.
inline bool noInternalRam = false;
inline unsigned spiramAllocs = 0;
inline void* heap_caps_malloc(size_t size, unsigned caps) {
  if ((caps & MALLOC_CAP_INTERNAL) && noInternalRam) return nullptr;
  if (caps & MALLOC_CAP_SPIRAM) ++spiramAllocs;
  return std::malloc(size);
}

#define CFG_TUD_ENDPOINT_SIZE 64
#define TUD_MSC_DESC_LEN 23
#define TUD_MSC_DESCRIPTOR(itf, str, out, in, size) (itf), (str), (out), (in), static_cast<uint8_t>(size)
#define TU_VERIFY(cond)    \
  do {                     \
    if (!(cond)) return 0; \
  } while (0)

enum { USB_INTERFACE_MSC = 1 };
inline uint8_t tinyusb_add_string_descriptor(const char*) { return 4; }
inline uint8_t tinyusb_get_free_duplex_endpoint() { return 1; }
inline bool tinyusb_enable_interface(int, uint16_t, uint16_t (*)(uint8_t*, uint8_t*)) { return true; }

enum { SCSI_SENSE_NOT_READY = 0x02, SCSI_SENSE_MEDIUM_ERROR = 0x03, SCSI_SENSE_ILLEGAL_REQUEST = 0x05 };
enum { SCSI_CMD_PREVENT_ALLOW_MEDIUM_REMOVAL = 0x1E };

extern "C" {
bool tud_mounted(void);
bool tud_msc_set_sense(uint8_t lun, uint8_t sense_key, uint8_t add_sense_code, uint8_t add_sense_qualifier);
// Device callbacks (C linkage, as TinyUSB declares them).
uint8_t tud_msc_get_maxlun_cb(void);
bool tud_msc_test_unit_ready_cb(uint8_t lun);
void tud_msc_capacity_cb(uint8_t lun, uint32_t* block_count, uint16_t* block_size);
bool tud_msc_start_stop_cb(uint8_t lun, uint8_t power_condition, bool start, bool load_eject);
int32_t tud_msc_read10_cb(uint8_t lun, uint32_t lba, uint32_t offset, void* buffer, uint32_t bufsize);
int32_t tud_msc_write10_cb(uint8_t lun, uint32_t lba, uint32_t offset, uint8_t* buffer, uint32_t bufsize);
int32_t tud_msc_scsi_cb(uint8_t lun, uint8_t const scsi_cmd[16], void* buffer, uint16_t bufsize);
}
