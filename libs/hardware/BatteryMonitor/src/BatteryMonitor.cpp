#include "BatteryMonitor.h"

#include <Arduino.h>
#include <BoardConfig.h>
#include <M5Pm1.h>
#include <esp_idf_version.h>
#if ESP_IDF_VERSION_MAJOR < 5
#include <esp_adc_cal.h>
#endif

#include <algorithm>
#include <cmath>

#if FREEINK_BATTERY_I2C_GAUGE
#include <Wire.h>

// Minimal, dependency-free I2C fuel-gauge read for boards that carry one (e.g.
// LilyGo T5 S3: BQ27220 gauge + BQ25896 charger). Standard TI command registers;
// the gauge reports true battery state, so no ADC pin or divider is involved.
// Addresses/pins come from BoardConfig::ACTIVE.batteryGauge.
namespace {
constexpr uint8_t BQ27220_VOLTAGE = 0x08;          // battery voltage, mV (u16 LE)
constexpr uint8_t BQ27220_CURRENT = 0x0C;          // average current, signed mA (i16 LE)
constexpr uint8_t BQ27220_STATE_OF_CHARGE = 0x2C;  // SoC, percent (u16 LE)
constexpr uint8_t BQ25896_REG_STATUS = 0x0B;       // CHRG_STAT in bits [4:3], PG_STAT in bit 2
constexpr uint8_t BQ25896_STATUS_PG_BIT = 0x04;    // PG_STAT: input source present and good (VBUS/USB)
constexpr uint8_t BQ25896_REG_BATFET = 0x09;       // BATFET_DIS in bit 5

// The gauge's I2C controller (Wire or Wire1) per BoardConfig. On single-bus SoCs
// (ESP32-C3, SOC_I2C_NUM == 1) Wire1 doesn't exist, so always use Wire there.
TwoWire& gaugeWire() {
#if SOC_I2C_NUM > 1
  if (BoardConfig::ACTIVE.batteryGauge.i2cBus == 1) return Wire1;
#endif
  return Wire;
}

bool g_wireReady = false;
void ensureWire() {
  if (g_wireReady) return;
  const auto& g = BoardConfig::ACTIVE.batteryGauge;
  gaugeWire().begin(g.i2cSda, g.i2cScl, g.i2cHz);
  g_wireReady = true;
}

bool readReg16(uint8_t addr, uint8_t reg, uint16_t& out) {
  if (addr == 0) return false;
  ensureWire();
  TwoWire& w = gaugeWire();
  w.beginTransmission(addr);
  w.write(reg);
  if (w.endTransmission(false) != 0) return false;
  if (w.requestFrom(addr, static_cast<uint8_t>(2), static_cast<uint8_t>(true)) < 2) return false;
  const uint8_t lo = w.read();
  const uint8_t hi = w.read();
  out = static_cast<uint16_t>(lo) | (static_cast<uint16_t>(hi) << 8);
  return true;
}

bool readReg8(uint8_t addr, uint8_t reg, uint8_t& out) {
  if (addr == 0) return false;
  ensureWire();
  TwoWire& w = gaugeWire();
  w.beginTransmission(addr);
  w.write(reg);
  if (w.endTransmission(false) != 0) return false;
  if (w.requestFrom(addr, static_cast<uint8_t>(1), static_cast<uint8_t>(true)) < 1) return false;
  out = w.read();
  return true;
}

bool writeReg8(uint8_t addr, uint8_t reg, uint8_t val) {
  if (addr == 0) return false;
  ensureWire();
  TwoWire& w = gaugeWire();
  w.beginTransmission(addr);
  w.write(reg);
  w.write(val);
  return w.endTransmission(true) == 0;
}

bool writeBytes(uint8_t addr, uint8_t reg, const uint8_t* data, uint8_t len) {
  if (addr == 0) return false;
  ensureWire();
  TwoWire& w = gaugeWire();
  w.beginTransmission(addr);
  w.write(reg);
  for (uint8_t i = 0; i < len; ++i) w.write(data[i]);
  return w.endTransmission(true) == 0;
}

// BQ27220 control subcommand: 16-bit LE value written to Control() (0x00).
bool bq27220Control(uint8_t addr, uint16_t sub) {
  const uint8_t b[2] = {static_cast<uint8_t>(sub & 0xFF), static_cast<uint8_t>(sub >> 8)};
  return writeBytes(addr, 0x00, b, 2);
}

// OperationStatus (0x3A): SEC in bits [2:1] (3 sealed, 2 unsealed, 1 full
// access), CFGUPDATE in bit 10.
bool bq27220OpStatus(uint8_t addr, uint16_t& op) { return readReg16(addr, 0x3A, op); }

bool bq27220WaitCfgUpdate(uint8_t addr, bool wanted) {
  for (int i = 0; i < 2000; ++i) {
    uint16_t op = 0;
    if (bq27220OpStatus(addr, op) && (((op >> 10) & 1) != 0) == wanted) return true;
    delay(1);
  }
  return false;
}

// Writes one big-endian u16 data-memory value while in CFG_UPDATE mode:
// address + data to MACDataControl (0x3E), then checksum + length to 0x60.
bool bq27220WriteDm16(uint8_t addr, uint16_t dmAddr, uint16_t value) {
  const uint8_t buf[4] = {static_cast<uint8_t>(dmAddr & 0xFF), static_cast<uint8_t>(dmAddr >> 8),
                          static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value & 0xFF)};
  if (!writeBytes(addr, 0x3E, buf, sizeof(buf))) return false;
  delayMicroseconds(250);
  uint8_t sum = 0;
  for (uint8_t b : buf) sum = static_cast<uint8_t>(sum + b);
  const uint8_t tail[2] = {static_cast<uint8_t>(0xFF - sum), static_cast<uint8_t>(sizeof(buf) + 2)};
  if (!writeBytes(addr, 0x60, tail, sizeof(tail))) return false;
  delay(10);
  return true;
}

// --- CW2017 (CellWise) fuel gauge -------------------------------------------
// Register map + init recovered from the Xteink X4 Pro OEM firmware (the
// XTEink::Cw2017PowerHal class in app1) via Ghidra. Unlike the BQ27220, the CW2017
// reports 0% until a matching 80-byte BATINFO battery profile is resident, so init
// must verify/upload one before SoC reads mean anything.
constexpr uint8_t CW2017_REG_VERSION = 0x00;  // running state in (ver & 0xFD) == 0x0D
constexpr uint8_t CW2017_REG_VCELL_H = 0x02;  // 14-bit VCELL, big-endian over 0x02/0x03
constexpr uint8_t CW2017_REG_SOC = 0x04;      // integer percent (0x05 = fraction, unused)
constexpr uint8_t CW2017_REG_MODE = 0x08;     // soft-reset / sleep control
constexpr uint8_t CW2017_REG_CONFIG = 0x0B;   // bit7 = profile-loaded / update-enable
constexpr uint8_t CW2017_REG_BATINFO = 0x10;  // 80-byte profile spans 0x10..0x5F

// The exact BATINFO profile the OEM uploads (app1 table @ DROM 0x3c5d8d00). This is
// battery-model-specific; it is the profile for the X4 Pro's cell.
constexpr uint8_t CW2017_BATINFO[80] = {
    0x50, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xaa, 0xbf, 0xb5, 0xb4, 0xa4, 0x9c, 0xeb, 0xe2,
    0xdf, 0xe5, 0xca, 0xa0, 0x8a, 0x62, 0x53, 0x48, 0x40, 0x3a, 0x32, 0xb1, 0xae, 0xda, 0xb5, 0xff,
    0xff, 0xff, 0xe8, 0xdb, 0xd9, 0xd6, 0xd4, 0xd2, 0xd0, 0xcb, 0xc3, 0xbc, 0x9e, 0x87, 0x7b, 0x71,
    0x72, 0x7c, 0x8c, 0xa3, 0xb7, 0xc8, 0xa5, 0x4f, 0x00, 0x00, 0xab, 0x02, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x23};

// Soft-reset: MODE 0xF0 -> 0x30 -> 0x00, 20 ms apart (OEM FUN_4215042c).
void cw2017Reset(uint8_t addr) {
  writeReg8(addr, CW2017_REG_MODE, 0xF0);
  delay(20);
  writeReg8(addr, CW2017_REG_MODE, 0x30);
  delay(20);
  writeReg8(addr, CW2017_REG_MODE, 0x00);
  delay(20);
}

// One-shot: make sure a valid BATINFO profile is loaded. Wakes/resets the gauge if it
// isn't running, then uploads+enables the profile only if the resident bytes don't
// already match (the OEM leaves it resident across warm boots, so this is usually a
// verify-only no-op). Bounded polling so a cold gauge can't stall boot.
void cw2017EnsureProfile(uint8_t addr) {
  uint8_t ver = 0;
  if (!readReg8(addr, CW2017_REG_VERSION, ver)) return;  // gauge absent; nothing to do
  if ((ver & 0xFD) != 0x0D) cw2017Reset(addr);

  uint8_t cfg = 0;
  if (readReg8(addr, CW2017_REG_CONFIG, cfg) && (cfg & 0x80)) {
    bool match = true;
    for (uint8_t i = 0; i < sizeof(CW2017_BATINFO); ++i) {
      uint8_t b = 0;
      if (!readReg8(addr, static_cast<uint8_t>(CW2017_REG_BATINFO + i), b) || b != CW2017_BATINFO[i]) {
        match = false;
        break;
      }
    }
    if (match) return;  // correct profile already loaded
  }

  for (uint8_t i = 0; i < sizeof(CW2017_BATINFO); ++i) {
    writeReg8(addr, static_cast<uint8_t>(CW2017_REG_BATINFO + i), CW2017_BATINFO[i]);
  }
  writeReg8(addr, CW2017_REG_CONFIG, 0x80);  // update-enable (bit7); alert threshold = 0
  delay(20);
  cw2017Reset(addr);
  for (int i = 0; i < 50; ++i) {  // ~1 s cap for the SoC to become valid
    uint8_t soc = 0;
    if (readReg8(addr, CW2017_REG_SOC, soc) && soc <= 100) break;
    delay(20);
  }
}

// SoC (0..100) from the active gauge, dispatched by type. false on I2C failure.
bool readGaugeSoc(uint16_t& out) {
  const auto& g = BoardConfig::ACTIVE.batteryGauge;
  if (g.gaugeType == BoardConfig::GaugeType::Cw2017) {
    static bool inited = false;
    if (!inited) {
      cw2017EnsureProfile(g.gaugeAddr);
      inited = true;
    }
    uint8_t soc = 0;
    if (!readReg8(g.gaugeAddr, CW2017_REG_SOC, soc)) return false;
    out = soc > 100 ? 100 : soc;
    return true;
  }
  uint16_t soc = 0;
  if (!readReg16(g.gaugeAddr, BQ27220_STATE_OF_CHARGE, soc)) return false;
  out = soc > 100 ? 100 : soc;
  return true;
}

// Battery voltage (mV) from the active gauge, dispatched by type. false on failure.
bool readGaugeMillivolts(uint16_t& out) {
  const auto& g = BoardConfig::ACTIVE.batteryGauge;
  if (g.gaugeType == BoardConfig::GaugeType::Cw2017) {
    uint8_t hi = 0, lo = 0;
    if (!readReg8(g.gaugeAddr, CW2017_REG_VCELL_H, hi)) return false;
    if (!readReg8(g.gaugeAddr, static_cast<uint8_t>(CW2017_REG_VCELL_H + 1), lo)) return false;
    const uint16_t raw14 = static_cast<uint16_t>((hi & 0x3F) << 8) | lo;
    out = static_cast<uint16_t>((raw14 * 5 + 8) >> 4);  // OEM formula (~0.3125 mV/LSB, rounded)
    return true;
  }
  uint16_t mv = 0;
  if (!readReg16(g.gaugeAddr, BQ27220_VOLTAGE, mv)) return false;
  out = mv;
  return true;
}

// Charging state for an I2C-gauge board, from the active board's gauge config.
// Two sources, in order of preference:
//   1. A dedicated charger IC (BQ25896): CHRG_STAT in REG0B[4:3] — 01 pre-charge
//      or 10 fast-charge means charging. Used by LilyGo T5 S3.
//   2. Gauge-native fallback (BQ27220 Current(), signed mA): current flowing INTO
//      the battery (> 0) means charging. Lets boards with a gauge but NO charger
//      IC — e.g. Xteink X3 — still report charge status. Current() is used rather
//      than the BatteryStatus DSG bit because DSG also clears during rest, so it
//      can't tell "charging" from "idle"; the current sign can.
// `known` is set false only when neither source responds (transient I2C failure or
// a board with neither gaugeAddr nor chargerAddr).
bool readGaugeCharging(bool& known) {
  const auto& g = BoardConfig::ACTIVE.batteryGauge;
  // CW2017 has no current register and the X4 Pro has no charger IC on this bus, so
  // charging state is not observable from the gauge (the OEM infers it elsewhere).
  if (g.gaugeType == BoardConfig::GaugeType::Cw2017) {
    known = false;
    return false;
  }
  if (g.chargerAddr != 0) {
    uint8_t status = 0;
    if (readReg8(g.chargerAddr, BQ25896_REG_STATUS, status)) {
      known = true;
      const uint8_t chrg = (status >> 3) & 0x03;
      return chrg == 0x01 || chrg == 0x02;
    }
  }
  uint16_t raw = 0;
  if (readReg16(g.gaugeAddr, BQ27220_CURRENT, raw)) {
    known = true;
    return static_cast<int16_t>(raw) > 0;
  }
  known = false;
  return false;
}

// External (USB/VBUS) power presence for an I2C-gauge board with a charger
// IC. Reads the same REG0B status byte as readGaugeCharging() — PG_STAT
// (bit 2) is set whenever the charger sees a good input source, regardless
// of charge state. `known` is false when there's no charger IC or the read
// fails (e.g. X3, which has a gauge but no BQ25896).
bool readGaugeExternalPower(bool& known) {
  const auto& g = BoardConfig::ACTIVE.batteryGauge;
  if (g.chargerAddr == 0) {
    known = false;
    return false;
  }
  uint8_t status = 0;
  if (!readReg8(g.chargerAddr, BQ25896_REG_STATUS, status)) {
    known = false;
    return false;
  }
  known = true;
  return (status & BQ25896_STATUS_PG_BIT) != 0;
}

// Sets BATFET_DIS (REG09 bit 5) on the charger IC, disconnecting the battery
// from the system rail. Read-modify-write to preserve the register's other
// bits (input current limit, etc.) — same pattern as BoardT5S3's PCA9535
// helpers. Returns false on any I2C failure.
bool disableBatFet(uint8_t chargerAddr) {
  uint8_t reg09 = 0;
  if (!readReg8(chargerAddr, BQ25896_REG_BATFET, reg09)) return false;
  reg09 |= (1U << 5);
  return writeReg8(chargerAddr, BQ25896_REG_BATFET, reg09);
}
}  // namespace
#endif  // FREEINK_BATTERY_I2C_GAUGE

namespace {
constexpr uint8_t M5PM1_REG_PWR_SRC = 0x04;
constexpr uint8_t M5PM1_REG_VBAT_L = 0x22;
constexpr uint8_t M5PM1_REG_VIN_L = 0x24;
constexpr uint8_t M5PM1_REG_5VINOUT_L = 0x26;
constexpr uint16_t M5PM1_EXTERNAL_POWER_PRESENT_MV = 1000;

bool readM5Pm1Reg16(uint8_t reg, uint16_t& out) {
  uint16_t raw = 0;
  if (!freeink::m5pm1::readReg16(reg, &raw)) return false;
  out = raw & 0x0FFF;  // voltage registers carry 12 significant bits
  return true;
}
}  // namespace

BatteryMonitor::BatteryMonitor()
    : BatteryMonitor(BoardConfig::ACTIVE.batteryAdc, BoardConfig::ACTIVE.batteryDividerMultiplier,
                     BoardConfig::ACTIVE.batteryChargeStatus) {}

BatteryMonitor::BatteryMonitor(int8_t adcPin, float dividerMultiplier, int8_t chargeStatusPin)
    : _adcPin(adcPin), _dividerMultiplier(dividerMultiplier), _chargeStatusPin(chargeStatusPin) {
  if (_chargeStatusPin >= 0) {
    pinMode(_chargeStatusPin, INPUT_PULLUP);
  }
}

bool BatteryMonitor::hasAdcBackend() const {
  return _adcPin >= 0;
}

bool BatteryMonitor::hasGaugeBackend() const {
#if FREEINK_BATTERY_I2C_GAUGE
  return BoardConfig::ACTIVE.batteryGauge.gaugeAddr != 0;
#else
  return false;
#endif
}

bool BatteryMonitor::hasM5Pm1Backend() const {
  return BoardConfig::isM5StackPaperColor();
}

uint16_t BatteryMonitor::readPercentage() const {
#if FREEINK_BATTERY_I2C_GAUGE
  // Runtime, per active profile: gauge boards (X3, LilyGo, X4 Pro) read SoC over I2C;
  // ADC boards (X4) in the same binary fall through to the divider path below.
  if (BoardConfig::ACTIVE.batteryGauge.gaugeAddr != 0) {
    uint16_t soc = 0;
    if (!readGaugeSoc(soc)) return 0;
    return soc;
  }
#endif
  if (hasM5Pm1Backend()) {
    Status status;
    if (readM5Pm1Status(status) && status.percentageKnown) return status.percentage;
    return 0;
  }
  if (!hasAdcBackend()) return 0;
  return percentageFromMillivolts(readMillivolts());
}

bool BatteryMonitor::readPercentageChecked(uint16_t& out) const {
#if FREEINK_BATTERY_I2C_GAUGE
  if (BoardConfig::ACTIVE.batteryGauge.gaugeAddr != 0) {
    uint16_t soc = 0;
    if (!readGaugeSoc(soc)) return false;
    out = soc;
    return true;
  }
#endif
  if (hasM5Pm1Backend()) {
    Status status;
    if (!readM5Pm1Status(status) || !status.percentageKnown) return false;
    out = status.percentage;
    return true;
  }
  if (!hasAdcBackend()) return false;
  out = percentageFromMillivolts(readMillivolts());
  return true;
}

BatteryMonitor::Status BatteryMonitor::readStatus() const {
  Status status;

#if FREEINK_BATTERY_I2C_GAUGE
  if (BoardConfig::ACTIVE.batteryGauge.gaugeAddr != 0) {
    status.supported = true;
    uint16_t soc = 0;
    if (readGaugeSoc(soc)) {
      status.percentageKnown = true;
      status.percentage = soc;
    }
    uint16_t mv = 0;
    if (readGaugeMillivolts(mv)) {
      status.millivoltsKnown = true;
      status.millivolts = mv;
    }
    // Charging: from a dedicated charger IC when present, else the gauge's own
    // Current() sign — so gauge-only boards (X3) report it too.
    bool chargingKnown = false;
    const bool charging = readGaugeCharging(chargingKnown);
    status.chargingKnown = chargingKnown;
    status.charging = charging;
    // External power: only observable via a charger IC (X3 has a gauge but no
    // BQ25896, so this stays unknown there).
    bool externalPowerKnown = false;
    const bool externalPower = readGaugeExternalPower(externalPowerKnown);
    status.externalPowerKnown = externalPowerKnown;
    status.externalPower = externalPower;
    return status;
  }
#endif

  if (hasM5Pm1Backend()) {
    readM5Pm1Status(status);
    return status;
  }

  if (hasAdcBackend()) {
    status.supported = true;
    status.millivolts = readMillivolts();
    status.millivoltsKnown = status.millivolts > 0;
    if (status.millivoltsKnown) {
      status.percentage = percentageFromMillivolts(status.millivolts);
      status.percentageKnown = true;
    }
    if (_chargeStatusPin >= 0) {
      status.chargingKnown = true;
      status.charging = digitalRead(_chargeStatusPin) == LOW;
    }
  }
  return status;
}

uint16_t BatteryMonitor::readMillivolts() const {
#if FREEINK_BATTERY_I2C_GAUGE
  if (BoardConfig::ACTIVE.batteryGauge.gaugeAddr != 0) {
    uint16_t gaugeMv = 0;
    readGaugeMillivolts(gaugeMv);
    return gaugeMv;  // gauge reports true battery mV (no divider)
  }
#endif
  if (hasM5Pm1Backend()) {
    Status status;
    if (readM5Pm1Status(status) && status.millivoltsKnown) return status.millivolts;
    return 0;
  }
  if (!hasAdcBackend()) return 0;
#if ESP_IDF_VERSION_MAJOR < 5
  // ESP-IDF 4.x doesn't have analogReadMilliVolts, so calibrate manually.
  const uint16_t raw = analogRead(_adcPin);
  esp_adc_cal_characteristics_t adc_chars;
  esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_12, ADC_WIDTH_BIT_12, 1100, &adc_chars);
  const uint16_t mv = esp_adc_cal_raw_to_voltage(raw, &adc_chars);
#else
  // ESP-IDF 5.x has analogReadMilliVolts
  const uint16_t mv = analogReadMilliVolts(_adcPin);
#endif

  return static_cast<uint16_t>(mv * _dividerMultiplier);
}

double BatteryMonitor::readVolts() const {
  return static_cast<double>(readMillivolts()) / 1000.0;
}

bool BatteryMonitor::isCharging() const {
#if FREEINK_BATTERY_I2C_GAUGE
  // Gauge boards: prefer a charger IC's status (BQ25896), else fall back to the
  // gauge's own Current() sign, so a board with a gauge but no charger IC (e.g.
  // X3) still reports charging. Unknown/failed reads report false.
  if (BoardConfig::ACTIVE.batteryGauge.gaugeAddr != 0) {
    bool known = false;
    const bool charging = readGaugeCharging(known);
    return known && charging;
  }
#endif
  if (hasM5Pm1Backend()) {
    Status status;
    return readM5Pm1Status(status) && status.chargingKnown && status.charging;
  }
  if (_chargeStatusPin < 0) {
    return false;
  }
  // MCP73832-style /STAT: LOW while charging.
  return digitalRead(_chargeStatusPin) == LOW;
}

bool BatteryMonitor::readExternalPower(bool& present) const {
#if FREEINK_BATTERY_I2C_GAUGE
  if (BoardConfig::ACTIVE.batteryGauge.gaugeAddr != 0) {
    bool known = false;
    const bool ext = readGaugeExternalPower(known);
    if (!known) return false;
    present = ext;
    return true;
  }
#endif
  (void)present;
  return false;
}

bool BatteryMonitor::readGaugeSample(GaugeSample& out) const {
#if FREEINK_BATTERY_I2C_GAUGE
  const auto& g = BoardConfig::ACTIVE.batteryGauge;
  if (g.gaugeAddr == 0 || g.gaugeType == BoardConfig::GaugeType::Cw2017) return false;
  bool any = false;
  uint16_t v = 0;
  if (readReg16(g.gaugeAddr, 0x08, v)) out.millivolts = v, any = true;
  if (readReg16(g.gaugeAddr, 0x0C, v)) out.currentMa = static_cast<int16_t>(v), any = true;
  if (readReg16(g.gaugeAddr, 0x14, v)) out.averageCurrentMa = static_cast<int16_t>(v), any = true;
  if (readReg16(g.gaugeAddr, 0x10, v)) out.remainingMah = v, any = true;
  if (readReg16(g.gaugeAddr, 0x12, v)) out.fullChargeMah = v, any = true;
  if (readReg16(g.gaugeAddr, 0x2C, v)) out.percentage = static_cast<uint8_t>(v > 100 ? 100 : v), any = true;
  return any;
#else
  (void)out;
  return false;
#endif
}

void BatteryMonitor::logDiagnostics() const {
#if FREEINK_BATTERY_I2C_GAUGE
  const auto& g = BoardConfig::ACTIVE.batteryGauge;
  if (g.gaugeAddr != 0 && g.gaugeType != BoardConfig::GaugeType::Cw2017) {
    // BQ27220 standard commands.
    static constexpr struct {
      uint8_t reg;
      const char* name;
    } kGauge[] = {{0x0A, "BatteryStatus"},    {0x08, "Voltage mV"},  {0x0C, "Current mA"},
                  {0x14, "AverageCurrent mA"}, {0x10, "RemainingCap mAh"}, {0x12, "FullChargeCap mAh"},
                  {0x3C, "DesignCap mAh"},     {0x2C, "SoC %"},       {0x2E, "SoH %"},
                  {0x06, "Temp 0.1K"},         {0x2A, "CycleCount"},  {0x16, "TimeToEmpty min"}};
    for (const auto& r : kGauge) {
      uint16_t v = 0;
      if (readReg16(g.gaugeAddr, r.reg, v)) {
        Serial.printf("[BATT] gauge 0x%02X %-18s = %u (0x%04X, signed %d)\n", r.reg, r.name, v, v,
                      static_cast<int16_t>(v));
      } else {
        Serial.printf("[BATT] gauge 0x%02X %-18s = read failed\n", r.reg, r.name);
      }
    }
  }
  if (g.chargerAddr != 0) {
    char line[160];
    int n = snprintf(line, sizeof(line), "[BATT] charger regs:");
    for (uint8_t reg = 0x00; reg <= 0x14; ++reg) {
      uint8_t v = 0;
      if (readReg8(g.chargerAddr, reg, v)) {
        n += snprintf(line + n, sizeof(line) - n, " %02X", v);
      } else {
        n += snprintf(line + n, sizeof(line) - n, " --");
      }
    }
    Serial.println(line);
  }
#endif
}

bool BatteryMonitor::configureGaugeCapacity(uint16_t mAh) const {
#if FREEINK_BATTERY_I2C_GAUGE
  const auto& g = BoardConfig::ACTIVE.batteryGauge;
  if (g.gaugeAddr == 0 || g.gaugeType == BoardConfig::GaugeType::Cw2017 || mAh < 100 || mAh > 10000) return false;
  const uint8_t a = g.gaugeAddr;
  uint16_t design = 0, fcc = 0;
  if (!readReg16(a, 0x3C, design) || !readReg16(a, 0x12, fcc)) {
    Serial.println("[BATT] cfg: gauge not responding");
    return false;
  }
  if (design == mAh && fcc <= mAh) {
    // FCC <= design is normal once the gauge has learned the cell's capacity.
    return true;
  }
  Serial.printf("[BATT] cfg: design %u / FCC %u -> %u mAh\n", design, fcc, mAh);

  uint16_t op = 0;
  auto unlock = [&]() -> uint8_t {
    bq27220Control(a, 0x0414);
    delay(20);
    bq27220Control(a, 0x3672);
    delay(100);
    bq27220Control(a, 0xFFFF);
    delay(20);
    bq27220Control(a, 0xFFFF);
    delay(100);
    return bq27220OpStatus(a, op) ? static_cast<uint8_t>((op >> 1) & 3) : 3;
  };
  auto waitInitComp = [&]() {
    for (int i = 0; i < 2000; ++i) {
      if (bq27220OpStatus(a, op) && (op & (1u << 5))) return true;
      delay(1);
    }
    return false;
  };

  if (unlock() == 3) {
    Serial.println("[BATT] cfg: unseal failed");
    return false;
  }
  // Reset first (as the vendor provisioning does): data memory edits made
  // after the reset are then what EXIT_CFG_UPDATE_REINIT computes SoC from.
  bq27220Control(a, 0x0041);
  delay(100);
  if (!waitInitComp()) Serial.println("[BATT] cfg: INITCOMP timeout after reset");
  const uint8_t sec = unlock();
  if (sec != 1 && sec != 2) {
    Serial.printf("[BATT] cfg: unlock after reset failed (op=0x%04X)\n", op);
    bq27220Control(a, 0x0030);
    return false;
  }

  const uint8_t enter[2] = {0x90, 0x00};  // ENTER_CFG_UPDATE
  writeBytes(a, 0x3E, enter, 2);
  if (!bq27220WaitCfgUpdate(a, true)) {
    Serial.println("[BATT] cfg: CFG_UPDATE not entered");
    bq27220Control(a, 0x0030);
    return false;
  }
  const bool ok = bq27220WriteDm16(a, 0x929D, mAh) &&  // CEDV profile 1 Full Charge Capacity
                  bq27220WriteDm16(a, 0x929F, mAh);    // CEDV profile 1 Design Capacity
  bq27220Control(a, 0x0091);                           // EXIT_CFG_UPDATE_REINIT
  delay(100);
  const bool exited = bq27220WaitCfgUpdate(a, false);
  waitInitComp();
  bq27220Control(a, 0x0030);  // SEALED
  delay(20);

  uint16_t soc = 0;
  readReg16(a, 0x3C, design);
  readReg16(a, 0x12, fcc);
  readReg16(a, 0x2C, soc);
  Serial.printf("[BATT] cfg: writes %s, exit %s -> design %u, FCC %u, SoC %u%%\n", ok ? "ok" : "FAILED",
                exited ? "ok" : "FAILED", design, fcc, soc);
  return ok && exited && design == mAh;
#else
  (void)mAh;
  return false;
#endif
}

bool BatteryMonitor::requestShutdown() const {
#if FREEINK_BATTERY_I2C_GAUGE
  const auto& g = BoardConfig::ACTIVE.batteryGauge;
  if (g.chargerAddr == 0) return false;  // no charger IC on this board (e.g. X3, ADC boards)

  bool externalPowerKnown = false;
  const bool externalPower = readGaugeExternalPower(externalPowerKnown);
  if (!externalPowerKnown || externalPower) return false;  // refuse: USB present, or couldn't confirm it isn't

  return disableBatFet(g.chargerAddr);
#else
  return false;
#endif
}

bool BatteryMonitor::readM5Pm1Status(Status& status) const {
  status.supported = true;
  if (!hasM5Pm1Backend()) return false;

  freeink::m5pm1::beginBus();

  uint16_t batMv = 0;
  if (readM5Pm1Reg16(M5PM1_REG_VBAT_L, batMv)) {
    status.millivoltsKnown = true;
    status.millivolts = batMv;
    status.percentageKnown = true;
    status.percentage = percentageFromMillivolts(batMv);
  }

  // External power can arrive on either rail: 5VIN (DC input) or 5VINOUT (the
  // bidirectional USB-C port on PaperColor), so a supply on either one counts.
  uint16_t vinMv = 0;
  uint16_t vinOutMv = 0;
  const bool vinKnown = readM5Pm1Reg16(M5PM1_REG_VIN_L, vinMv);
  const bool vinOutKnown = readM5Pm1Reg16(M5PM1_REG_5VINOUT_L, vinOutMv);
  if (vinKnown) status.pm1VinMv = vinMv;
  if (vinOutKnown) status.pm1VinOutMv = vinOutMv;
  uint8_t powerSource = 0;
  const bool pwrSrcKnown = freeink::m5pm1::readReg(M5PM1_REG_PWR_SRC, &powerSource);
  if (pwrSrcKnown) status.pm1PowerSource = powerSource & 0x07;
  if (vinKnown || vinOutKnown) {
    status.externalPowerKnown = true;
    status.externalPower = (vinKnown && vinMv > M5PM1_EXTERNAL_POWER_PRESENT_MV) ||
                           (vinOutKnown && vinOutMv > M5PM1_EXTERNAL_POWER_PRESENT_MV);
  } else if (pwrSrcKnown) {
    status.externalPowerKnown = true;
    status.externalPower = (powerSource & 0x07) == 0;
  }

  // M5PM1 exposes input power and battery voltage on PaperColor here. It does
  // not expose a proven separate charge-phase bit in this lightweight PM1 map,
  // so keep charging unknown instead of equating USB power with active charging.
  return status.percentageKnown || status.millivoltsKnown || status.externalPowerKnown;
}

uint16_t BatteryMonitor::percentageFromMillivolts(uint16_t millivolts) {
  double volts = millivolts / 1000.0;
  // Polynomial derived from LiPo samples
  double y = -144.9390 * volts * volts * volts +
             1655.8629 * volts * volts -
             6158.8520 * volts +
             7501.3202;

  // Clamp to [0,100] and round
  y = std::max(y, 0.0);
  y = std::min(y, 100.0);
  y = round(y);
  return static_cast<uint16_t>(y);
}
