#include "icm42688.h"

#include "../config.h"

// Registros del banco 0. [Pendiente de verificar contra el datasheet
// ICM-42688-P DS-000347, seccion "Register Map" antes de volar.]
namespace reg {
constexpr uint8_t DEVICE_CONFIG = 0x11;  // bit0 = SOFT_RESET
constexpr uint8_t INT_CONFIG = 0x14;
constexpr uint8_t TEMP_DATA1 = 0x1D;     // luego ACCEL X..Z y GYRO X..Z, big-endian
constexpr uint8_t PWR_MGMT0 = 0x4E;
constexpr uint8_t GYRO_CONFIG0 = 0x4F;
constexpr uint8_t ACCEL_CONFIG0 = 0x50;
constexpr uint8_t INT_CONFIG1 = 0x64;
constexpr uint8_t INT_SOURCE0 = 0x65;
constexpr uint8_t WHO_AM_I = 0x75;
constexpr uint8_t REG_BANK_SEL = 0x76;
}  // namespace reg

static constexpr uint8_t kWhoAmI = 0x47;
static constexpr uint32_t kSpiHz = 8000000;   // el chip admite hasta 24 MHz

uint8_t Icm42688::readReg(uint8_t r) {
  uint8_t v = 0;
  readBurst(r, &v, 1);
  return v;
}

void Icm42688::writeReg(uint8_t r, uint8_t value) {
  spi_->beginTransaction(SPISettings(kSpiHz, MSBFIRST, SPI_MODE0));
  digitalWrite(cs_, LOW);
  spi_->transfer(r & 0x7F);
  spi_->transfer(value);
  digitalWrite(cs_, HIGH);
  spi_->endTransaction();
}

void Icm42688::readBurst(uint8_t r, uint8_t *buf, size_t len) {
  spi_->beginTransaction(SPISettings(kSpiHz, MSBFIRST, SPI_MODE0));
  digitalWrite(cs_, LOW);
  spi_->transfer(r | 0x80);
  for (size_t i = 0; i < len; i++) buf[i] = spi_->transfer(0x00);
  digitalWrite(cs_, HIGH);
  spi_->endTransaction();
}

bool Icm42688::begin(SPIClass &spi, int cs_pin) {
  spi_ = &spi;
  cs_ = cs_pin;
  pinMode(cs_, OUTPUT);
  digitalWrite(cs_, HIGH);
  delay(10);

  writeReg(reg::REG_BANK_SEL, 0);
  writeReg(reg::DEVICE_CONFIG, 0x01);  // soft reset
  delay(5);
  writeReg(reg::REG_BANK_SEL, 0);

  whoami_ = readReg(reg::WHO_AM_I);
  if (whoami_ != kWhoAmI) return false;

  // INT1: push-pull, activo en alto, pulsado.
  writeReg(reg::INT_CONFIG, 0x03);
  // El datasheet pide poner INT_ASYNC_RESET (bit 4) a 0 para que INT1 funcione bien.
  writeReg(reg::INT_CONFIG1, 0x00);
  // Dato listo -> INT1.
  writeReg(reg::INT_SOURCE0, 0x08);

  // Gyro +-2000 dps @ 1 kHz; accel +-8 g @ 1 kHz.
  writeReg(reg::GYRO_CONFIG0, 0x06);
  writeReg(reg::ACCEL_CONFIG0, 0x26);

  // Gyro y accel en modo de bajo ruido. Tras esto no se escribe nada
  // durante 200 us, y el gyro tarda ~45 ms en dar datos validos.
  writeReg(reg::PWR_MGMT0, 0x0F);
  delay(50);
  return true;
}

bool Icm42688::read(ImuSample *out) {
  uint8_t b[kIcmBurstLen];
  readBurst(reg::TEMP_DATA1, b, sizeof(b));
  return icm42688_decode(b, out);
}
