#include "ms5611.h"

// Comandos del datasheet MS5611-01BA03.
namespace cmd {
constexpr uint8_t RESET = 0x1E;
constexpr uint8_t CONV_D1_4096 = 0x48;
constexpr uint8_t CONV_D2_4096 = 0x58;
constexpr uint8_t ADC_READ = 0x00;
constexpr uint8_t PROM_READ = 0xA0;  // + 2 * direccion (0..7)
}  // namespace cmd

static constexpr uint32_t kConvMs = 10;  // 9.04 ms maximo a OSR 4096
static constexpr uint32_t kStackBytes = 3072;

bool Ms5611::command(uint8_t c) {
  wire_->beginTransmission(addr_);
  wire_->write(c);
  return wire_->endTransmission() == 0;
}

bool Ms5611::readAdc(uint32_t *value) {
  if (!command(cmd::ADC_READ)) return false;
  if (wire_->requestFrom(addr_, (uint8_t)3) != 3) return false;
  uint32_t v = 0;
  for (int i = 0; i < 3; i++) v = (v << 8) | (uint8_t)wire_->read();
  *value = v;
  return v != 0;  // 0 = se leyo antes de terminar la conversion
}

// Arranca una conversion, espera a que termine y lee el resultado.
bool Ms5611::convert(uint8_t conv_cmd, uint32_t *value) {
  if (!command(conv_cmd)) return false;
  vTaskDelay(pdMS_TO_TICKS(kConvMs));
  return readAdc(value);
}

bool Ms5611::begin(TwoWire &wire, uint8_t addr) {
  wire_ = &wire;
  addr_ = addr;
  if (!command(cmd::RESET)) return false;
  delay(3);  // recarga de la PROM: 2.8 ms
  for (int i = 0; i < 8; i++) {
    if (!command(cmd::PROM_READ + 2 * i)) return false;
    if (wire_->requestFrom(addr_, (uint8_t)2) != 2) return false;
    raw_.prom[i] = (uint16_t)((wire_->read() << 8) | wire_->read());
  }
  return ms5611_prom_ok(raw_.prom);
}

void Ms5611::startTask() {
  // Nucleo 0, prioridad baja: el I2C nunca compite con el lazo de vuelo.
  xTaskCreatePinnedToCore(taskEntry, "baro", kStackBytes, this, 2, nullptr, 0);
}

void Ms5611::taskEntry(void *self) { static_cast<Ms5611 *>(self)->run(); }

void Ms5611::run() {
  for (;;) {
    uint32_t d1 = 0, d2 = 0;
    if (!convert(cmd::CONV_D2_4096, &d2) || !convert(cmd::CONV_D1_4096, &d1)) {
      vTaskDelay(pdMS_TO_TICKS(20));  // el lazo detecta que no hay muestras nuevas
      continue;
    }
    portENTER_CRITICAL(&mux_);
    raw_.d1 = d1;
    raw_.d2 = d2;
    seq_++;
    portEXIT_CRITICAL(&mux_);
  }
}

bool Ms5611::latest(BaroRaw *out, uint32_t *seq) {
  portENTER_CRITICAL(&mux_);
  *out = raw_;
  *seq = seq_;
  portEXIT_CRITICAL(&mux_);
  return *seq != 0;
}
