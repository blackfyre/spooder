#include "board_i2c.h"

#include <driver/i2c_master.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// The shared output value commits on the transport's OK, which must be the
// driver's own success code: board_i2c's callback returns esp_err_t as it is.
static_assert(expander_output::OK == ESP_OK, "expander_output::OK must equal ESP_OK");

namespace board_i2c
{

constexpr i2c_port_num_t PORT = I2C_NUM_0;
constexpr gpio_num_t SCL_PIN = GPIO_NUM_7;
constexpr gpio_num_t SDA_PIN = GPIO_NUM_8;
constexpr uint32_t CLOCK_HZ = 100000; // as Waveshare's examples (Arduino's default)
constexpr int TRANSFER_TIMEOUT_MS = 50;
constexpr uint16_t AXP2101_ADDRESS = 0x34;
constexpr uint16_t TCA9554_ADDRESS = 0x20;
// TCA9554 registers.
constexpr uint8_t TCA_INPUT_PORT = 0x00;
constexpr uint8_t TCA_OUTPUT_PORT = 0x01;
constexpr uint8_t TCA_CONFIGURATION = 0x03; // 1 = input, 0 = output

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t pmu;
static i2c_master_dev_handle_t expander;
static SemaphoreHandle_t mutex;
// The expander's output register as last accepted, and whether it has been
// read yet. Guarded by mutex.
static expander_output::State outputState;
static bool seeded;

namespace
{

// Holds the mutex for one transaction.
class Lock
{
public:
  explicit Lock(uint32_t timeoutMs) : held_(xSemaphoreTake(mutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE) {}
  ~Lock()
  {
    if (held_)
      xSemaphoreGive(mutex);
  }
  Lock(const Lock &) = delete;
  Lock &operator=(const Lock &) = delete;
  bool held() const { return held_; }

private:
  bool held_;
};

esp_err_t readRegister(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t &value)
{
  return i2c_master_transmit_receive(dev, &reg, 1, &value, 1, TRANSFER_TIMEOUT_MS);
}

esp_err_t writeRegister(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t value)
{
  const uint8_t bytes[2] = {reg, value};
  return i2c_master_transmit(dev, bytes, sizeof(bytes), TRANSFER_TIMEOUT_MS);
}

// expander_output's transport: the candidate to the output register, the
// driver's status returned unconverted.
int transmitOutputs(void *, uint8_t value)
{
  return writeRegister(expander, TCA_OUTPUT_PORT, value);
}

// Call with the mutex held.
esp_err_t seedLocked()
{
  uint8_t readBack = 0;
  esp_err_t err = readRegister(expander, TCA_OUTPUT_PORT, readBack);
  if (err != ESP_OK)
    return err;
  outputState.seed(readBack);
  seeded = true;
  return ESP_OK;
}

esp_err_t addDevice(uint16_t address, i2c_master_dev_handle_t &dev)
{
  i2c_device_config_t cfg = {};
  cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  cfg.device_address = address;
  cfg.scl_speed_hz = CLOCK_HZ;
  return i2c_master_bus_add_device(bus, &cfg, &dev);
}

} // namespace

esp_err_t start()
{
  if (mutex == nullptr)
  {
    i2c_master_bus_config_t cfg = {};
    cfg.i2c_port = PORT;
    cfg.sda_io_num = SDA_PIN;
    cfg.scl_io_num = SCL_PIN;
    cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    cfg.glitch_ignore_cnt = 7;
    cfg.flags.enable_internal_pullup = true; // beside the board's own
    esp_err_t err = i2c_new_master_bus(&cfg, &bus);
    if (err != ESP_OK)
      return err;
    err = addDevice(AXP2101_ADDRESS, pmu);
    if (err == ESP_OK)
      err = addDevice(TCA9554_ADDRESS, expander);
    SemaphoreHandle_t created = err == ESP_OK ? xSemaphoreCreateMutex() : nullptr;
    if (err == ESP_OK && created == nullptr)
      err = ESP_ERR_NO_MEM;
    if (err != ESP_OK)
    {
      // Leaves nothing behind, so a later start() can try again: the bus
      // can be deleted only once its devices are.
      if (expander != nullptr)
        i2c_master_bus_rm_device(expander);
      if (pmu != nullptr)
        i2c_master_bus_rm_device(pmu);
      i2c_del_master_bus(bus);
      expander = nullptr;
      pmu = nullptr;
      bus = nullptr;
      return err;
    }
    mutex = created;
  }
  Lock lock(TRANSFER_TIMEOUT_MS);
  if (!lock.held())
    return ESP_ERR_TIMEOUT;
  return seeded ? ESP_OK : seedLocked();
}

esp_err_t pmuRead(uint8_t reg, uint8_t &value, uint32_t timeoutMs)
{
  if (mutex == nullptr)
    return ESP_ERR_INVALID_STATE;
  Lock lock(timeoutMs);
  if (!lock.held())
    return ESP_ERR_TIMEOUT;
  return readRegister(pmu, reg, value);
}

esp_err_t pmuWrite(uint8_t reg, uint8_t value, uint32_t timeoutMs)
{
  if (mutex == nullptr)
    return ESP_ERR_INVALID_STATE;
  Lock lock(timeoutMs);
  if (!lock.held())
    return ESP_ERR_TIMEOUT;
  return writeRegister(pmu, reg, value);
}

esp_err_t expanderConfigure(uint8_t pinsOut, uint32_t timeoutMs)
{
  if (mutex == nullptr)
    return ESP_ERR_INVALID_STATE;
  Lock lock(timeoutMs);
  if (!lock.held())
    return ESP_ERR_TIMEOUT;
  return writeRegister(expander, TCA_CONFIGURATION, (uint8_t)~pinsOut);
}

esp_err_t expanderWriteOutputs(uint8_t mask, uint8_t levels, uint32_t timeoutMs)
{
  if (mutex == nullptr)
    return ESP_ERR_INVALID_STATE;
  Lock lock(timeoutMs);
  if (!lock.held())
    return ESP_ERR_TIMEOUT;
  if (!seeded)
  {
    esp_err_t err = seedLocked();
    if (err != ESP_OK)
      return err;
  }
  return outputState.write(mask, levels, transmitOutputs, nullptr);
}

esp_err_t expanderReadInputs(uint8_t &levels, uint32_t timeoutMs)
{
  if (mutex == nullptr)
    return ESP_ERR_INVALID_STATE;
  Lock lock(timeoutMs);
  if (!lock.held())
    return ESP_ERR_TIMEOUT;
  return readRegister(expander, TCA_INPUT_PORT, levels);
}

} // namespace board_i2c
