#include <mishmesh/core/InputSources.h>

#ifdef ARDUINO
#include <Arduino.h>
#include <Wire.h>

namespace mishmesh {
namespace {

const uint8_t TCA8418_ADDRESS = 0x34;
const uint8_t REG_CFG = 0x01;
const uint8_t REG_INT_STAT = 0x02;
const uint8_t REG_KEY_LCK_EC = 0x03;
const uint8_t REG_KEY_EVENT_A = 0x04;
const uint8_t REG_GPIO_INT_STAT_1 = 0x11;
const uint8_t REG_GPIO_INT_STAT_2 = 0x12;
const uint8_t REG_GPIO_INT_STAT_3 = 0x13;
const uint8_t REG_GPIO_INT_EN_1 = 0x1A;
const uint8_t REG_GPIO_INT_EN_2 = 0x1B;
const uint8_t REG_GPIO_INT_EN_3 = 0x1C;
const uint8_t REG_KP_GPIO_1 = 0x1D;
const uint8_t REG_KP_GPIO_2 = 0x1E;
const uint8_t REG_KP_GPIO_3 = 0x1F;
const uint8_t REG_GPI_EM_1 = 0x20;
const uint8_t REG_GPI_EM_2 = 0x21;
const uint8_t REG_GPI_EM_3 = 0x22;
const uint8_t REG_GPIO_DIR_1 = 0x23;
const uint8_t REG_GPIO_DIR_2 = 0x24;
const uint8_t REG_GPIO_DIR_3 = 0x25;
const uint8_t REG_GPIO_INT_LVL_1 = 0x26;
const uint8_t REG_GPIO_INT_LVL_2 = 0x27;
const uint8_t REG_GPIO_INT_LVL_3 = 0x28;
const uint8_t REG_DEBOUNCE_DIS_1 = 0x29;
const uint8_t REG_DEBOUNCE_DIS_2 = 0x2A;
const uint8_t REG_DEBOUNCE_DIS_3 = 0x2B;

const uint8_t KEY_COUNT = 12;
const uint8_t TAP_COUNTS[KEY_COUNT] =
    {13, 7, 7, 7, 7, 7, 9, 7, 9, 2, 2, 2};
const char TAP_MAP[KEY_COUNT][13] = {
    {'1', '.', ',', '?', '!', ':', ';', '-', '_', '\\', '/', '(', ')'},
    {'2', 'a', 'b', 'c', 'A', 'B', 'C'},
    {'3', 'd', 'e', 'f', 'D', 'E', 'F'},
    {'4', 'g', 'h', 'i', 'G', 'H', 'I'},
    {'5', 'j', 'k', 'l', 'J', 'K', 'L'},
    {'6', 'm', 'n', 'o', 'M', 'N', 'O'},
    {'7', 'p', 'q', 'r', 's', 'P', 'Q', 'R', 'S'},
    {'8', 't', 'u', 'v', 'T', 'U', 'V'},
    {'9', 'w', 'x', 'y', 'z', 'W', 'X', 'Y', 'Z'},
    {'*', '+'},
    {'0', ' '},
    {'#', '@'},
};

const uint32_t MULTI_TAP_MS = 750;
const uint32_t LONG_PRESS_MS = 2000;

#if defined(MISHMESH_TCA8418_DEBUG) && MISHMESH_TCA8418_DEBUG
#define TCA8418_DEBUG(...)                 \
  do {                                     \
    Serial.printf("[TCA8418] ");           \
    Serial.printf(__VA_ARGS__);            \
    Serial.println();                      \
  } while (0)
#else
#define TCA8418_DEBUG(...) do {} while (0)
#endif

bool matrixKeyIndex(uint8_t key, uint8_t& index) {
  if (key == 0) return false;
  const uint8_t row = (uint8_t)((key - 1) / 10);
  const uint8_t col = (uint8_t)((key - 1) % 10);
  if (row >= 4 || col >= 3) return false;
  index = (uint8_t)(row * 3 + col);
  return true;
}

}  // namespace

bool TCA8418KeyboardSource::writeRegister(uint8_t reg, uint8_t value) {
  _wire->beginTransmission(TCA8418_ADDRESS);
  if (_wire->write(reg) != 1 || _wire->write(value) != 1) return false;
  return _wire->endTransmission() == 0;
}

bool TCA8418KeyboardSource::readRegister(uint8_t reg, uint8_t& value) {
  _wire->beginTransmission(TCA8418_ADDRESS);
  if (_wire->write(reg) != 1 || _wire->endTransmission(false) != 0) return false;
  if (_wire->requestFrom(TCA8418_ADDRESS, (uint8_t)1) != 1 || _wire->available() < 1)
    return false;
  value = (uint8_t)_wire->read();
  return true;
}

bool TCA8418KeyboardSource::begin(::TwoWire& wire) {
  _wire = &wire;
  _detected = false;
  _reportHead = 0;
  _reportCount = 0;
  _activeKey = 0xFF;
  _hasLastTap = false;

  TCA8418_DEBUG("probing I2C address 0x%02X", TCA8418_ADDRESS);
  _wire->beginTransmission(TCA8418_ADDRESS);
  uint8_t status = _wire->endTransmission();
  if (status != 0) {
    TCA8418_DEBUG("probe failed, Wire status=%u", status);
#if defined(MISHMESH_TCA8418_DEBUG) && MISHMESH_TCA8418_DEBUG
    bool foundAddress = false;
    for (uint8_t address = 0x08; address <= 0x77; address++) {
      _wire->beginTransmission(address);
      if (_wire->endTransmission() == 0) {
        TCA8418_DEBUG("I2C scan: ACK at 0x%02X", address);
        foundAddress = true;
      }
    }
    if (!foundAddress) TCA8418_DEBUG("I2C scan: no addresses ACKed");
#endif
    return false;
  }

  const uint8_t init[][2] = {
      {REG_CFG, 0x00},
      {REG_GPIO_DIR_1, 0x00}, {REG_GPIO_DIR_2, 0x00}, {REG_GPIO_DIR_3, 0x00},
      {REG_GPI_EM_1, 0xFF}, {REG_GPI_EM_2, 0xFF}, {REG_GPI_EM_3, 0xFF},
      {REG_GPIO_INT_LVL_1, 0x00}, {REG_GPIO_INT_LVL_2, 0x00}, {REG_GPIO_INT_LVL_3, 0x00},
      {REG_GPIO_INT_EN_1, 0xFF}, {REG_GPIO_INT_EN_2, 0xFF}, {REG_GPIO_INT_EN_3, 0xFF},
      {REG_KP_GPIO_1, 0x0F}, {REG_KP_GPIO_2, 0x07}, {REG_KP_GPIO_3, 0x00},
      {REG_DEBOUNCE_DIS_1, 0x00}, {REG_DEBOUNCE_DIS_2, 0x00}, {REG_DEBOUNCE_DIS_3, 0x00},
  };
  for (uint8_t i = 0; i < sizeof(init) / sizeof(init[0]); i++) {
    if (!writeRegister(init[i][0], init[i][1])) {
      TCA8418_DEBUG("initialization write failed at register 0x%02X",
                    init[i][0]);
      return false;
    }
  }

  uint8_t count = 0;
  if (!readRegister(REG_KEY_LCK_EC, count)) {
    TCA8418_DEBUG("failed to read key event count");
    return false;
  }
  for (uint8_t i = 0; i < (count & 0x0F); i++) {
    uint8_t discarded;
    if (!readRegister(REG_KEY_EVENT_A, discarded)) {
      TCA8418_DEBUG("failed to clear stale key event %u", i);
      return false;
    }
  }

  uint8_t unused;
  if (!readRegister(REG_GPIO_INT_STAT_1, unused) ||
      !readRegister(REG_GPIO_INT_STAT_2, unused) ||
      !readRegister(REG_GPIO_INT_STAT_3, unused) ||
      !writeRegister(REG_INT_STAT, 0x03) ||
      !writeRegister(REG_CFG, 0x01)) {
    TCA8418_DEBUG("failed to clear status or enable keypad scanning");
    return false;
  }

  uint8_t config = 0;
  if (!readRegister(REG_CFG, config)) {
    TCA8418_DEBUG("failed to read configuration after initialization");
    return false;
  }
  if ((config & 0x01) == 0) {
    TCA8418_DEBUG("keypad scanning did not enable (CFG=0x%02X)", config);
    return false;
  }

  _detected = true;
  TCA8418_DEBUG("detected and initialized (CFG=0x%02X)", config);
  return true;
}

bool TCA8418KeyboardSource::enqueue(InputEvent event, char ch) {
  if (event == InputEvent::None && ch == 0) return true;
  if (_reportCount >= REPORT_QUEUE_SIZE) return false;
  uint8_t tail = (uint8_t)((_reportHead + _reportCount) % REPORT_QUEUE_SIZE);
  _reports[tail] = InputReport();
  _reports[tail].event = event;
  _reports[tail].ch = ch;
  _reportCount++;
  return true;
}

bool TCA8418KeyboardSource::dequeue(InputReport& out) {
  if (_reportCount == 0) return false;
  out = _reports[_reportHead];
  _reportHead = (uint8_t)((_reportHead + 1) % REPORT_QUEUE_SIZE);
  _reportCount--;
  return true;
}

void TCA8418KeyboardSource::handleKeyEvent(uint8_t keyEvent, uint32_t now) {
  uint8_t index;
  if (!matrixKeyIndex((uint8_t)(keyEvent & 0x7F), index)) {
    TCA8418_DEBUG("ignored unsupported key event 0x%02X", keyEvent);
    return;
  }
  TCA8418_DEBUG("key event 0x%02X maps to key %u", keyEvent, index + 1);

  if (keyEvent & 0x80) {
    _activeKey = index;
    _pressedAt = now;
    _replacePrevious = _hasLastTap && _lastTapKey == index &&
                       (uint32_t)(now - _lastTapAt) <= MULTI_TAP_MS;
    _activeTapIndex = _replacePrevious
        ? (uint8_t)((_lastTapIndex + 1) % TAP_COUNTS[index]) : 0;
    return;
  }

  if (index != _activeKey) return;
  const uint32_t heldFor = now - _pressedAt;
  _activeKey = 0xFF;

  if (heldFor >= LONG_PRESS_MS) {
    _hasLastTap = false;
    if (index == 0) {
      TCA8418_DEBUG("long press -> Back");
      enqueue(InputEvent::Back);
    } else if (index == 7) {
      TCA8418_DEBUG("long press -> NavDown");
      enqueue(InputEvent::NavDown);
    } else if (index == 9) {
      TCA8418_DEBUG("long press -> Backspace");
      enqueue(InputEvent::None, '\b');
    }
    return;
  }

  if (_replacePrevious) enqueue(InputEvent::None, '\b');
  const char ch = TAP_MAP[index][_activeTapIndex];
  TCA8418_DEBUG("key %u -> character 0x%02X", index + 1,
                (uint8_t)ch);
  enqueue(InputEvent::None, ch);
  _hasLastTap = true;
  _lastTapKey = index;
  _lastTapIndex = _activeTapIndex;
  _lastTapAt = now;
}

bool TCA8418KeyboardSource::poll(InputReport& out) {
  if (!_detected) return false;
  if (dequeue(out)) return true;

  for (uint8_t i = 0; i < 10; i++) {
    uint8_t count = 0;
    if (!readRegister(REG_KEY_LCK_EC, count)) return false;
    if ((count & 0x0F) == 0) return false;

    uint8_t keyEvent = 0;
    if (!readRegister(REG_KEY_EVENT_A, keyEvent)) return false;
    handleKeyEvent(keyEvent, millis());
    if (dequeue(out)) return true;
  }
  return false;
}

}  // namespace mishmesh
#endif
