#include <HardwareSerial.h>

#include <cmath>

#include "frame_safety.hpp"
#include "serial_protocol.hpp"

namespace {

// This is a dedicated MD10C sketch.  It is intentionally not a replacement
// for Docs/firm1/firm1.ino, which controls the watercraft's four ESCs.
constexpr uint8_t kPwmPins[] = {18, 17, 16};       // J5, J4, J3
constexpr uint8_t kDirectionPins[] = {25, 26, 27};  // J6 G, Y, R
constexpr size_t kMotorCount = 3;
constexpr uint32_t kPwmFrequencyHz = 20000;
// 20 kHz is within the MD10C's specified PWM range.  At the ESP32 80 MHz
// APB LEDC source, 12-bit would require 81.92 MHz and cannot be configured;
// 11-bit needs 40.96 MHz and has margin for a valid LEDC divider.
constexpr uint8_t kPwmResolutionBits = 11;
constexpr uint32_t kCommandTimeoutMs = 250;
constexpr uint32_t kFrameInterByteTimeoutMs = 50;
constexpr uint32_t kFrameTotalTimeoutMs = 50;
constexpr uint8_t kUnusedPwmPin = 4;
constexpr uint8_t kFetPin = 14;
constexpr uint8_t kRelayPin = 15;
constexpr unsigned long kSerialBaudRate = 115200;
constexpr size_t kSerialBytesPerLoop = 128;
constexpr float kDutyLimit = 0.50F;
constexpr float kCalibrationDutyLimit = 0.15F;
constexpr uint32_t kCalibrationPulseLimitMs = 1000;
constexpr uint8_t kEmergencyStopMask = 1U << 3;

// SAFETY INTERLOCK: retain false until the complete low-duty polarity test is
// signed off.  Releasing this firmware interlock is necessary but not
// sufficient: the host YAML has a second confirmation interlock.
constexpr bool kMotorOutputEnabled = false;

// Calibration is a distinct, deliberately limited mode.  It may never be
// compiled together with normal output, and remains off by default.
constexpr bool kCalibrationOutputEnabled = false;
static_assert(!(kMotorOutputEnabled && kCalibrationOutputEnabled),
  "Normal and calibration motor output modes are mutually exclusive");

// Positive tangential wheel direction is an assumption.  Calibrate each
// value separately with the wheels clear of the floor.  Do not infer this
// mapping from an MD10C terminal label or the motor wire colours.
constexpr bool kDirectionInverted[] = {false, false, false};

// float32[4] signed duty ratios + control flags; channel four is unused.
constexpr size_t kWireChannelCount = 4;
constexpr size_t kPayloadSize = kWireChannelCount * sizeof(float) + sizeof(uint8_t);
constexpr size_t kRawFrameSize =
  serial_protocol::kHeaderSize + kPayloadSize + serial_protocol::kCrcSize;
static_assert(sizeof(float) == 4, "Protocol requires 32-bit float");
static_assert(kRawFrameSize <= serial_protocol::kMaximumRawFrameSize,
  "Command exceeds protocol frame limit");

uint8_t encoded_frame[serial_protocol::kMaximumEncodedFrameSize];
size_t encoded_frame_length = 0;
omni_md10c3::FrameRecoveryState frame_recovery_state;
unsigned long last_valid_command_time_ms = 0;
unsigned long last_partial_frame_byte_time_ms = 0;
unsigned long partial_frame_start_time_ms = 0;
bool has_valid_command = false;
bool has_partial_frame = false;
bool pwm_hardware_ready = false;
bool pwm_hardware_initialization_failed = false;
bool pwm_attached[kMotorCount] = {false, false, false};
bool last_direction_high[kMotorCount] = {false, false, false};
int32_t applied_pwm[kMotorCount] = {0, 0, 0};
bool calibration_pulse_active = false;
bool calibration_pulse_latched = false;
unsigned long calibration_pulse_start_time_ms = 0;

// Keep the sketch compatible with the same Arduino ESP32 toolchain family as
// the existing watercraft firmware.  std::clamp is C++17-only and is not
// available in every supported Arduino core toolchain.
float clampDuty(float duty, float limit = kDutyLimit)
{
  if (duty > limit) {
    return limit;
  }
  if (duty < -limit) {
    return -limit;
  }
  return duty;
}

void forcePinsLowAndDetachPwm()
{
  for (size_t i = 0; i < kMotorCount; ++i) {
    if (pwm_attached[i]) {
      ledcWrite(kPwmPins[i], 0);
      ledcDetach(kPwmPins[i]);
      pwm_attached[i] = false;
    }
    pinMode(kPwmPins[i], OUTPUT);
    digitalWrite(kPwmPins[i], LOW);
    pinMode(kDirectionPins[i], OUTPUT);
    digitalWrite(kDirectionPins[i], LOW);
    last_direction_high[i] = false;
  }
}

void enterSafeState()
{
  digitalWrite(kFetPin, LOW);
  for (size_t i = 0; i < kMotorCount; ++i) {
    if (pwm_attached[i]) {
      ledcWrite(kPwmPins[i], 0);
    } else {
      pinMode(kPwmPins[i], OUTPUT);
      digitalWrite(kPwmPins[i], LOW);
    }
    digitalWrite(kDirectionPins[i], LOW);
    last_direction_high[i] = false;
    applied_pwm[i] = 0;
  }
}

void discardPartialFrameAndStop()
{
  encoded_frame_length = 0;
  has_partial_frame = false;
  // A delayed suffix cannot become a valid command.  Consume input until its
  // delimiter, then accept only a newly framed command.
  frame_recovery_state.discardUntilDelimiter();
  enterSafeState();
}

bool configurePins()
{
  digitalWrite(kFetPin, LOW);
  pinMode(kFetPin, OUTPUT);
  pinMode(kRelayPin, INPUT_PULLUP);
  digitalWrite(kUnusedPwmPin, LOW);
  pinMode(kUnusedPwmPin, OUTPUT);
  for (size_t i = 0; i < kMotorCount; ++i) {
    pinMode(kPwmPins[i], OUTPUT);
    digitalWrite(kPwmPins[i], LOW);
    pinMode(kDirectionPins[i], OUTPUT);
    digitalWrite(kDirectionPins[i], LOW);
  }
  for (size_t i = 0; i < kMotorCount; ++i) {
    if (!ledcAttach(kPwmPins[i], kPwmFrequencyHz, kPwmResolutionBits)) {
      pwm_hardware_initialization_failed = true;
      forcePinsLowAndDetachPwm();
      return false;
    }
    pwm_attached[i] = true;
    if (!ledcWrite(kPwmPins[i], 0)) {
      pwm_hardware_initialization_failed = true;
      forcePinsLowAndDetachPwm();
      return false;
    }
  }
  return true;
}

void applyDuty(const float (&duty)[kMotorCount])
{
  if (!pwm_hardware_ready || pwm_hardware_initialization_failed ||
    (!kMotorOutputEnabled && !kCalibrationOutputEnabled))
  {
    enterSafeState();
    return;
  }

  size_t active_motor_count = 0;
  for (size_t i = 0; i < kMotorCount; ++i) {
    if (std::fabs(duty[i]) > 0.0F) {
      ++active_motor_count;
    }
  }

  if (kCalibrationOutputEnabled) {
    // Calibration only permits one wheel and a bounded pulse.  A zero or
    // emergency frame is required before the next pulse can begin.
    if (active_motor_count == 0U) {
      calibration_pulse_active = false;
      calibration_pulse_latched = false;
      enterSafeState();
      return;
    }
    if (active_motor_count != 1U || calibration_pulse_latched) {
      enterSafeState();
      return;
    }
    const unsigned long now = millis();
    if (!calibration_pulse_active) {
      calibration_pulse_active = true;
      calibration_pulse_start_time_ms = now;
    } else if (now - calibration_pulse_start_time_ms >= kCalibrationPulseLimitMs) {
      calibration_pulse_latched = true;
      enterSafeState();
      return;
    }
  }

  const float active_duty_limit = kCalibrationOutputEnabled ?
    kCalibrationDutyLimit : kDutyLimit;
  digitalWrite(kFetPin, HIGH);
  for (size_t i = 0; i < kMotorCount; ++i) {
    const float clamped = clampDuty(duty[i], active_duty_limit);
    const int32_t target = static_cast<int32_t>(clamped * ((1U << kPwmResolutionBits) - 1U));
    const int32_t next = omni_md10c3::stepPwm(applied_pwm[i], target, kPwmResolutionBits);
    if (next != 0 && applied_pwm[i] == 0) {
      // Positive duty matches the tested firmware: DIR low.
      const bool direction_high = (next < 0) ^ kDirectionInverted[i];
      if (direction_high != last_direction_high[i]) {
        if (!ledcWrite(kPwmPins[i], 0)) {
          pwm_hardware_initialization_failed = true;
          enterSafeState();
          forcePinsLowAndDetachPwm();
          return;
        }
        digitalWrite(kDirectionPins[i], direction_high ? HIGH : LOW);
        last_direction_high[i] = direction_high;
      }
    }
    applied_pwm[i] = next;
    if (!ledcWrite(kPwmPins[i], static_cast<uint32_t>(next < 0 ? -next : next))) {
      pwm_hardware_initialization_failed = true;
      enterSafeState();
      forcePinsLowAndDetachPwm();
      return;
    }
  }
}

// Reply: COBS(version, type 0x82, echoed sequence, length, four applied
// signed duties, relay bit, CRC) + delimiter.  This reports PWM counts,
// not motor current, wheel speed, or a measurement of the output waveform.
void reportStatus(const uint8_t * command)
{
  uint8_t raw[serial_protocol::kHeaderSize + kPayloadSize + serial_protocol::kCrcSize] = {};
  raw[0] = serial_protocol::kVersion;
  raw[1] = 0x82;
  raw[2] = command[2];
  raw[3] = command[3];
  raw[4] = kPayloadSize;
  for (size_t i = 0; i < kMotorCount; ++i) {
    const float duty = static_cast<float>(applied_pwm[i]) /
      static_cast<float>((1U << kPwmResolutionBits) - 1U);
    uint32_t bits = 0;
    std::memcpy(&bits, &duty, sizeof(bits));
    for (size_t j = 0; j < sizeof(bits); ++j) {
      raw[serial_protocol::kHeaderSize + i * sizeof(float) + j] =
        static_cast<uint8_t>(bits >> (8U * j));
    }
  }
  raw[serial_protocol::kHeaderSize + kWireChannelCount * sizeof(float)] =
    digitalRead(kRelayPin) == HIGH ? 0x01 : 0x00;
  const size_t crc_offset = sizeof(raw) - serial_protocol::kCrcSize;
  const uint16_t crc = serial_protocol::crc16CcittFalse(raw, crc_offset);
  raw[crc_offset] = static_cast<uint8_t>(crc);
  raw[crc_offset + 1] = static_cast<uint8_t>(crc >> 8U);

  uint8_t encoded[sizeof(raw) + 2] = {};
  size_t code_index = 0;
  size_t write_index = 1;
  uint8_t code = 1;
  for (size_t i = 0; i < sizeof(raw); ++i) {
    if (raw[i] == 0) {
      encoded[code_index] = code;
      code_index = write_index++;
      code = 1;
    } else {
      encoded[write_index++] = raw[i];
      ++code;
    }
  }
  encoded[code_index] = code;
  encoded[write_index++] = 0;
  Serial.write(encoded, write_index);
}

bool processCommand(const uint8_t * raw, size_t raw_length)
{
  if (raw_length != kRawFrameSize || raw[0] != serial_protocol::kVersion ||
    raw[1] != static_cast<uint8_t>(serial_protocol::MessageType::kOmniMd10c3Duty) ||
    raw[4] != kPayloadSize)
  {
    return false;
  }

  const uint16_t received_crc = serial_protocol::readUint16Le(
    raw + raw_length - serial_protocol::kCrcSize);
  const uint16_t calculated_crc = serial_protocol::crc16CcittFalse(
    raw, raw_length - serial_protocol::kCrcSize);
  if (received_crc != calculated_crc) {
    return false;
  }

  const uint8_t * payload = raw + serial_protocol::kHeaderSize;
  float duty[kMotorCount];
  for (size_t i = 0; i < kMotorCount; ++i) {
    duty[i] = serial_protocol::readFloat32Le(payload + i * sizeof(float));
    if (!std::isfinite(duty[i])) {
      return false;
    }
    // The firmware owns a second, non-bypassable duty boundary even if a
    // faulty or older host sends a larger finite value.
    duty[i] = clampDuty(duty[i]);
  }
  // The unused channel must still be a finite value.
  if (!std::isfinite(serial_protocol::readFloat32Le(payload + kMotorCount * sizeof(float)))) {
    return false;
  }
  const uint8_t flags = payload[kWireChannelCount * sizeof(float)];

  has_valid_command = true;
  last_valid_command_time_ms = millis();
  frame_recovery_state.onValidCommand();
  if ((flags & kEmergencyStopMask) != 0U) {
    calibration_pulse_active = false;
    calibration_pulse_latched = false;
    enterSafeState();
  } else {
    applyDuty(duty);
  }
  reportStatus(raw);
  return true;
}

void processEncodedFrame()
{
  uint8_t raw[serial_protocol::kMaximumRawFrameSize];
  size_t raw_length = 0;
  const bool decoded = serial_protocol::cobsDecode(
    encoded_frame, encoded_frame_length, raw, sizeof(raw), raw_length);
  if (!decoded || !processCommand(raw, raw_length)) {
    // A malformed or non-finite command is a stop condition, not merely a
    // dropped update.  It deliberately does not refresh the communication
    // watchdog, so continued corruption remains stopped.
    enterSafeState();
  }
}

void processSerialInput()
{
  size_t processed_bytes = 0;
  while (Serial.available() > 0 && processed_bytes < kSerialBytesPerLoop) {
    const int received = Serial.read();
    if (received < 0) {
      break;
    }
    ++processed_bytes;
    const uint8_t byte = static_cast<uint8_t>(received);
    if (byte == 0) {
      if (frame_recovery_state.onDelimiter() && encoded_frame_length > 0) {
        processEncodedFrame();
      }
      encoded_frame_length = 0;
      has_partial_frame = false;
      continue;
    }
    if (!frame_recovery_state.acceptsData()) {
      continue;
    }
    if (encoded_frame_length >= sizeof(encoded_frame)) {
      encoded_frame_length = 0;
      has_partial_frame = false;
      discardPartialFrameAndStop();
      continue;
    }
    const unsigned long now = millis();
    if (!has_partial_frame) {
      partial_frame_start_time_ms = now;
    }
    encoded_frame[encoded_frame_length++] = byte;
    has_partial_frame = true;
    last_partial_frame_byte_time_ms = now;
  }
}

void enforceSafety()
{
  const unsigned long now = millis();
  const bool command_timed_out = has_valid_command &&
    omni_md10c3::elapsedAtLeast(now, last_valid_command_time_ms, kCommandTimeoutMs);
  if (command_timed_out) {
    enterSafeState();
  }
  // Discard a partial only as the watchdog crosses into timeout.  Once its
  // delimiter has been consumed, a fresh command may be received across
  // multiple loop iterations and clear the watchdog normally.
  if (frame_recovery_state.onWatchdog(command_timed_out, has_partial_frame) ||
    omni_md10c3::partialFrameExpired(
      has_partial_frame, now, partial_frame_start_time_ms, last_partial_frame_byte_time_ms,
      kFrameInterByteTimeoutMs, kFrameTotalTimeoutMs))
  {
    discardPartialFrameAndStop();
  }
  if (omni_md10c3::calibrationPulseExpired(
      kCalibrationOutputEnabled, calibration_pulse_active, now,
      calibration_pulse_start_time_ms, kCalibrationPulseLimitMs))
  {
    calibration_pulse_latched = true;
    enterSafeState();
  }
}

}  // namespace

void setup()
{
  pwm_hardware_ready = configurePins();
  enterSafeState();
  Serial.begin(kSerialBaudRate);
}

void loop()
{
  enforceSafety();
  processSerialInput();
}
