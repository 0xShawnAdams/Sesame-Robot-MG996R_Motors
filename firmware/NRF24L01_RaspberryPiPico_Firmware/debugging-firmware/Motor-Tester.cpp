#include "hardware/pwm.h"
#include "pico/stdlib.h"
#include <cstdint>
#include <cstring>

const uint Servo_L1_Pin = 8;
const uint Servo_L2_Pin = 9;
const uint Servo_R1_Pin = 10;
const uint Servo_R2_Pin = 11;
const uint Servo_L3_pin = 12;
const uint Servo_L4_pin = 13;
const uint Servo_R3_Pin = 14;
const uint Servo_R4_Pin = 15;

// Track which GPIO pins have already been initialized for PWM (Pico has
// GP0–GP29)
bool pwm_initialized[30] = {false};

// Initialize a GPIO pin for 50Hz servo PWM (assuming 125MHz system clock)
void init_servo_pin(uint pin) {
  if (pin >= 30 || pwm_initialized[pin]) {
    return;
  }

  gpio_set_function(pin, GPIO_FUNC_PWM);
  uint slice_num = pwm_gpio_to_slice_num(pin);

  pwm_config config = pwm_get_default_config();
  pwm_config_set_clkdiv(&config, 64.0f);
  pwm_config_set_wrap(&config, 39062); // 50Hz period (20,000us)
  pwm_init(slice_num, &config, true);

  pwm_initialized[pin] = true;
}

// Set pulse width in microseconds (typically 500 to 2500)
void set_servo_pulse(uint pin, uint16_t pulse_us) {
  if (pin >= 30)
    return;

  // Lazy-initialize the pin if it hasn't been used yet
  init_servo_pin(pin);

  // 1 tick = 0.512us -> level = pulse_us * 1.953125
  uint16_t level = (uint16_t)(pulse_us * 1.953125f);
  pwm_set_gpio_level(pin, level);
}

int main() {
  stdio_init_all();

  char buffer[64];
  size_t idx = 0;

  printf("Ready. Send '<pin> <pulse_us>' (e.g., '0 1500'):\n");

  while (true) {
    // Non-blocking read (timeout of 1000 microseconds)
    int c = getchar_timeout_us(1000);

    if (c != PICO_ERROR_TIMEOUT) {
      // Check for end of line (Enter key)
      if (c == '\n' || c == '\r') {
        if (idx > 0) {
          buffer[idx] = '\0'; // Null-terminate the string

          uint pin = 0;
          uint pulse_us = 0;

          // Parse two unsigned integers separated by whitespace or a comma
          if (sscanf(buffer, "%u %u", &pin, &pulse_us) == 2 ||
              sscanf(buffer, "%u,%u", &pin, &pulse_us) == 2) {

            // Safety clamp to protect servo gears (500us to 2500us)
            if (pulse_us < 500)
              pulse_us = 500;
            if (pulse_us > 2500)
              pulse_us = 2500;

            if (pin < 30) {
              set_servo_pulse(pin, (uint16_t)pulse_us);
              printf("OK -> GP%u set to %uus\n", pin, pulse_us);
            } else {
              printf("Error: Pin %u out of range (0-29)\n", pin);
            }
          } else {
            printf("Invalid format: '%s'. Use '<pin> <pulse_us>'\n", buffer);
          }

          idx = 0; // Reset buffer for next command
        }
      }
      // Store character if buffer isn't full
      else if (idx < sizeof(buffer) - 1) {
        buffer[idx++] = (char)c;
      }
    }
  }
}
