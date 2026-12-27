#pragma once
#include <climits>
#include <cmath>
#include <cstddef>
#include <cstdint>

using std::isfinite;
constexpr uint8_t LOW = 0, HIGH = 1, INPUT = 0, OUTPUT = 1;

unsigned long micros();
unsigned long millis();
void delay(unsigned long ms);
void delayMicroseconds(unsigned long us);
void yield();
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t value);
int digitalRead(uint8_t pin);
