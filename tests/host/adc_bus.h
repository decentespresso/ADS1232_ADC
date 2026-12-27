#pragma once
#include <ADS1232_ADC.h>
#include <cassert>
#include <deque>

constexpr uint8_t DOUT = 11, SCK = 12, PDWN = 13, A0_PIN = 14;

struct Conversion {
    uint64_t readyAt;
    long code;
};

struct Bus {
    uint64_t us = 0;
    unsigned long epoch = 0;
    int clocks = 0;
    int bit = 0;
    int stateLocks = 0;
    bool powered = false;
    bool clockHigh = false;
    bool channel = false;
    bool stuckLow = false;
    bool missHigh = false;
    bool failCommit = false;
    bool failStateLock = false;
    bool failIoLock = false;
    bool loseReady = false;
    bool ioLocked = false;
    std::deque<Conversion> conversions;

    void queue(long code, unsigned long afterUs = 0) {
        conversions.push_back({us + afterUs, code});
    }

    bool ready() const {
        return powered && !conversions.empty() && conversions.front().readyAt <= us;
    }
};

Bus bus;

unsigned long micros() { return static_cast<unsigned long>(bus.us); }
unsigned long millis() { return bus.epoch + static_cast<unsigned long>(bus.us / 1000); }
void delay(unsigned long ms) { bus.us += uint64_t(ms) * 1000; }
void delayMicroseconds(unsigned long us) { bus.us += us; }
void yield() { bus.us += 100; }
void pinMode(uint8_t, uint8_t) {}

void digitalWrite(uint8_t pin, uint8_t value) {
    if (pin == PDWN) {
        bus.powered = value;
        if (!value) bus.bit = 0;
        return;
    }
    if (pin == A0_PIN) {
        bus.channel = value;
        return;
    }
    assert(pin == SCK);
    if (value && !bus.clockHigh && bus.powered) {
        assert(bus.ioLocked && (bus.ready() || bus.stuckLow));
        ++bus.clocks;
        if (++bus.bit == 25) {
            bus.bit = 0;
            if (bus.ready()) bus.conversions.pop_front();
            if (bus.missHigh) bus.stuckLow = true;
            if (bus.failCommit) {
                bus.failStateLock = true;
                bus.failCommit = false;
            }
        }
    }
    bus.clockHigh = value;
}

int digitalRead(uint8_t pin) {
    if (pin == A0_PIN) return bus.channel;
    assert(pin == DOUT);
    if (bus.stuckLow) return LOW;
    if (!bus.ready()) return HIGH;
    if (!bus.bit) return LOW;
    return (uint32_t(bus.conversions.front().code) >> (24 - bus.bit)) & 1;
}

// Each driver instance creates its state mutex before the I/O mutex.
SemaphoreHandle_t xSemaphoreCreateMutex() {
    static unsigned int created = 0;
    return new Mutex{created++ % 2 == 0, false};
}

int xSemaphoreTake(SemaphoreHandle_t mutex, TickType_t timeout) {
    assert(!mutex->held);
    if (mutex->state) ++bus.stateLocks;
    bool& fail = mutex->state ? bus.failStateLock : bus.failIoLock;
    if (fail) {
        fail = false;
        delay(timeout);
        return 0;
    }
    if (!mutex->state) {
        bus.ioLocked = true;
        if (bus.loseReady) {
            bus.loseReady = false;
            assert(bus.ready());
            bus.conversions.pop_front();
        }
    }
    mutex->held = true;
    return pdTRUE;
}

int xSemaphoreGive(SemaphoreHandle_t mutex) {
    assert(mutex->held);
    if (!mutex->state) bus.ioLocked = false;
    mutex->held = false;
    return pdTRUE;
}

struct Fixture {
    ADS1232_ADC scale{DOUT, SCK, PDWN, A0_PIN, ADS1232_BUFFER_SIZE};
    explicit Fixture(int samples, unsigned long epoch = 0) {
        bus = Bus{};
        bus.epoch = epoch;
        scale.begin();
        scale.setSamplesInUse(samples);
    }
    ~Fixture() { scale.end(); }

    void sample(long code, unsigned long interval = 100) {
        delay(interval);
        bus.queue(code);
        const int before = bus.clocks;
        assert(scale.update() == 1);
        assert(bus.clocks == before + 25 && bus.bit == 0 && !bus.clockHigh);
    }
};
