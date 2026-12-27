#include "adc_bus.h"

static void checkFrames() {
    Fixture f(1);
    auto& scale = f.scale;
    scale.setCalFactor(-1000);
    for (long code : {-8388607L, -1000L, -1L, 0L, 1000L, 8388606L}) {
        f.sample(code);
        auto info = scale.getDebugInfo();
        assert(info.rawValue == code && !info.frameError && !info.dataOutOfRange);
        assert(std::fabs(scale.getData() + float(code) / 1000.0f) < 0.002f);
    }

    auto last = scale.getDebugInfo();
    bus.stuckLow = true;
    const int before = bus.clocks;
    assert(!scale.update() && bus.clocks == before + 25);
    auto failed = scale.getDebugInfo();
    assert(failed.frameError && !failed.validSamples && std::isnan(scale.getData()));
    assert(failed.conversionSequence == last.conversionSequence);
    assert(failed.lastConversionTimestamp == last.lastConversionTimestamp);
    delay(DEFAULT_SIGNAL_TIMEOUT_MS + 1);
    assert(!scale.update() && scale.getSignalTimeoutFlag());
    assert(!scale.refreshDataSet());
    assert(scale.getNewCalibration(100) == -1000);
    scale.powerDown();
    const int stopped = bus.clocks;
    assert(!scale.update() && bus.clocks == stopped && bus.clockHigh);
    scale.powerUp();

    bus.stuckLow = false;
    f.sample(0);
    assert(scale.getData() == 0 && !scale.getSignalTimeoutFlag());
    assert(!scale.getDebugInfo().frameError);

    bus.queue(12345);
    bus.missHigh = true;
    assert(!scale.update() && scale.getDebugInfo().frameError);
    assert(scale.getDebugInfo().rawValue == 0);
}

static void checkClipping() {
    for (long rail : {-8388608L, 8388607L}) {
        Fixture f(2);
        auto& scale = f.scale;
        scale.setTareOffset(1234);
        scale.tareFreshNoDelay();
        f.sample(1000);
        bus.queue(rail);
        assert(scale.update() == 2);
        auto info = scale.getDebugInfo();
        assert(info.dataOutOfRange && info.rawValue == rail && !info.validSamples);
        assert(info.conversionSequence == 1 && std::isnan(scale.getData()));
        assert(!scale.getTareStatus() && scale.getTareOffset() == 1234);
        f.sample(2000);
        assert(scale.getData() == 766 && !scale.getTareStatus());
        f.sample(2200);
        assert(scale.getTareStatus() && !scale.getTareStatus());
        assert(scale.getTareOffset() == 2100 && scale.getData() == 0);

        bus.queue(1000);
        bus.queue(rail, 100000);
        assert(!scale.refreshDataSet());
        scale.tareNoDelay();
        assert(!scale.getTareStatus() && scale.getTareOffset() == 2100);
        assert(scale.getDebugInfo().dataOutOfRange);
        scale.setSamplesInUse(2);
        assert(scale.getDebugInfo().dataOutOfRange && std::isnan(scale.getData()));
        f.sample(2100);
        assert(!scale.getDebugInfo().dataOutOfRange && scale.getData() == 0);
    }
}

static void checkCalibration() {
    Fixture f(1);
    auto& scale = f.scale;
    scale.setCalFactor(900);
    scale.setTareOffset(50000);
    f.sample(-50000);
    const int before = bus.stateLocks;
    const float factor = scale.getNewCalibration(100);
    assert(bus.stateLocks == before + 1);
    assert(std::fabs(factor + 1000) < 0.001f && factor == scale.getCalFactor());
    assert(std::fabs(scale.getData() - 100) < 0.001f);
    for (float mass : {NAN, INFINITY, -1.0f, 0.0f, 200000.0f}) {
        assert(scale.getNewCalibration(mass) == factor);
    }
    bus.failStateLock = true;
    assert(std::isnan(scale.getNewCalibration(50)));
    assert(scale.getCalFactor() == factor);
    delay(500);
    assert(scale.getNewCalibration(50) == factor);
    bus.queue(8388607);
    assert(scale.update() == 2 && scale.getNewCalibration(50) == factor);
    scale.setReverseOutput(true);
    f.sample(-100000);
    assert(scale.getDebugInfo().rawValue == 100000 && scale.getTareOffset() == 0);
    assert(std::fabs(scale.getNewCalibration(100) - 1000) < 0.001f);
}

static void checkDiscontinuities() {
    Fixture f(4);
    auto& scale = f.scale;
    scale.setCalFactor(1000);
    scale.setTareOffset(1000);
    for (int i = 0; i < 4; ++i) f.sample(1000);
    assert(scale.getDebugInfo().validSamples == 4);
    f.sample(11000, 1000);
    assert(scale.getDebugInfo().validSamples == 1);
    assert(scale.getData() == 10 && scale.getTareOffset() == 1000);
    assert(scale.getConversionTime() == 0);

    scale.tareFreshNoDelay();
    f.sample(1000);
    f.sample(1000);
    f.sample(11000, DEFAULT_SIGNAL_TIMEOUT_MS + 1);
    f.sample(11000);
    assert(!scale.getTareStatus());
    f.sample(11000);
    f.sample(11000);
    assert(scale.getTareStatus() && scale.getTareOffset() == 11000);
    assert(scale.getSPS() > 9.9f);
    scale.setChannelInUse(1);
    assert(scale.getChannelInUse() == 1);
    assert(!scale.getDebugInfo().validSamples && scale.getSPS() == 0);

    scale.setSignalTimeoutMs(500);
    f.sample(2000);
    f.sample(2000, 400);
    assert(scale.getDebugInfo().validSamples == 2);
    delay(501);
    scale.tareNoDelay();
    assert(!scale.getTareStatus() && scale.getTareOffset() == 11000);
}

static void checkSleepBaseline() {
    Fixture f(2);
    auto& scale = f.scale;
    f.sample(100000);
    f.sample(100000);
    // OpenScale displays "Off" for a second before it saves the wake baseline.
    delay(1000);
    ADS1232DebugInfo info{};
    float weight;
    assert(!scale.getReading(weight, info) && std::isnan(weight));
    assert(std::isnan(scale.getData()));
    const auto baseline = scale.getDebugInfo();
    assert(!baseline.signalTimeout && baseline.validSamples == 2);
    assert(baseline.smoothedValue == 100000);
    assert(!scale.update() && scale.getDebugInfo().signalTimeout);
    f.sample(110000);
    assert(scale.getReading(weight, info) && weight == 110000);
    assert(!info.signalTimeout && info.validSamples == 1);
}

static void checkRefresh() {
    for (unsigned long period : {12500UL, 100000UL}) {
        Fixture f(16);
        auto& scale = f.scale;
        f.sample(1000, 99);
        f.sample(1000, 1);
        assert(scale.getConversionTime() < 2);
        const int before = bus.clocks;
        for (unsigned long i = 1; i <= 16; ++i) bus.queue(3000, i * period);
        assert(scale.refreshDataSet() && bus.clocks == before + 16 * 25);
        assert(scale.getData() == 3000 && scale.getDebugInfo().validSamples == 16);
    }

    Fixture f(4);
    auto& scale = f.scale;
    f.sample(1000);
    f.sample(1000, 4000);
    scale.powerDown();
    scale.powerUp();
    assert(scale.getConversionTime() == 0 && !scale.getSignalTimeoutFlag());
    const unsigned long start = millis();
    assert(!scale.refreshDataSet() && scale.getSignalTimeoutFlag());
    assert(millis() - start >= 1000 && millis() - start <= 1601);

    bus.queue(1000);
    for (unsigned long i = 0; i < 4; ++i) bus.queue(2000, 500000 + i * 100000);
    assert(scale.refreshDataSet() && !scale.getSignalTimeoutFlag());
    assert(bus.conversions.empty() && scale.getData() == 2000);
}

static void checkLockFailures() {
    Fixture f(1);
    auto& scale = f.scale;
    bus.queue(1000);
    bus.loseReady = true;
    assert(!scale.update() && !bus.clocks && !bus.ioLocked);
    bus.queue(2000);
    delay(500);
    bus.failIoLock = true;
    assert(!scale.update() && !bus.clocks && scale.getSignalTimeoutFlag());
    bus.failCommit = true;
    assert(!scale.refreshDataSet() && !bus.ioLocked);
    assert(!scale.getDebugInfo().conversionSequence);
    f.sample(20000);
    bus.failStateLock = true;
    assert(std::isnan(scale.getData()) && scale.getData() == 20000);
    bus.failStateLock = true;
    scale.setCalFactor(-2000);
    bus.failStateLock = true;
    scale.setTareOffset(20000);
    assert(scale.getCalFactor() == 1 && scale.getTareOffset() == 0);

    ADS1232DebugInfo info{};
    float weight = 1;
    bus.failStateLock = true;
    assert(!scale.getReading(weight, info) && std::isnan(weight));
    assert(!info.validSamples && info.signalTimeout);
    delay(500);
    assert(!scale.update() && scale.getSignalTimeoutFlag());
    bus.queue(3000);
    bus.failCommit = true;
    assert(!scale.update());
    info = scale.getDebugInfo();
    assert(info.signalTimeout && info.conversionSequence == 1 && info.rawValue == 20000);
}

static void checkFullBuffer() {
    Fixture f(ADS1232_BUFFER_SIZE);
    auto& scale = f.scale;
    for (long code : {-8388607L, 8388606L}) {
        for (int i = 0; i < ADS1232_BUFFER_SIZE; ++i) f.sample(code);
        const auto info = scale.getDebugInfo();
        assert(info.readIndex == 0 && info.validSamples == ADS1232_BUFFER_SIZE);
        assert(std::fabs(scale.getData() - float(code)) <= 1);
        assert(info.smoothedValue == long(scale.getData()));
    }
}

static ADS1232_ADC* watched;
static int callbacks;

static void onSample(const ADS1232DebugInfo& info) {
    assert(bus.ioLocked && !info.signalTimeout && !info.frameError);
    assert(info.conversionSequence == 1 && info.smoothedValue == 2000);
    assert(watched->getData() == 2000);
    ++callbacks;
}

static void checkSnapshot() {
    Fixture f(2);
    auto& scale = f.scale;
    watched = &scale;
    scale.setDebugCallback(onSample);
    scale.setDebugEnabled(true);
    delay(500);
    assert(!scale.update() && scale.getSignalTimeoutFlag());
    f.sample(2000);
    assert(callbacks == 1 && !bus.ioLocked);
    scale.setDebugEnabled(false);

    f.sample(2001);
    float weight = 0;
    ADS1232DebugInfo info{};
    const int before = bus.stateLocks;
    assert(scale.getReading(weight, info) && bus.stateLocks == before + 1);
    assert(weight == 2000.5f && info.smoothedValue == 2000 && info.conversionSequence == 2);
    scale.tareNoDelay();
    assert(scale.getData() == 0 && scale.getTareStatus());
    f.sample(2002);
    assert(scale.getReading(weight, info) && weight == 1 && info.rawValue == 2002);
    scale.setSamplesInUse(4);
    assert(!scale.getReading(weight, info) && std::isnan(weight));
    for (long v : {1000, 1000, 1000, 9000}) f.sample(v);
    scale.tareNoDelay();
    assert(scale.getData() == 0 && scale.getTareOffset() == 1000);
}

static void checkBlockingTare() {
    Fixture f(1, ULONG_MAX - 200);
    auto& scale = f.scale;
    bus.queue(5000, 405000);
    scale.tare();
    assert(scale.getTareOffset() == 5000 && !scale.getSignalTimeoutFlag());
    assert(bus.clocks == 25 && !scale.getTareStatus());
    scale.tareNoDelay();
    delay(500);
    bus.queue(6000, 100000);
    scale.tare();
    assert(scale.getTareOffset() == 6000 && !scale.getTareStatus());
    scale.tareFresh();
    assert(scale.getSignalTimeoutFlag() && scale.getTareOffset() == 6000);
    f.sample(7000);
    assert(!scale.getTareStatus() && scale.getTareOffset() == 6000);
    scale.end();
    scale.begin();
    assert(!scale.getDebugInfo().validSamples);
    scale.tare();
    assert(scale.getSignalTimeoutFlag() && scale.getTareOffset() == 6000);
}

static void checkFreshTare() {
    Fixture f(2, ULONG_MAX - 200);
    auto& scale = f.scale;
    f.sample(1000);
    scale.tareNoDelay();
    bus.failStateLock = true;
    scale.tareFresh();
    assert(scale.getSignalTimeoutFlag() && !scale.getTareStatus());
    assert(scale.getTareOffset() == 1000);
    bus.queue(1500, 100000);
    bus.queue(-8388608, 200000);
    bus.queue(2000, 300000);
    bus.queue(2200, 400000);
    scale.tareFresh();
    assert(!scale.getSignalTimeoutFlag() && !scale.getTareStatus());
    assert(scale.getTareOffset() == 2100 && bus.conversions.empty());
}

int main() {
    checkFrames();
    checkClipping();
    checkCalibration();
    checkDiscontinuities();
    checkSleepBaseline();
    checkRefresh();
    checkLockFailures();
    checkFullBuffer();
    checkSnapshot();
    checkBlockingTare();
    checkFreshTare();
}
