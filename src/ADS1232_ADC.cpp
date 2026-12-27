/*
   -------------------------------------------------------------------------------------
   ADS1232_ADC
   Thread-safe Arduino library for ADS1232 24-Bit Analog-to-Digital Converter
   Refactored for FreeRTOS and Multi-Instance Support
   -------------------------------------------------------------------------------------
*/

#include <Arduino.h>
#include "ADS1232_ADC.h"

// ---------------------------------------------------------------------------
// Constructor
// ---------------------------------------------------------------------------
ADS1232_ADC::ADS1232_ADC(uint8_t dout, uint8_t sck, uint8_t pdwn, uint8_t a0,
                         int samples, bool ignHigh, bool ignLow)
    : _dout(dout), _sck(sck), _pdwn(pdwn), _a0(a0)
{
    _maxSamples = samples < 1 ? 1 : (samples > ADS1232_BUFFER_SIZE ? ADS1232_BUFFER_SIZE : samples);
    _ignHigh = ignHigh;
    _ignLow = ignLow;
    _samplesInUse = _maxSamples;

    // Create the mutex for thread safety
    _mutex = xSemaphoreCreateMutex();
    _ioMutex = xSemaphoreCreateMutex();
}

bool ADS1232_ADC::_ensureMutex() {
    if (_mutex == NULL) {
        _mutex = xSemaphoreCreateMutex();
    }

    if (_ioMutex == NULL) {
        _ioMutex = xSemaphoreCreateMutex();
    }

    return _mutex != NULL && _ioMutex != NULL;
}

// Only the populated prefix is read until the ring is full. A discontinuity
// restarts the window, not a pending request for a full, fresh tare.
void ADS1232_ADC::_clearWindowLocked() {
    _bufferIdx = 0;
    _validSamples = 0;
    _average = 0.0f;
    _averageDirty = false;
    _lastConvMicros = 0;
    _conversionTimeMicros = 0;
}

void ADS1232_ADC::_resetSampleStateLocked(bool resetTareOffset) {
    _clearWindowLocked();
    _tareComplete = false;
    _tareFreshPending = false;
    if (resetTareOffset) {
        _tareOffset = 0;
    }
}

void ADS1232_ADC::_restartSignalLocked() {
    _resetSampleStateLocked(false);
    _lastSignalMillis = millis();
    _signalTimeoutFlag = false;
    _lastDataOutOfRange = false;
    _frameError = false;
}

float ADS1232_ADC::_filteredAverageLocked() {
    if (!_averageDirty) return _average;

    int64_t sum = 0;
    long high = LONG_MIN;
    long low = LONG_MAX;

    for (int i = 0; i < _validSamples; i++) {
        long value = _dataBuffer[i];
        sum += value;
        if (value > high) high = value;
        if (value < low) low = value;
    }

    int count = _validSamples;
    if (_ignHigh && _validSamples > 2) {
        sum -= high;
        count--;
    }
    if (_ignLow && _validSamples > 2) {
        sum -= low;
        count--;
    }

    _average = count > 0 ? (float)sum / (float)count : 0.0f;
    _averageDirty = false;
    return _average;
}

void ADS1232_ADC::_commitFreshTareIfReadyLocked() {
    if (!_tareFreshPending || _validSamples < _samplesInUse) return;

    _tareOffset = _filteredAverageLocked();
    _tareFreshPending = false;
    _tareComplete = true;
}

bool ADS1232_ADC::_signalStaleLocked() {
    return _signalTimeoutFlag || millis() - _lastSignalMillis > _signalTimeoutMs;
}

void ADS1232_ADC::_markTimeout(bool cancelFreshTare) {
    if (_mutex == NULL || xSemaphoreTake(_mutex, (TickType_t)10) != pdTRUE) return;
    _signalTimeoutFlag = true;
    if (cancelFreshTare) {
        _tareFreshPending = false;
        _tareComplete = false;
    }
    xSemaphoreGive(_mutex);
}

unsigned long ADS1232_ADC::_refreshTimeoutForCount(int targetCount) {
    // The SPEED pin is not wired to the driver. Budget for 10 SPS; the last
    // poll interval includes scheduler delays and can be arbitrarily short.
    const unsigned long count = targetCount > 0 ? (unsigned long)targetCount : 1;
    return (count + 2) * ADS1232_DEFAULT_CONVERSION_MS + ADS1232_REFRESH_TIMEOUT_MARGIN_MS;
}

// ---------------------------------------------------------------------------
// Lifecycle: begin()
// ---------------------------------------------------------------------------
void ADS1232_ADC::begin() {
    begin(128);
}

void ADS1232_ADC::begin(uint8_t gain) {
    if (!_ensureMutex()) return;

    pinMode(_dout, INPUT);
    pinMode(_sck, OUTPUT);
    pinMode(_pdwn, OUTPUT);

    if (_a0 != 255) {
        pinMode(_a0, OUTPUT);
    }

    powerUp();
    setGain(gain);
}

// ---------------------------------------------------------------------------
// Lifecycle: beginTask() - Starts the background FreeRTOS sampling task
// ---------------------------------------------------------------------------
void ADS1232_ADC::beginTask(uint32_t intervalMs) {
    if (!_ensureMutex()) return;

    if (_taskHandle != NULL) {
        // Task already running
        return;
    }

    if (_taskStopped != NULL) {
        vSemaphoreDelete(_taskStopped);
        _taskStopped = NULL;
    }

    _taskIntervalMs = intervalMs < ADS1232_MIN_TASK_INTERVAL_MS ? ADS1232_MIN_TASK_INTERVAL_MS : intervalMs;
    if (xSemaphoreTake(_mutex, (TickType_t)10) != pdTRUE) return;
    if (!_validSamples) _lastSignalMillis = millis();
    xSemaphoreGive(_mutex);
    _taskStopped = xSemaphoreCreateBinary();
    if (_taskStopped == NULL) return;

    _taskRunning = true;

    BaseType_t taskStatus = xTaskCreate(
        [](void* pvParameters) {
            ADS1232_ADC* instance = static_cast<ADS1232_ADC*>(pvParameters);
            instance->_samplingTask(NULL);
        },
        "ADS1232_Task",
        4096,
        this,
        2,
        &_taskHandle
    );

    if (taskStatus != pdPASS) {
        _taskHandle = NULL;
        _taskRunning = false;
        vSemaphoreDelete(_taskStopped);
        _taskStopped = NULL;
    }
}

// ---------------------------------------------------------------------------
// Lifecycle: end() - Stops the task and cleans up resources
// ---------------------------------------------------------------------------
void ADS1232_ADC::end() {
    _taskRunning = false;

    if (_taskHandle != NULL) {
        xTaskNotifyGive(_taskHandle);
        TickType_t stopTimeout = pdMS_TO_TICKS(_taskIntervalMs + 100);
        if (stopTimeout < pdMS_TO_TICKS(100)) {
            stopTimeout = pdMS_TO_TICKS(100);
        }
        if (_taskStopped != NULL && xSemaphoreTake(_taskStopped, stopTimeout) == pdTRUE) {
            vTaskDelete(_taskHandle);
            _taskHandle = NULL;
        }
    }

    if (_taskHandle == NULL) {
        if (_taskStopped != NULL) {
            vSemaphoreDelete(_taskStopped);
            _taskStopped = NULL;
        }

        if (_mutex != NULL) {
            vSemaphoreDelete(_mutex);
            _mutex = NULL;
        }

        if (_ioMutex != NULL) {
            vSemaphoreDelete(_ioMutex);
            _ioMutex = NULL;
        }
    }
}

// ---------------------------------------------------------------------------
// start() - Start ADC with stabilization and optional tare
// ---------------------------------------------------------------------------
void ADS1232_ADC::start(unsigned long t) {
    start(t, true); // Default to tare
}

void ADS1232_ADC::start(unsigned long t, bool dotare) {
    unsigned long settleTime = t + 400; // Minimum 400ms settling time at 10SPS
    unsigned long startTime = millis();

    // Wait for stabilization period
    while (millis() - startTime < settleTime) {
        update();
        yield();
    }

    if (dotare) {
        tare();
    }
}

// ---------------------------------------------------------------------------
// Internal: _samplingTask() - The FreeRTOS background task
// ---------------------------------------------------------------------------
void ADS1232_ADC::_samplingTask(void*) {
    TickType_t delayTicks = pdMS_TO_TICKS(_taskIntervalMs);
    if (delayTicks < 1) delayTicks = 1;

    while (_taskRunning) {
        ulTaskNotifyTake(pdTRUE, delayTicks);
        if (!_taskRunning) break;
        _readADCRaw();
    }

    if (_taskStopped != NULL) {
        xSemaphoreGive(_taskStopped);
    }
    vTaskSuspend(NULL);
}

ADS1232_ADC::ReadResult ADS1232_ADC::_readADCRaw() {
    const bool ready = digitalRead(_dout) == LOW;
    if (!ready || _ioMutex == NULL || xSemaphoreTake(_ioMutex, (TickType_t)10) != pdTRUE) {
        // Only a failed poll indicates signal loss. OpenScale deliberately
        // pauses polling before reading its last good wake-on-weight baseline.
        if (_mutex != NULL && xSemaphoreTake(_mutex, 0) == pdTRUE) {
            _signalTimeoutFlag = _signalStaleLocked();
            xSemaphoreGive(_mutex);
        }
        return ready ? ReadResult::Failed : ReadResult::Pending;
    }

    // Another reader or a power/channel transition can consume readiness.
    if (!_powered || digitalRead(_dout) != LOW) {
        xSemaphoreGive(_ioMutex);
        return ReadResult::Pending;
    }

    unsigned long data = 0;
    for (uint8_t i = 0; i < 25; i++) {
        digitalWrite(_sck, HIGH);
        delayMicroseconds(1);
        digitalWrite(_sck, LOW);
        if (i < 24) data = (data << 1) | (digitalRead(_dout) == HIGH);
    }

    // TI SBAS350H, Fig. 7-10: clock 25 forces DOUT high even for code
    // zero. Never issue another clock to check it: 26 starts calibration.
    const bool frameError = digitalRead(_dout) != HIGH;
    const bool dataOutOfRange = (data == 0x7FFFFF || data == 0x800000);
    const int32_t signedData = (data & 0x800000UL) ? (int32_t)(data | 0xFF000000UL) : (int32_t)data;
    const ReadResult result = _updateBuffer((long)signedData, dataOutOfRange, frameError);
    xSemaphoreGive(_ioMutex);
    return result;
}

ADS1232_ADC::ReadResult ADS1232_ADC::_updateBuffer(long newValue, bool dataOutOfRange, bool frameError) {
    if (_mutex == NULL || xSemaphoreTake(_mutex, (TickType_t)10) != pdTRUE) {
        return ReadResult::Failed;
    }

    if (_reverseVal) newValue = -newValue;
    _frameError = frameError;
    _lastDataOutOfRange = !frameError && dataOutOfRange;
    if (!frameError) _lastRawValue = newValue;
    if (frameError || dataOutOfRange) {
        _signalTimeoutFlag = _signalStaleLocked();
        _clearWindowLocked();
        xSemaphoreGive(_mutex);
        return frameError ? ReadResult::Failed : ReadResult::Clipped;
    }

    if (_signalStaleLocked()) _clearWindowLocked();
    const unsigned long now = micros();
    if (_validSamples > 0) _conversionTimeMicros = now - _lastConvMicros;
    _lastConvMicros = now;
    _lastConversionTimestamp = millis();
    _lastSignalMillis = _lastConversionTimestamp;
    _signalTimeoutFlag = false;
    _conversionSequence++;
    _dataBuffer[_bufferIdx] = newValue;
    _bufferIdx = (_bufferIdx + 1) % _samplesInUse;
    if (_validSamples < _samplesInUse) _validSamples++;
    _averageDirty = true;
    _commitFreshTareIfReadyLocked();

    const ReadResult result = _validSamples == _samplesInUse ? ReadResult::Full : ReadResult::Partial;
    const DebugCallback callback = _debugEnabled ? _debugCallback : nullptr;
    ADS1232DebugInfo info = {};
    if (callback != nullptr) info = _captureDebugInfoLocked();
    xSemaphoreGive(_mutex);

    if (callback != nullptr) callback(info);
    return result;
}

float ADS1232_ADC::_weightLocked() {
    return (_filteredAverageLocked() - _tareOffset) * _calFactorRecip;
}

float ADS1232_ADC::getData() {
    if (_mutex == NULL || xSemaphoreTake(_mutex, (TickType_t)10) != pdTRUE) return NAN;

    float result = NAN;
    if (!_lastDataOutOfRange && !_frameError && !_signalStaleLocked()) {
        result = _validSamples > 0 ? _weightLocked() : 0.0f;
    }
    xSemaphoreGive(_mutex);
    return result;
}

bool ADS1232_ADC::getReading(float& weight, ADS1232DebugInfo& info) {
    weight = NAN;
    if (_mutex == NULL || xSemaphoreTake(_mutex, (TickType_t)10) != pdTRUE) {
        info = {};
        info.signalTimeout = true;
        return false;
    }

    info = _captureDebugInfoLocked();
    if (info.validSamples > 0 && !_signalStaleLocked()) weight = _weightLocked();
    xSemaphoreGive(_mutex);
    return isfinite(weight);
}

// ---------------------------------------------------------------------------
// Thread-Safe: tare() - Blocking tare
// ---------------------------------------------------------------------------
void ADS1232_ADC::tare() {
    const unsigned long startedAt = millis();
    while (!_tryTare(false)) {
        if (millis() - startedAt >= 2000) {
            _markTimeout(false);
            return;
        }
        if (!_taskRunning) update();
        delay(1);
    }
}

// ---------------------------------------------------------------------------
// tareNoDelay() - Non-blocking tare (captures current average as offset)
// ---------------------------------------------------------------------------
void ADS1232_ADC::tareNoDelay() {
    _tryTare(true);
}

bool ADS1232_ADC::_tryTare(bool notify) {
    if (_mutex == NULL || xSemaphoreTake(_mutex, (TickType_t)10) != pdTRUE) return false;

    const bool ready = _validSamples > 0 && !_signalStaleLocked();
    _tareComplete = ready && notify;
    if (ready) {
        _tareOffset = _filteredAverageLocked();
        _tareFreshPending = false;
    }
    xSemaphoreGive(_mutex);
    return ready;
}

void ADS1232_ADC::tareFresh() {
    const int count = _startFreshTare();
    if (!count) return;

    const unsigned long startedAt = millis();
    const unsigned long timeoutMs = _refreshTimeoutForCount(count);
    while (!getTareStatus()) {
        if (millis() - startedAt > timeoutMs) {
            _markTimeout(true);
            return;
        }
        if (!_taskRunning) {
            update();
        }
        delay(10);
        yield();
    }
}

void ADS1232_ADC::tareFreshNoDelay() {
    _startFreshTare();
}

int ADS1232_ADC::_startFreshTare() {
    if (_mutex == NULL || xSemaphoreTake(_mutex, (TickType_t)10) != pdTRUE) {
        _markTimeout(true);
        return 0;
    }
    _resetSampleStateLocked(false);
    _tareFreshPending = true;
    const int count = _samplesInUse;
    xSemaphoreGive(_mutex);
    return count;
}

// ---------------------------------------------------------------------------
// getTareStatus() - Returns true if tare operation is complete
// ---------------------------------------------------------------------------
bool ADS1232_ADC::getTareStatus() {
    // One-shot: return true once after tare completes, then false.
    // Matches openscale's expectation — prevents re-entering tare-reset.
    bool result = false;

    if (_mutex != NULL && xSemaphoreTake(_mutex, (TickType_t)10) == pdTRUE) {
        result = _tareComplete;
        _tareComplete = false;
        xSemaphoreGive(_mutex);
    }

    return result;
}

// ---------------------------------------------------------------------------
// setGain()
// ---------------------------------------------------------------------------
void ADS1232_ADC::setGain(uint8_t) {}

// ---------------------------------------------------------------------------
// setCalFactor() & getCalFactor()
// ---------------------------------------------------------------------------
void ADS1232_ADC::_applyCalFactor(float cal) {
    if (!isfinite(cal) || fabsf(cal) < ADS1232_MIN_CALIBRATION_VALUE) return;
    _calFactor = cal;
    _calFactorRecip = 1.0f / cal;
}

void ADS1232_ADC::setCalFactor(float cal) {
    if (_mutex != NULL && xSemaphoreTake(_mutex, (TickType_t)10) == pdTRUE) {
        _applyCalFactor(cal);
        xSemaphoreGive(_mutex);
    } else if (_mutex == NULL) {
        _applyCalFactor(cal);
    }
}

float ADS1232_ADC::getCalFactor() {
    float result = _mutex == NULL ? _calFactor : NAN;

    if (_mutex != NULL && xSemaphoreTake(_mutex, (TickType_t)10) == pdTRUE) {
        result = _calFactor;
        xSemaphoreGive(_mutex);
    }

    return result;
}

// ---------------------------------------------------------------------------
// Power Control
// ---------------------------------------------------------------------------
void ADS1232_ADC::powerDown() {
    if (!_ensureMutex()) return;
    if (_ioMutex == NULL || xSemaphoreTake(_ioMutex, (TickType_t)10) != pdTRUE) return;

    digitalWrite(_pdwn, LOW);
    delayMicroseconds(1);
    digitalWrite(_sck, HIGH);
    _powered = false;

    xSemaphoreGive(_ioMutex);
}

void ADS1232_ADC::powerUp() {
    if (!_ensureMutex()) return;
    if (_ioMutex == NULL || xSemaphoreTake(_ioMutex, (TickType_t)10) != pdTRUE) return;
    if (xSemaphoreTake(_mutex, (TickType_t)10) != pdTRUE) {
        xSemaphoreGive(_ioMutex);
        return;
    }

    digitalWrite(_sck, LOW);
    digitalWrite(_pdwn, LOW);
    delayMicroseconds(10);
    digitalWrite(_pdwn, HIGH);
    delayMicroseconds(26);
    digitalWrite(_pdwn, LOW);
    delayMicroseconds(26);
    digitalWrite(_pdwn, HIGH);

    _powered = true;
    _restartSignalLocked();
    xSemaphoreGive(_mutex);
    xSemaphoreGive(_ioMutex);
}

// ---------------------------------------------------------------------------
// Channel Selection
// ---------------------------------------------------------------------------
void ADS1232_ADC::setChannelInUse(int channel) {
    if (_a0 == 255) return;
    if (!_ensureMutex()) return;
    if (_ioMutex == NULL || xSemaphoreTake(_ioMutex, (TickType_t)10) != pdTRUE) return;

    if (_mutex == NULL || xSemaphoreTake(_mutex, (TickType_t)10) != pdTRUE) {
        xSemaphoreGive(_ioMutex);
        return;
    }

    digitalWrite(_a0, channel ? HIGH : LOW);
    _restartSignalLocked();

    xSemaphoreGive(_mutex);
    xSemaphoreGive(_ioMutex);
}

int ADS1232_ADC::getChannelInUse() {
    if (_a0 == 255) return -1;
    return digitalRead(_a0) == HIGH ? 1 : 0;
}

uint8_t ADS1232_ADC::getDoutPin() {
    return _dout;
}

// ---------------------------------------------------------------------------
// Sampling Control
// ---------------------------------------------------------------------------

void ADS1232_ADC::setSamplesInUse(int samples) {
    if (samples > 0 && samples <= _maxSamples) {
        if (_mutex != NULL && xSemaphoreTake(_mutex, (TickType_t)10) == pdTRUE) {
            _samplesInUse = samples;
            _resetSampleStateLocked(false);
            xSemaphoreGive(_mutex);
        }
    }
}

int ADS1232_ADC::getSamplesInUse() {
    int result = _mutex == NULL ? _samplesInUse : 0;

    if (_mutex != NULL && xSemaphoreTake(_mutex, (TickType_t)10) == pdTRUE) {
        result = _samplesInUse;
        xSemaphoreGive(_mutex);
    }

    return result;
}

uint8_t ADS1232_ADC::update() {
    if (_taskRunning) return 0;
    const ReadResult result = _readADCRaw();
    // OpenScale checks the range flag on a completed frame to stop the
    // grinder immediately. Never present the clipped code as a weight.
    if (result == ReadResult::Clipped) return 2;
    return result == ReadResult::Partial || result == ReadResult::Full;
}

bool ADS1232_ADC::refreshDataSet() {
    if (_taskRunning) return false;
    if (_mutex == NULL || xSemaphoreTake(_mutex, (TickType_t)10) != pdTRUE) return false;

    const int targetCount = _samplesInUse;
    _clearWindowLocked();
    xSemaphoreGive(_mutex);

    const unsigned long startedAt = millis();
    const unsigned long timeoutMs = _refreshTimeoutForCount(targetCount);
    while (millis() - startedAt <= timeoutMs) {
        const ReadResult result = _readADCRaw();
        if (result == ReadResult::Full) return true;
        if (result == ReadResult::Clipped || result == ReadResult::Failed) return false;
        delay(1);
    }
    _markTimeout(false);
    return false;
}

float ADS1232_ADC::getNewCalibration(float known_mass) {
    if (_mutex == NULL || xSemaphoreTake(_mutex, (TickType_t)10) != pdTRUE) return NAN;

    if (_validSamples > 0 && !_signalStaleLocked() && isfinite(known_mass) && known_mass > 0.0f) {
        const float counts = _filteredAverageLocked() - _tareOffset;
        if (fabsf(counts * _calFactorRecip) >= ADS1232_MIN_CALIBRATION_VALUE) {
            _applyCalFactor(counts / known_mass);
        }
    }
    const float result = _calFactor;
    xSemaphoreGive(_mutex);
    return result;
}

// ---------------------------------------------------------------------------
// Debug & Diagnostics
// ---------------------------------------------------------------------------

void ADS1232_ADC::setDebugCallback(DebugCallback callback) {
    if (_mutex != NULL && xSemaphoreTake(_mutex, (TickType_t)10) == pdTRUE) {
        _debugCallback = callback;
        xSemaphoreGive(_mutex);
    } else if (_mutex == NULL) {
        _debugCallback = callback;
    }
}

void ADS1232_ADC::setDebugEnabled(bool enabled) {
    if (_mutex != NULL && xSemaphoreTake(_mutex, (TickType_t)10) == pdTRUE) {
        _debugEnabled = enabled;
        xSemaphoreGive(_mutex);
    } else if (_mutex == NULL) {
        _debugEnabled = enabled;
    }
}

bool ADS1232_ADC::getDebugEnabled() {
    bool result = _mutex == NULL && _debugEnabled;

    if (_mutex != NULL && xSemaphoreTake(_mutex, (TickType_t)10) == pdTRUE) {
        result = _debugEnabled;
        xSemaphoreGive(_mutex);
    }

    return result;
}

ADS1232DebugInfo ADS1232_ADC::getDebugInfo() {
    ADS1232DebugInfo info = {};
    float weight;
    getReading(weight, info);
    return info;
}

ADS1232DebugInfo ADS1232_ADC::_captureDebugInfoLocked() {
    ADS1232DebugInfo info = {};

    info.timestamp = millis();
    info.conversionSequence = _conversionSequence;
    info.lastConversionTimestamp = _lastConversionTimestamp;
    info.rawValue = _lastRawValue;
    info.tareOffset = (long)_tareOffset;
    info.conversionTimeMs = _conversionTimeMicros / 1000.0f;
    info.sps = (_conversionTimeMicros > 0) ? (1000000.0f / _conversionTimeMicros) : 0.0f;
    info.readIndex = _bufferIdx;
    info.samplesInUse = _samplesInUse;
    info.validSamples = _validSamples;
    info.signalTimeout = _signalTimeoutFlag;
    info.frameError = _frameError;

    if (_validSamples > 0) {
        info.smoothedValue = (long)_filteredAverageLocked();
    }

    info.dataOutOfRange = _lastDataOutOfRange;

    return info;
}

void ADS1232_ADC::setSignalTimeoutMs(uint32_t ms) {
    if (_mutex != NULL && xSemaphoreTake(_mutex, (TickType_t)10) == pdTRUE) {
        _signalTimeoutMs = ms;
        xSemaphoreGive(_mutex);
    } else if (_mutex == NULL) {
        _signalTimeoutMs = ms;
    }
}

bool ADS1232_ADC::getSignalTimeoutFlag() {
    bool result = true;

    if (_mutex != NULL && xSemaphoreTake(_mutex, (TickType_t)10) == pdTRUE) {
        result = _signalTimeoutFlag;
        xSemaphoreGive(_mutex);
    }

    return result;
}

// ---------------------------------------------------------------------------
// Conversion Timing Diagnostics
// ---------------------------------------------------------------------------

float ADS1232_ADC::getConversionTime() {
    unsigned long conversionTimeMicros = 0;

    if (_mutex != NULL && xSemaphoreTake(_mutex, (TickType_t)10) == pdTRUE) {
        conversionTimeMicros = _conversionTimeMicros;
        xSemaphoreGive(_mutex);
    }

    return conversionTimeMicros / 1000.0f;
}

float ADS1232_ADC::getSPS() {
    unsigned long conversionTimeMicros = 0;

    if (_mutex != NULL && xSemaphoreTake(_mutex, (TickType_t)10) == pdTRUE) {
        conversionTimeMicros = _conversionTimeMicros;
        xSemaphoreGive(_mutex);
    }

    if (conversionTimeMicros == 0) return 0.0f;
    return 1000000.0f / conversionTimeMicros;
}

float ADS1232_ADC::getSettlingTime() {
    int samplesInUse = getSamplesInUse();
    return getConversionTime() * samplesInUse;
}

// ---------------------------------------------------------------------------
// Raw Offset Access
// ---------------------------------------------------------------------------

long ADS1232_ADC::getTareOffset() {
    long result = 0;

    if (_mutex != NULL && xSemaphoreTake(_mutex, (TickType_t)10) == pdTRUE) {
        result = (long)_tareOffset;
        xSemaphoreGive(_mutex);
    }

    return result;
}

void ADS1232_ADC::setTareOffset(long newoffset) {
    if (_mutex != NULL && xSemaphoreTake(_mutex, (TickType_t)10) == pdTRUE) {
        _tareOffset = (float)newoffset;
        xSemaphoreGive(_mutex);
    } else if (_mutex == NULL) {
        _tareOffset = (float)newoffset;
    }
}

// ---------------------------------------------------------------------------
// Output Control
// ---------------------------------------------------------------------------

void ADS1232_ADC::setReverseOutput() {
    setReverseOutput(true);
}

void ADS1232_ADC::setReverseOutput(bool enabled) {
    if (!_ensureMutex()) {
        _reverseVal = enabled;
        return;
    }

    if (_mutex != NULL && xSemaphoreTake(_mutex, (TickType_t)10) == pdTRUE) {
        if (_reverseVal != enabled) {
            _reverseVal = enabled;
            _resetSampleStateLocked(true);
        }
        xSemaphoreGive(_mutex);
    }
}
