/*
   -------------------------------------------------------------------------------------
   ADS1232_ADC
   Arduino library for ADS1232 24-Bit Analog-to-Digital Converter for Weight Scales
   By Sofronio Chen July2024
   Based on HX711_ADC By Olav Kallhovd sept2017
   -------------------------------------------------------------------------------------
*/

#ifndef ADS1232_ADC_h
#define ADS1232_ADC_h

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

// Default max samples constant for compatibility
#define MAX_SAMPLES 64
#define ADS1232_BUFFER_SIZE 256
#define DEFAULT_SIGNAL_TIMEOUT_MS 300
#define ADS1232_MIN_TASK_INTERVAL_MS 1
#define ADS1232_DEFAULT_CONVERSION_MS 100
#define ADS1232_REFRESH_TIMEOUT_MARGIN_MS 1000
#define ADS1232_MIN_CALIBRATION_VALUE 1.0f

// Debug info structure — lightweight snapshot, no statistics precomputed.
struct ADS1232DebugInfo {
    unsigned long timestamp;        // millis() when debug info was captured
    uint32_t conversionSequence;
    unsigned long lastConversionTimestamp;
    long rawValue;                  // Last complete frame (after reverse), including clipping
    long smoothedValue;             // Smoothed value after filtering
    long tareOffset;                // Current tare offset
    float conversionTimeMs;         // Latest interval between successful samples
    float sps;                      // Sample rate from the latest sample interval
    int readIndex;                  // Current buffer index
    int samplesInUse;               // Number of samples being averaged
    int validSamples;               // Number of real ADC readings in buffer
    bool dataOutOfRange;            // Positive or negative full-scale code
    bool signalTimeout;             // Timeout observed while sampling or refreshing
    bool frameError;                // DOUT did not return high after clock 25
};

// When enabled, runs synchronously after each successful read in the reading context.
// The state mutex is released before invocation; ADC I/O remains locked until return.
// Calling getData() is safe; do not call hardware-control methods. Keep callbacks short.
typedef void (*DebugCallback)(const ADS1232DebugInfo& info);

class ADS1232_ADC {
public:
    // Constructor: Defines pins and configuration at runtime
    ADS1232_ADC(uint8_t dout, uint8_t sck, uint8_t pdwn, uint8_t a0 = 255,
                int samples = 64, bool ignHigh = true, bool ignLow = true);

    // Lifecycle
    void begin();                                   // Initialize pins and power up
    void begin(uint8_t gain);
    void beginTask(uint32_t intervalMs);             // Starts the background FreeRTOS sampling task
    void end();                                     // Stops task and cleans up resources
    void start(unsigned long t);                     // Start ADC and do tare
    void start(unsigned long t, bool dotare);        // Start ADC, tare if selected

    // Thread-Safe API
    void setGain(uint8_t gain = 128);
    void setCalFactor(float cal);                   // Set new calibration factor
    float getCalFactor();                           // Get current calibration factor
    float getData();                                // Smoothed weight; NaN on read failure
    bool getReading(float& weight, ADS1232DebugInfo& info); // One synchronized snapshot
    void tare();                                    // Blocking tare
    void tareNoDelay();                             // Non-blocking tare
    void tareFresh();                               // Blocking tare using fresh samples
    void tareFreshNoDelay();                        // Non-blocking tare using fresh samples
    bool getTareStatus();                           // Check if tare-in-progress is complete

    // Sampling control
    void setSamplesInUse(int samples);              // Set averaging window (1 = fast, MAX_SAMPLES = smooth)
    int getSamplesInUse();                          // Get current samples in use
    uint8_t update();                              // 0: no frame, 1: sample, 2: clipped (diagnostic only)
    bool refreshDataSet();                          // Fill dataset with new conversions (blocking, no-op when task running)
    float getNewCalibration(float known_mass);      // Applied factor; NaN on lock failure

    // Hardware control
    void powerDown();
    void powerUp();
    void setChannelInUse(int channel);
    int getChannelInUse();
    uint8_t getDoutPin();                           // Returns DOUT pin number

    // Debug & diagnostics
    void setDebugCallback(DebugCallback callback);  // Register callback for successful reads
    void setDebugEnabled(bool enabled);             // Enable/disable callback delivery
    bool getDebugEnabled();                         // Check if callback delivery is enabled
    ADS1232DebugInfo getDebugInfo();                // Snapshot of current state
    void setSignalTimeoutMs(uint32_t ms);           // Override DOUT timeout (default 300ms)
    bool getSignalTimeoutFlag();                    // Timeout observed while polling or blocking

    // Conversion timing diagnostics
    float getConversionTime();                      // Latest sample interval in ms
    float getSPS();                                 // Sample rate from latest sample interval
    float getSettlingTime();                        // Estimated settling time = conversionTime * samplesInUse

    // Raw offset access (for calibration tools)
    long getTareOffset();                           // Get raw tare offset
    void setTareOffset(long newoffset);             // Set raw tare offset

    // Output control
    void setReverseOutput();                        // Flip sign of all output values
    void setReverseOutput(bool enabled);             // Enable or disable reversed output

private:
    // Hardware Pins
    uint8_t _dout, _sck, _pdwn, _a0;

    // Configuration properties
    int _maxSamples;
    bool _ignHigh;
    bool _ignLow;
    uint32_t _taskIntervalMs = 100;  // Store the sampling interval

    // Threading & Sync
    TaskHandle_t _taskHandle = NULL;
    SemaphoreHandle_t _mutex = NULL;
    SemaphoreHandle_t _ioMutex = NULL;
    bool _powered = false;                          // Guarded by _ioMutex
    SemaphoreHandle_t _taskStopped = NULL;
    volatile bool _taskRunning = false;  // Flag to signal task to stop

    // Data Storage
    float _calFactor = 1.0;
    float _calFactorRecip = 1.0;
    float _tareOffset = 0;
    bool _tareComplete = false;                     // One-shot flag: true after tare, cleared on read
    bool _tareFreshPending = false;
    long _dataBuffer[ADS1232_BUFFER_SIZE];
    int _bufferIdx = 0;
    int _samplesInUse = 0;
    int _validSamples = 0;                          // Number of real ADC readings in buffer
    float _average = 0.0f;
    bool _averageDirty = false;

    // Debug & diagnostics
    DebugCallback _debugCallback = nullptr;
    bool _debugEnabled = false;
    long _lastRawValue = 0;
    uint32_t _conversionSequence = 0;
    unsigned long _lastConversionTimestamp = 0;
    unsigned long _conversionTimeMicros = 0;
    unsigned long _lastConvMicros = 0;
    unsigned long _lastSignalMillis = 0;
    bool _signalTimeoutFlag = false;
    bool _lastDataOutOfRange = false;
    bool _frameError = false;
    uint32_t _signalTimeoutMs = DEFAULT_SIGNAL_TIMEOUT_MS;
    bool _reverseVal = false;

    // Internal processing
    enum class ReadResult { Pending, Partial, Full, Clipped, Failed };
    bool _ensureMutex();
    void _samplingTask(void* pvParameters);         // The FreeRTOS task function
    ReadResult _readADCRaw();
    ReadResult _updateBuffer(long newValue, bool dataOutOfRange, bool frameError);
    void _clearWindowLocked();
    void _resetSampleStateLocked(bool resetTareOffset);
    void _restartSignalLocked();
    bool _signalStaleLocked();
    void _markTimeout(bool cancelFreshTare);
    float _filteredAverageLocked();
    float _weightLocked();
    void _applyCalFactor(float cal);
    bool _tryTare(bool notify);
    int _startFreshTare();
    void _commitFreshTareIfReadyLocked();
    unsigned long _refreshTimeoutForCount(int targetCount);
    ADS1232DebugInfo _captureDebugInfoLocked();     // Snapshot under mutex
};

#endif
