from pathlib import Path
import re
import unittest


ROOT = Path(__file__).resolve().parents[1]
HEADER = ROOT / "include" / "ADS1232_ADC.h"
SOURCE = ROOT / "src" / "ADS1232_ADC.cpp"


def normalized(text):
    return re.sub(r"\s+", " ", text).strip()


def method_body(name):
    text = SOURCE.read_text(encoding="utf-8")
    match = re.search(rf"\b\w+\s+ADS1232_ADC::{name}\(", text)
    if match is None:
        raise AssertionError(f"method not found: {name}")

    opening = text.index("{", match.start())
    depth = 0

    for index in range(opening, len(text)):
        if text[index] == "{":
            depth += 1
        if text[index] == "}":
            depth -= 1
            if depth == 0:
                return text[opening + 1:index]

    raise AssertionError(f"method body not found: {name}")


class ADS1232ProtocolTests(unittest.TestCase):
    def test_adc_read_always_sends_one_post_read_pulse(self):
        header = normalized(HEADER.read_text(encoding="utf-8"))
        body = normalized(method_body("_readADCRaw"))

        self.assertIn("ReadResult _readADCRaw();", header)
        self.assertIn("return ready ? ReadResult::Failed : ReadResult::Pending;", body)
        self.assertIn("for (uint8_t i = 0; i < 25; i++)", body)
        self.assertLess(body.index("digitalWrite(_sck, LOW);"), body.index("frameError = digitalRead(_dout) != HIGH;"))
        self.assertNotIn("_gain ==", body)
        self.assertIn("return result;", body)
        self.assertNotIn("uint8_t _gain;", header)
        self.assertEqual("", normalized(method_body("setGain")))

    def test_channel_change_resets_sample_state(self):
        body = normalized(method_body("setChannelInUse"))

        self.assertIn("if (!_ensureMutex()) return;", body)
        self.assertIn("if (_mutex == NULL || xSemaphoreTake(_mutex, (TickType_t)10) != pdTRUE)", body)
        self.assertLess(body.index("xSemaphoreTake(_mutex"), body.index("digitalWrite(_a0, channel ? HIGH : LOW);"))
        self.assertIn("_restartSignalLocked();", body)
        restart = normalized(method_body("_restartSignalLocked"))
        self.assertIn("_resetSampleStateLocked(false);", restart)
        self.assertIn("_lastSignalMillis = millis();", restart)
        self.assertIn("_signalTimeoutFlag = false;", restart)
        self.assertIn("_clearWindowLocked();", method_body("_resetSampleStateLocked"))
        for field in ("_lastConvMicros", "_conversionTimeMicros"):
            self.assertIn(f"{field} = 0;", method_body("_clearWindowLocked"))

    def test_channel_change_and_adc_read_share_io_lock(self):
        header = normalized(HEADER.read_text(encoding="utf-8"))
        read_body = normalized(method_body("_readADCRaw"))
        channel_body = normalized(method_body("setChannelInUse"))

        self.assertIn("SemaphoreHandle_t _ioMutex = NULL;", header)
        locked = read_body.index("xSemaphoreTake(_ioMutex, (TickType_t)10)")
        recheck = read_body.index("digitalRead(_dout) != LOW", locked)
        self.assertLess(recheck, read_body.index("digitalWrite(_sck, HIGH);"))
        self.assertLess(read_body.index("_updateBuffer("), read_body.rindex("xSemaphoreGive(_ioMutex);"))
        self.assertLess(channel_body.index("xSemaphoreTake(_ioMutex, (TickType_t)10)"), channel_body.index("digitalWrite(_a0, channel ? HIGH : LOW);"))
        self.assertLess(channel_body.index("_restartSignalLocked();"), channel_body.rindex("xSemaphoreGive(_ioMutex);"))


    def test_power_operations_share_io_lock_with_reads(self):
        power_down = normalized(method_body("powerDown"))
        power_up = normalized(method_body("powerUp"))

        self.assertLess(power_down.index("xSemaphoreTake(_ioMutex, (TickType_t)10)"), power_down.index("digitalWrite(_pdwn, LOW);"))
        self.assertLess(power_down.index("digitalWrite(_sck, HIGH);"), power_down.rindex("xSemaphoreGive(_ioMutex);"))
        self.assertLess(power_up.index("xSemaphoreTake(_ioMutex, (TickType_t)10)"), power_up.index("digitalWrite(_sck, LOW);"))
        self.assertLess(power_up.index("xSemaphoreTake(_mutex"), power_up.index("digitalWrite(_sck, LOW);"))
        self.assertLess(power_up.index("_restartSignalLocked();"), power_up.rindex("xSemaphoreGive(_ioMutex);"))

    def test_callers_only_report_reads_after_io_lock_success(self):
        task_body = normalized(method_body("_samplingTask"))
        update_body = normalized(method_body("update"))
        refresh_body = normalized(method_body("refreshDataSet"))

        for body in (task_body, update_body, refresh_body):
            self.assertIn("_readADCRaw();", body)
            self.assertNotIn("_signalTimeoutFlag = false;", body)
        self.assertIn("return result == ReadResult::Partial || result == ReadResult::Full;", update_body)
        self.assertIn("if (result == ReadResult::Full) return true;", refresh_body)

    def test_refresh_dataset_clears_timeout_after_successful_read(self):
        commit = normalized(method_body("_updateBuffer"))
        self.assertLess(commit.index("return ReadResult::Failed;"), commit.index("_lastSignalMillis ="))
        self.assertLess(commit.index("_lastSignalMillis ="), commit.index("_signalTimeoutFlag = false;"))
        self.assertLess(commit.index("_signalTimeoutFlag = false;"), commit.index("_captureDebugInfoLocked()"))


    def test_refresh_dataset_uses_scaled_timeout(self):
        refresh_body = normalized(method_body("refreshDataSet"))
        helper_body = normalized(method_body("_refreshTimeoutForCount"))

        self.assertIn("targetCount = _samplesInUse;", refresh_body)
        self.assertNotIn("_ignHigh", refresh_body)
        self.assertNotIn("_ignLow", refresh_body)
        self.assertIn("unsigned long timeoutMs = _refreshTimeoutForCount(targetCount);", refresh_body)
        self.assertIn("millis() - startedAt <= timeoutMs", refresh_body)
        self.assertIn("_markTimeout(false);", refresh_body)
        self.assertNotIn("_conversionTimeMicros", helper_body)
        self.assertIn("ADS1232_DEFAULT_CONVERSION_MS", helper_body)
        self.assertIn("ADS1232_REFRESH_TIMEOUT_MARGIN_MS", helper_body)
        self.assertNotIn("+ 5000", refresh_body)



    def test_adc_raw_values_are_sign_extended(self):
        read_body = normalized(method_body("_readADCRaw"))
        update_body = normalized(method_body("_updateBuffer"))

        self.assertIn("int32_t signedData = (data & 0x800000UL) ? (int32_t)(data | 0xFF000000UL) : (int32_t)data;", read_body)
        self.assertIn("_updateBuffer((long)signedData, dataOutOfRange, frameError);", read_body)
        self.assertNotIn("data = data ^ 0x800000", read_body)
        self.assertIn("newValue = -newValue;", update_body)
        self.assertNotIn("0xFFFFFF - newValue", update_body)

    def test_data_out_of_range_tracks_adc_saturation_codes(self):
        read_body = normalized(method_body("_readADCRaw"))
        update_body = normalized(method_body("_updateBuffer"))
        debug_body = normalized(method_body("_captureDebugInfoLocked"))

        self.assertIn("bool dataOutOfRange = (data == 0x7FFFFF || data == 0x800000);", read_body)
        self.assertIn("_lastDataOutOfRange = !frameError && dataOutOfRange;", update_body)
        self.assertLess(update_body.index("ReadResult::Clipped"), update_body.index("_dataBuffer[_bufferIdx]"))
        self.assertIn("info.dataOutOfRange = _lastDataOutOfRange;", debug_body)
        self.assertNotIn("_lastRawValue > 0xFFFFFF", debug_body)

    def test_debug_snapshot_reports_conversion_freshness(self):
        header = normalized(HEADER.read_text(encoding="utf-8"))
        update_body = normalized(method_body("_updateBuffer"))
        debug_body = normalized(method_body("_captureDebugInfoLocked"))

        self.assertIn("uint32_t conversionSequence;", header)
        self.assertIn("unsigned long lastConversionTimestamp;", header)
        self.assertIn("int validSamples;", header)
        self.assertIn("_conversionSequence++;", update_body)
        self.assertIn("_lastConversionTimestamp = millis();", update_body)
        self.assertIn("info.conversionSequence = _conversionSequence;", debug_body)
        self.assertIn("info.lastConversionTimestamp = _lastConversionTimestamp;", debug_body)
        self.assertIn("info.validSamples = _validSamples;", debug_body)

    def test_unused_channel_pin_returns_minus_one(self):
        body = normalized(method_body("getChannelInUse"))

        self.assertIn("if (_a0 == 255) return -1;", body)


if __name__ == "__main__":
    unittest.main()
