from pathlib import Path
import re
import unittest


ROOT = Path(__file__).resolve().parents[1]
HEADER = ROOT / "include" / "ADS1232_ADC.h"
SOURCE = ROOT / "src" / "ADS1232_ADC.cpp"


def method_body(name):
    text = SOURCE.read_text(encoding="utf-8")
    match = re.search(rf"\b\w+\s+ADS1232_ADC::{name}\(", text)
    if match is None:
        raise AssertionError(f"method not found: {name}")
    start = match.start()
    opening = text.index("{", start)
    depth = 0

    for index in range(opening, len(text)):
        if text[index] == "{":
            depth += 1
        if text[index] == "}":
            depth -= 1
            if depth == 0:
                return text[opening + 1:index]

    raise AssertionError(f"method body not found: {name}")


def normalized(text):
    return re.sub(r"\s+", " ", text).strip()


def calls(body):
    return [
        (match.group(1), re.sub(r"\s+", " ", match.group(2)).strip())
        for match in re.finditer(r"\b(digitalWrite|delayMicroseconds)\(([^;]+)\);", body)
    ]


def includes_ordered(actual, expected):
    cursor = 0

    for item in expected:
        try:
            cursor = actual.index(item, cursor) + 1
        except ValueError as error:
            raise AssertionError(f"missing ordered call: {item}") from error


class DefaultStartupTests(unittest.TestCase):
    def test_power_up_uses_ads1232_pdwn_toggle_sequence(self):
        includes_ordered(
            calls(method_body("powerUp")),
            [
                ("digitalWrite", "_sck, LOW"),
                ("digitalWrite", "_pdwn, LOW"),
                ("delayMicroseconds", "10"),
                ("digitalWrite", "_pdwn, HIGH"),
                ("delayMicroseconds", "26"),
                ("digitalWrite", "_pdwn, LOW"),
                ("delayMicroseconds", "26"),
                ("digitalWrite", "_pdwn, HIGH"),
            ],
        )

    def test_tare_no_delay_only_completes_with_samples(self):
        body = normalized(method_body("_tryTare"))
        self.assertIn("_tryTare(true);", method_body("tareNoDelay"))
        self.assertIn("while (!_tryTare(false))", method_body("tare"))
        self.assertIn("const bool ready = _validSamples > 0 && !_signalStaleLocked();", body)
        self.assertIn("_tareComplete = ready && notify;", body)
        self.assertIn("if (ready) { _tareOffset = _filteredAverageLocked();", body)


    def test_tare_fresh_no_delay_collects_fresh_samples_before_completion(self):
        body = normalized(method_body("_startFreshTare"))
        update_body = normalized(method_body("_updateBuffer"))
        commit_body = normalized(method_body("_commitFreshTareIfReadyLocked"))

        self.assertIn("_startFreshTare();", method_body("tareFreshNoDelay"))
        self.assertIn("_resetSampleStateLocked(false);", body)
        self.assertIn("_tareFreshPending = true;", body)
        self.assertIn("_validSamples < _samplesInUse", commit_body)
        self.assertNotIn("_tareComplete = true;", body)
        self.assertIn("_commitFreshTareIfReadyLocked();", update_body)
        self.assertIn("_tareOffset = _filteredAverageLocked();", commit_body)
        self.assertIn("_tareComplete = true;", commit_body)

    def test_weight_tare_and_debug_share_filtered_average(self):
        header = normalized(HEADER.read_text(encoding="utf-8"))
        helper_body = normalized(method_body("_filteredAverageLocked"))

        self.assertIn("float _filteredAverageLocked();", header)
        self.assertIn("if (_ignHigh && _validSamples > 2)", helper_body)
        self.assertIn("if (_ignLow && _validSamples > 2)", helper_body)
        for getter in ("getData", "getReading"):
            self.assertIn("_weightLocked()", method_body(getter))
        self.assertIn("(_filteredAverageLocked() - _tareOffset) * _calFactorRecip", method_body("_weightLocked"))
        self.assertIn("_tareOffset = _filteredAverageLocked();", normalized(method_body("_tryTare")))
        self.assertIn("_tareOffset = _filteredAverageLocked();", normalized(method_body("_commitFreshTareIfReadyLocked")))
        self.assertIn("info.smoothedValue = (long)_filteredAverageLocked();", normalized(method_body("_captureDebugInfoLocked")))

    def test_tare_fresh_timeout_marks_signal_timeout(self):
        body = normalized(method_body("tareFresh"))

        self.assertIn("const int count = _startFreshTare();", body)
        self.assertIn("unsigned long timeoutMs = _refreshTimeoutForCount(count);", body)
        self.assertIn("if (!_taskRunning) { update(); }", body)
        self.assertIn("_markTimeout(true);", body)
        self.assertIn("_tareFreshPending = false;", method_body("_markTimeout"))

    def test_tare_timeout_marks_signal_timeout(self):
        body = method_body("tare")

        self.assertIn("millis() - startedAt >= 2000", body)
        self.assertIn("_markTimeout(false);", body)
        self.assertIn("_signalTimeoutFlag = true;", method_body("_markTimeout"))

    def test_begin_task_clamps_interval_and_handles_creation_failure(self):
        body = normalized(method_body("beginTask"))

        self.assertIn(
            "_taskIntervalMs = intervalMs < ADS1232_MIN_TASK_INTERVAL_MS ? ADS1232_MIN_TASK_INTERVAL_MS : intervalMs;",
            body,
        )
        self.assertIn("BaseType_t taskStatus = xTaskCreate(", body)
        self.assertNotIn("xTaskCreatePinnedToCore", body)
        self.assertLess(body.index("_taskRunning = true;"), body.index("BaseType_t taskStatus = xTaskCreate("))
        self.assertNotIn("instance->_taskRunning = true;", body)
        self.assertIn("if (taskStatus != pdPASS)", body)
        self.assertIn("_taskRunning = false;", body)
        self.assertIn("vSemaphoreDelete(_taskStopped);", body)

    def test_polling_update_maintains_signal_timeout(self):
        body = method_body("_updateBuffer")
        self.assertIn("_lastSignalMillis = _lastConversionTimestamp;", body)
        self.assertIn("_signalTimeoutFlag = false;", body)
        self.assertIn("_signalTimeoutFlag = _signalStaleLocked();", method_body("_readADCRaw"))
        self.assertIn("millis() - _lastSignalMillis > _signalTimeoutMs", method_body("_signalStaleLocked"))
        self.assertIn("result = _signalTimeoutFlag;", method_body("getSignalTimeoutFlag"))


if __name__ == "__main__":
    unittest.main()
