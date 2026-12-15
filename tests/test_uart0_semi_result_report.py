from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROTOCOL_C = ROOT / "main" / "protocol" / "protocol.c"
PROTOCOL_H = ROOT / "main" / "protocol" / "protocol.h"
TEST_C = ROOT / "main" / "test.c"


def _crc16_kermit(payload: bytes) -> int:
    crc = 0
    for byte in payload:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc


def test_protocol_builds_the_uart0_semi_result_frame() -> None:
    payloads = {
        b"TPMS_S01,SEMI_RESULT,0,A1B2C3D4E5F6,101.3,24.5,0.98,3.25,0": 0xB159,
        b"TPMS_S01,SEMI_RESULT,0,A1B2C3D4E5F6,101.3,24.5,0.98,3.25,1": 0xA0D0,
        b"TPMS_S01,SEMI_RESULT,1,A1B2C3D4E5F6,101.3,24.5,0.98,3.25,0": 0x0B06,
        b"TPMS_S01,SEMI_RESULT,1,A1B2C3D4E5F6,101.3,24.5,0.98,3.25,1": 0x1A8F,
    }

    for payload, expected_crc in payloads.items():
        assert _crc16_kermit(payload) == expected_crc

    header = PROTOCOL_H.read_text(encoding="utf-8")
    source = PROTOCOL_C.read_text(encoding="utf-8")
    assert "uint8_t rf_ok" in header
    assert '"TPMS_S01,SEMI_RESULT,%u,%s,%.1f,%.1f,%.2f,%.2f,%u"' in source
    assert "rf_ok ? 1u : 0u" in source


def test_uart0_reports_normal_433_status_after_parsed_rf_data() -> None:
    source = TEST_C.read_text(encoding="utf-8")

    assert "static proto_semi_t uart1_semi;" in source
    assert "uart1_semi = st;" in source
    assert "proto_build_semi_result(frame, sizeof(frame), result, 0, &semi)" in source
    assert "uart0_send_string(frame);" in source
    assert "static volatile int battery_adc_last_mv = -1;" in source
    assert "semi.bat_v = (float)adc_mv / 1000.0f;" in source


def test_new_detection_rounds_clear_cached_uart1_data() -> None:
    source = TEST_C.read_text(encoding="utf-8")

    for function in ("reset_compare_state", "sensor_wakeup_sequence"):
        start = source.index(f"static void {function}")
        body = source[start:source.index("\n}", start) + 2]
        assert "memset(&uart1_semi, 0, sizeof(uart1_semi));" in body


def test_wakeup_failures_report_a_semi_result_failure_frame() -> None:
    source = TEST_C.read_text(encoding="utf-8")

    assert "static void report_semi_failure(void)" in source
    assert 'strcpy(semi.chip_id, "000000000000");' in source
    assert "uint8_t rf_status = (bits & RF_DATA_READY) ? 0 : 1;" in source
    assert "proto_build_semi_result(frame, sizeof(frame), 1, rf_status, &semi)" in source
    assert 'uart0_send_string("WAKEUP_FAIL' not in source
    assert "report_semi_failure();" in source


def test_semi_result_waits_for_adc_before_uploading() -> None:
    source = TEST_C.read_text(encoding="utf-8")

    report_start = source.index("static void compare_and_report")
    report_body = source[report_start:source.index("\n}", report_start) + 2]
    assert "int adc_mv = battery_adc_last_mv;" in report_body
    assert "if (adc_mv < 0)" in report_body
    assert "return;" in report_body[report_body.index("if (adc_mv < 0)"):]
    assert "BAT_SENSOR" not in report_body

    adc_start = source.index("static void adc_read_task")
    adc_body = source[adc_start:source.index("\n}", adc_start) + 2]
    set_pos = adc_body.index("battery_adc_last_mv = battery_mv;")
    report_pos = adc_body.index("compare_and_report();")
    assert set_pos < report_pos


def test_early_switch_release_reports_failure_without_duplicates() -> None:
    source = TEST_C.read_text(encoding="utf-8")

    assert "static volatile bool round_reported = true;" in source

    detect_start = source.index("static void pin_detect_task")
    detect_body = source[detect_start:source.index("\n}", detect_start) + 2]
    standby_pos = detect_body.index("lv1 == 1 && lv2 == 1")
    standby_branch = detect_body[standby_pos:]
    fail_pos = standby_branch.index("report_semi_failure();")
    reset_pos = standby_branch.index("reset_compare_state();")
    assert fail_pos < reset_pos

    for fn in ("compare_and_report", "report_semi_failure"):
        start = source.rindex(f"static void {fn}")
        body = source[start:source.index("\n}", start) + 2]
        assert "if (round_reported)" in body, fn
        assert "round_reported = true;" in body, fn

    reset_start = source.index("static void reset_compare_state")
    reset_body = source[reset_start:source.index("\n}", reset_start) + 2]
    assert "battery_adc_last_mv = -1;" in reset_body
    assert 'xTaskCreate(pin_detect_task, "pin_detect", 4096' in source


if __name__ == "__main__":
    test_protocol_builds_the_uart0_semi_result_frame()
    test_uart0_reports_normal_433_status_after_parsed_rf_data()
    test_new_detection_rounds_clear_cached_uart1_data()
    test_wakeup_failures_report_a_semi_result_failure_frame()
    test_semi_result_waits_for_adc_before_uploading()
    test_early_switch_release_reports_failure_without_duplicates()
