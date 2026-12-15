from pathlib import Path
import re


SOURCE = Path(__file__).resolve().parents[1] / "main" / "test.c"


def _function_body(source: str, name: str) -> str:
    match = re.search(rf"static\s+\w+\s+{name}\s*\([^;{{}}]*\)\s*\{{", source)
    if not match:
        raise AssertionError(f"Could not find function {name}")

    brace = source.index("{", match.start())
    depth = 0
    for index in range(brace, len(source)):
        char = source[index]
        if char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                return source[brace:index + 1]

    raise AssertionError(f"Could not find function body for {name}")


def test_rf_receive_falls_back_to_latched_low_gio1_when_irq_edge_is_missed() -> None:
    source = SOURCE.read_text(encoding="utf-8")
    body = _function_body(source, "rf_recv_task")

    wait_match = re.search(
        r"bool\s+(\w+)\s*=\s*xTaskNotifyWait\s*\([^;]+pdMS_TO_TICKS\(100\)\s*\)",
        body,
        re.S,
    )
    assert wait_match, "RF receive must keep the notify result for fallback handling"

    notified = wait_match.group(1)
    fallback_match = re.search(
        rf"if\s*\(\s*!{notified}\s*&&\s*GIO1S\s*!=\s*0\s*\)\s*"
        r"\{\s*continue;\s*\}",
        body,
        re.S,
    )
    assert fallback_match, "RF receive must read FIFO when GIO1 is already latched low"

    assert fallback_match.end() < body.index("A7169_GetData")
    assert "RF_ENABLE_BIT" in body[body.index("A7169_GetData"):]
    assert "rf_seen_record" in body


def test_a7169_delays_and_init_retry_are_safe_at_100hz_tick() -> None:
    root = SOURCE.parents[1]
    blt_gpio = (root / "main" / "A7169" / "blt_gpio.h").read_text(encoding="utf-8")
    a7169_c = (root / "main" / "A7169" / "A7169.c").read_text(encoding="utf-8")
    test_c = SOURCE.read_text(encoding="utf-8")

    # WaitMs must not truncate <10ms to 0 ticks at FREERTOS_HZ=100
    assert "esp_rom_delay_us" in blt_gpio
    assert "(ms) < 10" in blt_gpio
    # Crystal stabilization delay must be 800us (not 8us)
    assert "A7169_DelayUS(800);" in a7169_c
    assert "A7169_DelayUS(8);" not in a7169_c
    # app_main retries InitRF() on transient calibration failures
    assert "for (int attempt = 1; attempt <= 5; attempt++)" in test_c


if __name__ == "__main__":
    test_rf_receive_falls_back_to_latched_low_gio1_when_irq_edge_is_missed()
    test_a7169_delays_and_init_retry_are_safe_at_100hz_tick()
