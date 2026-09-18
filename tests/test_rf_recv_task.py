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


if __name__ == "__main__":
    test_rf_receive_falls_back_to_latched_low_gio1_when_irq_edge_is_missed()
