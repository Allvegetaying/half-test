from pathlib import Path
import re


SOURCE = Path(__file__).resolve().parents[1] / "main" / "test.c"


def _function_body(source: str, name: str) -> str:
    match = re.search(rf"static\s+\w+\s+{name}\s*\([^;{{}}]*\)\s*\{{", source)
    if not match:
        raise AssertionError(f"Could not find function {name}")

    start = match.start()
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


def _clear_calls(body: str) -> list[str]:
    return re.findall(r"xEventGroupClearBits\s*\(\s*xEventFlags\s*,(.*?)\);", body, re.S)


def _set_calls(body: str) -> list[str]:
    return re.findall(r"xEventGroupSetBits\s*\(\s*xEventFlags\s*,(.*?)\);", body, re.S)


def test_adc_sampling_is_limited_to_active_detection_rounds() -> None:
    source = SOURCE.read_text(encoding="utf-8")

    assert "#define ADC_ENABLE_BIT" in source

    wakeup_body = _function_body(source, "sensor_wakeup_sequence")
    assert any("ADC_ENABLE_BIT" in call for call in _set_calls(wakeup_body))
    assert any("ADC_ENABLE_BIT" in call for call in _clear_calls(wakeup_body))

    for function in ("compare_and_report", "reset_compare_state", "worker_up_task"):
        body = _function_body(source, function)
        assert any("ADC_ENABLE_BIT" in call for call in _clear_calls(body)), function

    adc_body = _function_body(source, "adc_read_task")
    wait_pos = adc_body.find("xEventGroupWaitBits")
    read_pos = adc_body.find("battery_adc_read")
    assert wait_pos != -1
    assert wait_pos < read_pos


BLT_GPIO = Path(__file__).resolve().parents[1] / "main" / "A7169" / "blt_gpio.h"


def test_product_detection_uses_gpio12_and_gpio11_and_controls_sp49t_power() -> None:
    source = SOURCE.read_text(encoding="utf-8")
    blt_gpio = BLT_GPIO.read_text(encoding="utf-8")

    # 1. 新原理图引脚定义校验
    assert "#define SENSOR_WAKE_UART_GPIO GPIO_NUM_8" in source
    assert "#define CONTROL_GPIO_NUM1     GPIO_NUM_12" in source
    assert "#define CONTROL_GPIO_NUM2     GPIO_NUM_11" in source
    assert "#define SP49T_VBAT_CTRL_GPIO  GPIO_NUM_18" in source
    assert "#define CC2340_VBAT_CTRL_GPIO GPIO_NUM_7" in source
    assert "#define LF_125K_CTRL_GPIO     GPIO_NUM_40" in source
    assert "#define BATTERY_ADC_GPIO              GPIO_NUM_4" in source
    assert "#define BATTERY_ADC_CHANNEL           ADC_CHANNEL_3" in source
    assert "#define HOST_UART_TX_PIN    GPIO_NUM_3" in source
    assert "#define HOST_UART_RX_PIN    GPIO_NUM_10" in source
    assert "#define HOST_UART_DE_PIN    GPIO_NUM_9" in source
    assert "#define HOST_UART_PORT      UART_NUM_2" in source
    assert "gpio_set_level(HOST_UART_DE_PIN, 1)" in source
    assert "uart_wait_tx_done(HOST_UART_PORT" in source
    assert "gpio_set_level(HOST_UART_DE_PIN, 0)" in source

    # 2. A7169 433 引脚校验
    assert "#define A7169_CS_PIN        GPIO_NUM_38" in blt_gpio
    assert "#define A7169_CLK_PIN       GPIO_NUM_16" in blt_gpio
    assert "#define A7169_DIO_PIN       GPIO_NUM_48" in blt_gpio
    assert "#define A7169_GIO1_PIN      GPIO_NUM_39" in blt_gpio
    assert "#define A7169_GIO1_IRQ_PIN  A7169_GIO1_PIN" in source

    # 3. 供电开关极性与双行程开关控制校验 (有电池半成品模式：GPIO18 始终保持高电平断电，只用 P1.3 采电池电压)
    pwr_body = _function_body(source, "sp49t_vbat_set_power")
    assert "SP49T_VBAT_CTRL_GPIO" in pwr_body
    assert "enable ? 0 : 1" in pwr_body

    detect_body = _function_body(source, "pin_detect_task")
    assert "lv1 == 0 && lv2 == 0" in detect_body
    assert "lv1 == 1 && lv2 == 1" in detect_body
    assert "sp49t_vbat_set_power(false)" in detect_body
    assert "sp49t_vbat_set_power(both_pressed)" not in detect_body
    assert "sp49t_vbat_set_power(true)" not in source
    assert "reset_compare_state();" in detect_body

    reset_body = _function_body(source, "reset_compare_state")
    assert "uart1_chip_id[0] = '\\0'" in reset_body
    assert "rf_chip_id[0] = '\\0'" in reset_body
    assert "wake_recv_flag = 0" in reset_body
    assert any("UART1_DATA_READY" in call and "RF_DATA_READY" in call for call in _clear_calls(reset_body))

    # 4. 关键任务均已启用
    assert "GPIO10_IRQ_INIT();" in source
    assert 'xTaskCreate(pin_detect_task, "pin_detect"' in source
    assert 'xTaskCreate(rf_recv_task, "rf_recv"' in source
    assert 'xTaskCreate(uart1_event_task, "uart1_event"' in source
    assert 'xTaskCreate(worker_up_task, "worker_up"' in source


def test_adc_filters_power_on_and_rf_tx_transient_dips() -> None:
    source = SOURCE.read_text(encoding="utf-8")

    assert "#define BATTERY_ADC_SETTLE_DELAY_MS" in source
    assert "#define BATTERY_ADC_WINDOW_COUNT" in source
    assert "#define BATTERY_ADC_WINDOW_GAP_MS" in source

    read_body = _function_body(source, "battery_adc_read")
    assert "BATTERY_ADC_WINDOW_COUNT" in read_body
    assert "BATTERY_ADC_WINDOW_GAP_MS" in read_body
    assert "window_raw[BATTERY_ADC_WINDOW_COUNT - 2]" in read_body

    adc_body = _function_body(source, "adc_read_task")
    assert "BATTERY_ADC_SETTLE_DELAY_MS" in adc_body


if __name__ == "__main__":
    test_adc_sampling_is_limited_to_active_detection_rounds()
    test_product_detection_uses_gpio12_and_gpio11_and_controls_sp49t_power()
    test_adc_filters_power_on_and_rf_tx_transient_dips()
