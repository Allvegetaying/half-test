/*
 * SPDX-FileCopyrightText: 2010-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

#include <stdio.h>
#include <stdbool.h>
#include <inttypes.h>
#include <stdint.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "esp_err.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_system.h"
#include "esp_rom_sys.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "string.h"
#include "A7169/A7169.h"
#include "protocol.h"

// 传感器唤醒脚与传感器 TX 共线，工装侧共用 UART1 RX (新原理图 PP1 -> GPIO8)
#define SENSOR_WAKE_UART_GPIO GPIO_NUM_8
#define WAKEUP_GPIO_NUM       SENSOR_WAKE_UART_GPIO
// 行程开关双检测 (SW2=Key1 -> GPIO12, SW3=Key2 -> GPIO11，低电平按下)
#define CONTROL_GPIO_NUM1     GPIO_NUM_12
#define CONTROL_GPIO_NUM2     GPIO_NUM_11
// 433 传感器 (SP49T) 供电控制 (Q62 AO3401A P-MOS：低电平导通供电，高电平断开；有电池半成品测压时保持高电平断电)
#define SP49T_VBAT_CTRL_GPIO  GPIO_NUM_18
// 蓝牙传感器 (CC2340) 供电控制 (Q63 AO3401A P-MOS：433 模式下保持高电平断开)
#define CC2340_VBAT_CTRL_GPIO GPIO_NUM_7
// 125K 低频驱动 (U6 TC4428AEOA)：半成品检测模式下强制拉低关闭，禁止浮空
#define LF_125K_CTRL_GPIO     GPIO_NUM_40

#define BATTERY_ADC_GPIO              GPIO_NUM_4
#define BATTERY_ADC_UNIT              ADC_UNIT_1
#define BATTERY_ADC_CHANNEL           ADC_CHANNEL_3
#define BATTERY_ADC_ATTEN             ADC_ATTEN_DB_12
#define BATTERY_ADC_BITWIDTH          ADC_BITWIDTH_DEFAULT
#define BATTERY_ADC_SAMPLE_COUNT      16
#define BATTERY_ADC_WINDOW_COUNT      5
#define BATTERY_ADC_WINDOW_GAP_MS     20
#define BATTERY_ADC_SETTLE_DELAY_MS   150
#define BATTERY_ADC_SAMPLE_PERIOD_MS  100

// Battery voltage = ADC pin voltage * NUM / DEN. (R44=100R, R53=100K when J3 closed)
#define BATTERY_DIVIDER_NUM           1001
#define BATTERY_DIVIDER_DEN           1000
#define BATTERY_ADC_REF_MV            3300
#define BATTERY_ADC_MAX_RAW           4095

// 上位机 RS485 通信串口 (U4 SP3485EEN -> CN1)；UART0 保留给板载 CH343P USB 调试日志
#define HOST_UART_TX_PIN    GPIO_NUM_3
#define HOST_UART_RX_PIN    GPIO_NUM_10
#define HOST_UART_DE_PIN    GPIO_NUM_9
#define HOST_UART_PORT      UART_NUM_2
#define HOST_UART_BAUD_RATE 115200
#define BUF_SIZE            1024

// UART1 引脚定义 (433 传感器 P1 仅单线 PP1 接收，无独立 TX)
#define UART1_TX_PIN    UART_PIN_NO_CHANGE
#define UART1_RX_PIN    ((int)SENSOR_WAKE_UART_GPIO)
#define UART1_PORT      UART_NUM_1
#define UART1_BAUD_RATE 19200

// 传感器通信串口队列
static QueueHandle_t uart1_queue;
// 上位机通信串口队列
static QueueHandle_t uart0_queue;

// 事件标志组
static EventGroupHandle_t xEventFlags;
#define UART1_ENABLE_BIT   (1 << 0)   // UART1 使能位
#define RF_ENABLE_BIT      (1 << 1)   // 433 RF 使能位
#define UART1_DATA_READY   (1 << 2)   // UART1 数据就绪
#define RF_DATA_READY      (1 << 3)   // 433 数据就绪
#define ADC_ENABLE_BIT     (1 << 4)   // ADC 采样使能位

// 数据对比缓冲区
#define RF_SEEN_ID_MAX     8
static char uart1_chip_id[PROTO_CHIP_ID_MAX + 1];
static proto_semi_t uart1_semi;
static char rf_chip_id[PROTO_CHIP_ID_MAX + 1];
static char rf_seen_ids[RF_SEEN_ID_MAX][PROTO_CHIP_ID_MAX + 1];
static uint8_t rf_seen_count = 0;
static proto_rx_t uart1_rx;
static SemaphoreHandle_t uart1_rx_mutex;
static SemaphoreHandle_t s_report_mutex;
static SemaphoreHandle_t host_uart_tx_mutex;
static volatile uint8_t wakeup_break_expected = 0;
static volatile uint8_t wake_recv_flag = 0;
static adc_oneshot_unit_handle_t battery_adc_handle = NULL;
static adc_cali_handle_t battery_adc_cali_handle = NULL;
static bool battery_adc_cali_enabled = false;
/* 最近一次成功的 ADC 实测电池电压(mV)，-1 表示当前检测轮尚未采到有效值 */
static volatile int battery_adc_last_mv = -1;
/* 本检测轮是否已上报过结果（true 表示已上报或当前无活跃轮次，确保每轮有且仅上报 1 帧） */
static volatile bool round_reported = true;

// 函数声明
static uint8_t control_gpio_read_level(uint8_t gpio_num);
static void sp49t_vbat_set_power(bool enable);
static void on_uart1_frame(const char *line, void *ctx);
static void uart1_rx_reset(void);
static void uart1_process_rx_bytes(const uint8_t *data, int len, const char *source);
static int uart1_poll_buffered_data(const char *source);
static esp_err_t battery_adc_init(void);
static esp_err_t battery_adc_read(int *raw_avg, int *battery_mv);
static void report_semi_failure(void);

uint8_t state1=0;

void GPIO_INIT()
{
    // 唤醒/传感器TX共线脚默认释放，UART1_INIT 后切到 UART RX 接收
    gpio_set_level(WAKEUP_GPIO_NUM, 1);
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << WAKEUP_GPIO_NUM),
        .mode = GPIO_MODE_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
    gpio_set_level(WAKEUP_GPIO_NUM, 1);

    // 配置两路行程开关引脚为输入模式 (Key1=GPIO12, Key2=GPIO11，低电平有效)
    gpio_config_t io_conf2 = {
        .pin_bit_mask = (1ULL << CONTROL_GPIO_NUM1) | (1ULL << CONTROL_GPIO_NUM2),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf2);

    // SP49T(GPIO18) 与 CC2340(GPIO7) 供电控制(P-MOS)：默认高电平断电，避免上电误供电
    gpio_set_level(SP49T_VBAT_CTRL_GPIO, 1);
    gpio_set_level(CC2340_VBAT_CTRL_GPIO, 1);
    gpio_config_t io_conf_pwr = {
        .pin_bit_mask = (1ULL << SP49T_VBAT_CTRL_GPIO) | (1ULL << CC2340_VBAT_CTRL_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf_pwr);
    gpio_set_level(SP49T_VBAT_CTRL_GPIO, 1);
    gpio_set_level(CC2340_VBAT_CTRL_GPIO, 1);

    // 125K 低频驱动 (GPIO40 -> U6 TC4428AEOA)：半成品检测模式下推挽输出低电平关闭，禁止浮空
    gpio_set_level(LF_125K_CTRL_GPIO, 0);
    gpio_config_t io_conf_125k = {
        .pin_bit_mask = (1ULL << LF_125K_CTRL_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf_125k);
    gpio_set_level(LF_125K_CTRL_GPIO, 0);

    // 上位机 RS485 方向控制脚 (GPIO9 -> U4 SP3485EEN DE/~RE)：默认拉低处于接收态
    gpio_set_level(HOST_UART_DE_PIN, 0);
    gpio_config_t io_conf_485de = {
        .pin_bit_mask = (1ULL << HOST_UART_DE_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf_485de);
    gpio_set_level(HOST_UART_DE_PIN, 0);

    // 复位 A7169 SDIO 引脚 IO_MUX，确保处于普通 GPIO 模式
    gpio_reset_pin(A7169_DIO_PIN);
}

// 433 传感器 (SP49T) 供电开关控制：Q62(P-MOS) 低电平导通供电，高电平截止断电
static void sp49t_vbat_set_power(bool enable)
{
    gpio_set_level(SP49T_VBAT_CTRL_GPIO, enable ? 0 : 1);
}

// 传感器通信串口
void UART1_INIT(void)
{
    // 配置UART1参数
    const uart_config_t uart_config = 
    {
        .baud_rate = UART1_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(UART1_PORT, BUF_SIZE * 2, BUF_SIZE, 20, &uart1_queue, 0);
    uart_param_config(UART1_PORT, &uart_config);
    uart_set_pin(UART1_PORT, UART1_TX_PIN, UART1_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    gpio_pullup_en(UART1_RX_PIN);
    gpio_pulldown_dis(UART1_RX_PIN);

    printf("UART1 初始化完成 (TX: 未使用, RX/唤醒: GPIO%d, 波特率: %d)\n",
           UART1_RX_PIN, UART1_BAUD_RATE);
}
// 上位机 RS485 通信串口 (UART2 + 手动精确方向控制 DE=GPIO9；UART0 同步镜像输出至 CH343P)
void UART0_INIT(void)
{
    const uart_config_t uart_config = 
    {
        .baud_rate = HOST_UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err1 = uart_driver_install(HOST_UART_PORT, BUF_SIZE * 2, 0, 20, &uart0_queue, 0);
    esp_err_t err2 = uart_param_config(HOST_UART_PORT, &uart_config);
    esp_err_t err3 = uart_set_pin(HOST_UART_PORT, HOST_UART_TX_PIN, HOST_UART_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    printf("上位机 RS485(UART%d) 初始化完成 (TX: GPIO%d, RX: GPIO%d, DE: GPIO%d, 波特率: %d, err=%d/%d/%d)\n",
           HOST_UART_PORT, HOST_UART_TX_PIN, HOST_UART_RX_PIN, HOST_UART_DE_PIN, HOST_UART_BAUD_RATE,
           (int)err1, (int)err2, (int)err3);
}

// 上位机 RS485 发送字符串（同时镜像打印到板载 USB 调试口 COM9，确保 RS485 与 USB 均可见完整协议帧）
static void uart0_send_string(const char* str)
{
    if (!str)
        return;
    size_t len = strlen(str);
    if (len == 0)
        return;

    if (host_uart_tx_mutex)
        xSemaphoreTake(host_uart_tx_mutex, portMAX_DELAY);

    gpio_set_level(HOST_UART_DE_PIN, 1);   // 切换 SP3485EEN 为发送态 (DE=1, ~RE=1)
    esp_rom_delay_us(200);                 // 等待收发器输出使能稳定，避免切掉首字节
    uart_write_bytes(HOST_UART_PORT, str, len);
    uart_wait_tx_done(HOST_UART_PORT, pdMS_TO_TICKS(100));
    esp_rom_delay_us(200);                 // 等待最后停止位完全离开总线再关断驱动
    gpio_set_level(HOST_UART_DE_PIN, 0);   // 切回接收态 (DE=0, ~RE=0)

    if (host_uart_tx_mutex)
        xSemaphoreGive(host_uart_tx_mutex);

    printf("%s", str);
}

// 本轮 433 收到过的 ID 去重记录（防止邻台 433 串扰抢占锁死本轮匹配）
static void rf_seen_record(const char *chip_id)
{
    if (!chip_id || chip_id[0] == '\0')
        return;
    for (uint8_t i = 0; i < rf_seen_count; i++)
    {
        if (proto_chip_id_equal(rf_seen_ids[i], chip_id))
            return;
    }
    if (rf_seen_count < RF_SEEN_ID_MAX)
    {
        strncpy(rf_seen_ids[rf_seen_count], chip_id, PROTO_CHIP_ID_MAX);
        rf_seen_ids[rf_seen_count][PROTO_CHIP_ID_MAX] = '\0';
        rf_seen_count++;
    }
}

static bool rf_seen_contains(const char *chip_id)
{
    if (!chip_id || chip_id[0] == '\0')
        return false;
    for (uint8_t i = 0; i < rf_seen_count; i++)
    {
        if (proto_chip_id_equal(rf_seen_ids[i], chip_id))
            return true;
    }
    return false;
}

// 数据对比与结果上报
static void compare_and_report(void)
{
    if (s_report_mutex)
        xSemaphoreTake(s_report_mutex, portMAX_DELAY);

    if (round_reported)
    {
        if (s_report_mutex)
            xSemaphoreGive(s_report_mutex);
        return;
    }

    EventBits_t bits = xEventGroupGetBits(xEventFlags);
    if (!(bits & UART1_DATA_READY) || !(bits & RF_DATA_READY))
    {
        if (s_report_mutex)
            xSemaphoreGive(s_report_mutex);
        return;
    }

    uint8_t result = proto_chip_id_equal(uart1_chip_id, rf_chip_id) ? 0 : 1;
    char frame[PROTO_FRAME_MAX + 1];

    /* 上报帧的 BAT_V 用工装 ADC 实测电压替换传感器自报值（本检测轮已采到才用） */
    proto_semi_t semi = uart1_semi;
    int adc_mv = battery_adc_last_mv;
    if (adc_mv < 0)
    {
        if (s_report_mutex)
            xSemaphoreGive(s_report_mutex);
        return;
    }
    semi.bat_v = (float)adc_mv / 1000.0f;

    if (proto_build_semi_result(frame, sizeof(frame), result, 0, &semi) > 0)
        uart0_send_string(frame);

    printf("SEMI_RESULT UART_ID=%s RF_ID=%s RESULT=%u",
           uart1_chip_id, rf_chip_id, result);
    printf(" BAT_ADC=%d.%03dV\n", adc_mv / 1000, adc_mv % 1000);

    round_reported = true;
    uart1_chip_id[0] = '\0';
    memset(&uart1_semi, 0, sizeof(uart1_semi));
    rf_chip_id[0] = '\0';
    rf_seen_count = 0;
    xEventGroupClearBits(xEventFlags,
                         UART1_DATA_READY | RF_DATA_READY |
                         UART1_ENABLE_BIT | RF_ENABLE_BIT |
                         ADC_ENABLE_BIT);

    if (s_report_mutex)
        xSemaphoreGive(s_report_mutex);
}

// 失败结果上报（超时失败或行程开关提前抬起且本轮未出结果时触发，防产线卡死且防重复上报）
static void report_semi_failure(void)
{
    if (s_report_mutex)
        xSemaphoreTake(s_report_mutex, portMAX_DELAY);

    if (round_reported)
    {
        if (s_report_mutex)
            xSemaphoreGive(s_report_mutex);
        return;
    }

    EventBits_t bits = xEventGroupGetBits(xEventFlags);
    if (uart1_chip_id[0] == '\0' && rf_seen_count > 0)
        bits |= RF_DATA_READY;
    uint8_t rf_status = (bits & RF_DATA_READY) ? 0 : 1;
    proto_semi_t semi = uart1_semi;
    char frame[PROTO_FRAME_MAX + 1];

    if (semi.chip_id[0] == '\0')
    {
        strcpy(semi.chip_id, "000000000000");
        if (rf_chip_id[0] != '\0')
            strncpy(semi.chip_id, rf_chip_id, sizeof(semi.chip_id) - 1);
        semi.chip_id[sizeof(semi.chip_id) - 1] = '\0';
    }

    int adc_mv = battery_adc_last_mv;
    if (adc_mv >= 0)
        semi.bat_v = (float)adc_mv / 1000.0f;

    if (proto_build_semi_result(frame, sizeof(frame), 1, rf_status, &semi) > 0)
        uart0_send_string(frame);

    printf("SEMI_RESULT FAIL UART_ID=%s RF_ID=%s 433_OK=%u",
           uart1_chip_id, rf_chip_id, rf_status);
    if (adc_mv >= 0)
        printf(" BAT_ADC=%d.%03dV\n", adc_mv / 1000, adc_mv % 1000);
    else
        printf(" BAT_SENSOR=%.2fV\n", semi.bat_v);

    round_reported = true;
    xEventGroupClearBits(xEventFlags,
                         UART1_DATA_READY | RF_DATA_READY |
                         UART1_ENABLE_BIT | RF_ENABLE_BIT |
                         ADC_ENABLE_BIT);

    if (s_report_mutex)
        xSemaphoreGive(s_report_mutex);
}

static void reset_compare_state(void)
{
    if (s_report_mutex)
        xSemaphoreTake(s_report_mutex, portMAX_DELAY);
    uart1_chip_id[0] = '\0';
    memset(&uart1_semi, 0, sizeof(uart1_semi));
    rf_chip_id[0] = '\0';
    rf_seen_count = 0;
    wake_recv_flag = 0;
    battery_adc_last_mv = -1;
    xEventGroupClearBits(xEventFlags,
                         UART1_DATA_READY | RF_DATA_READY |
                         UART1_ENABLE_BIT | RF_ENABLE_BIT |
                         ADC_ENABLE_BIT);
    if (s_report_mutex)
        xSemaphoreGive(s_report_mutex);
    uart0_send_string("RESET: 已重置，等待下一轮检测\r\n");
}


static void uart1_restore_rx_pin(void)
{
    uart_set_pin(UART1_PORT, UART1_TX_PIN, UART1_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    gpio_pullup_en(UART1_RX_PIN);
    gpio_pulldown_dis(UART1_RX_PIN);
}

//唤醒/传感器TX共线脚控制：拉低时切 GPIO 开漏输出，释放时恢复 UART RX
static void wakeup_gpio_set_level(uint32_t level)
{
    if (level == 0)
    {
        wakeup_break_expected = 1;
        uart_disable_rx_intr(UART1_PORT);
        gpio_config_t io_conf = {
            .pin_bit_mask = (1ULL << WAKEUP_GPIO_NUM),
            .mode = GPIO_MODE_OUTPUT_OD,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };
        gpio_config(&io_conf);
        gpio_set_level(WAKEUP_GPIO_NUM, 0);
        return;
    }

    gpio_set_level(WAKEUP_GPIO_NUM, 1);
    uart1_restore_rx_pin();
    uart_enable_rx_intr(UART1_PORT);
}

// 定义状态
#define PIN_ACTIVE   1   // 激活状态
#define PIN_STANDBY  0   // 待机状态

// 唤醒序列参数
#define WAKEUP_ATTEMPTS      5     // 唤醒拉低次数
#define WAKEUP_LOW_PULSE_MS  50     // 单次拉低脉冲宽度(ms)
#define WAKEUP_LISTEN_MS     1000  // 每次拉低释放后的监听窗口(ms)
                                     // DUT 从"被唤醒 -> 上电启动 -> 回传第一帧"通常要数百 ms，
                                     // 窗口太短时，迟到的响应会在下一轮唤醒的清队列操作里被冲掉。

// 唤醒次数内传感器是否已回传数据


// A7169 GIO1 中断引脚定义 (与 blt_gpio.h 保持一致：GPIO39)
#define A7169_GIO1_IRQ_PIN  A7169_GIO1_PIN

// 任务句柄
static TaskHandle_t xDetectTaskHandle = NULL;
static TaskHandle_t xWorkerTaskHandle = NULL;
static TaskHandle_t xRfRecvTaskHandle = NULL;  // 433 RF接收任务句柄

// GPIO12(Key1)+GPIO11(Key2) 双行程开关检测任务：两开关同时按下启动采集；同时抬起复位等待下一轮（有电池半成品模式 GPIO18 保持高电平断电）
#define START_GPIO1   CONTROL_GPIO_NUM1   // GPIO12 (Key1 / SW2)
#define START_GPIO2   CONTROL_GPIO_NUM2   // GPIO11 (Key2 / SW3)

static void pin_detect_task(void *pvParameters)
{
    printf("双行程开关检测任务启动 (GPIO%d + GPIO%d，供电控制: GPIO%d 保持高电平断电)\n",
           START_GPIO1, START_GPIO2, SP49T_VBAT_CTRL_GPIO);
    printf("规则：两引脚同时为低 -> 通知激活（不对外供电，仅经 ADC_SP49T 采电池电压）；同时为高 -> 复位等待下一轮\n");

    uint8_t last_state = PIN_STANDBY;

    // 读取初始状态；半成品自带电池，测试与待机全程保持 GPIO18 高电平断电（关断 Q62）
    uint8_t lv1 = control_gpio_read_level(START_GPIO1);
    uint8_t lv2 = control_gpio_read_level(START_GPIO2);
    bool both_pressed = (lv1 == 0 && lv2 == 0);
    sp49t_vbat_set_power(false);
    if (both_pressed)
    {
        printf("初始状态：GPIO%d=0 GPIO%d=0 -> 通知激活（GPIO%d=1 不对外供电）\n",
               START_GPIO1, START_GPIO2, SP49T_VBAT_CTRL_GPIO);
        if (s_report_mutex)
            xSemaphoreTake(s_report_mutex, portMAX_DELAY);
        round_reported = false;
        if (s_report_mutex)
            xSemaphoreGive(s_report_mutex);
        last_state = PIN_ACTIVE;
        xTaskNotify(xWorkerTaskHandle, PIN_ACTIVE, eSetValueWithOverwrite);
    }
    else
    {
        printf("初始状态：GPIO%d=%d GPIO%d=%d -> 通知待机（GPIO%d=1 不对外供电）\n",
               START_GPIO1, lv1, START_GPIO2, lv2, SP49T_VBAT_CTRL_GPIO);
        last_state = PIN_STANDBY;
        xTaskNotify(xWorkerTaskHandle, PIN_STANDBY, eSetValueWithOverwrite);
    }

    while (1)
    {
        lv1 = control_gpio_read_level(START_GPIO1);
        lv2 = control_gpio_read_level(START_GPIO2);

        // 半成品自带电池：始终保持 GPIO18 高电平关断 Q62，避免外部 3.3V 灌入 P1.3 电池采样脚
        both_pressed = (lv1 == 0 && lv2 == 0);
        sp49t_vbat_set_power(false);

        if (both_pressed && last_state != PIN_ACTIVE)
        {
            // 两引脚同时低电平 -> 激活采集
            printf("GPIO%d=0 GPIO%d=0 -> 通知激活（不对外供电）\n", START_GPIO1, START_GPIO2);
            if (s_report_mutex)
                xSemaphoreTake(s_report_mutex, portMAX_DELAY);
            round_reported = false;
            if (s_report_mutex)
                xSemaphoreGive(s_report_mutex);
            last_state = PIN_ACTIVE;
            xTaskNotify(xWorkerTaskHandle, PIN_ACTIVE, eSetValueWithOverwrite);
        }
        else if (lv1 == 1 && lv2 == 1 && last_state != PIN_STANDBY)
        {
            // 两引脚同时高电平 -> 若本轮尚未上报过结果则立即补报失败帧，避免产线卡死，随后复位待机
            printf("GPIO%d=1 GPIO%d=1 -> 通知待机（等待下一轮）\n", START_GPIO1, START_GPIO2);
            last_state = PIN_STANDBY;
            report_semi_failure();
            reset_compare_state();
            xTaskNotify(xWorkerTaskHandle, PIN_STANDBY, eSetValueWithOverwrite);
        }
        // 其他情况（一个高一个低）：保持当前状态，待双高时复位

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// 传感器唤醒序列：最多拉低 WAKEUP_ATTEMPTS 次；期间收到数据视为成功，否则判定失败
static void sensor_wakeup_sequence(void)
{
    if (s_report_mutex)
        xSemaphoreTake(s_report_mutex, portMAX_DELAY);
    if (round_reported)
    {
        if (s_report_mutex)
            xSemaphoreGive(s_report_mutex);
        return;
    }
    uart1_chip_id[0] = '\0';
    memset(&uart1_semi, 0, sizeof(uart1_semi));
    rf_chip_id[0] = '\0';
    rf_seen_count = 0;
    xEventGroupClearBits(xEventFlags,
                         UART1_DATA_READY | RF_DATA_READY |
                         UART1_ENABLE_BIT | RF_ENABLE_BIT |
                         ADC_ENABLE_BIT);
    wake_recv_flag = 0;
    battery_adc_last_mv = -1;   /* 新一轮开始，旧轮 ADC 值作废 */
    if (s_report_mutex)
        xSemaphoreGive(s_report_mutex);
    wakeup_gpio_set_level(1);
    vTaskDelay(pdMS_TO_TICKS(50)); /* 等待行程开关与探针接触稳定 */

    /* 先在未持 s_report_mutex 时清理 UART1 残留缓冲，避免与 uart1_rx_mutex 锁序反转 */
    uart_flush_input(UART1_PORT);
    xQueueReset(uart1_queue);
    uart1_rx_reset();

    if (s_report_mutex)
        xSemaphoreTake(s_report_mutex, portMAX_DELAY);
    if (round_reported)
    {
        if (s_report_mutex)
            xSemaphoreGive(s_report_mutex);
        wakeup_gpio_set_level(1);
        return;
    }
    xEventGroupSetBits(xEventFlags, UART1_ENABLE_BIT | RF_ENABLE_BIT | ADC_ENABLE_BIT);
    if (s_report_mutex)
        xSemaphoreGive(s_report_mutex);

    for (int i = 0; i < WAKEUP_ATTEMPTS; i++)
    {
        if (!(xEventGroupGetBits(xEventFlags) & UART1_ENABLE_BIT))
        {
            wakeup_gpio_set_level(1);
            return;
        }
        if (!wake_recv_flag)
        {
            wakeup_gpio_set_level(0);
            vTaskDelay(pdMS_TO_TICKS(WAKEUP_LOW_PULSE_MS));
            uart_flush_input(UART1_PORT);
            xQueueReset(uart1_queue);
            uart1_rx_reset();
            wakeup_gpio_set_level(1);
        }

        for (int left = WAKEUP_LISTEN_MS; left > 0; left -= 50)
        {
            uart1_poll_buffered_data("轮询");
            if (!(xEventGroupGetBits(xEventFlags) & UART1_ENABLE_BIT))
                return;
            vTaskDelay(pdMS_TO_TICKS(50));
            if (!(xEventGroupGetBits(xEventFlags) & UART1_ENABLE_BIT))
                return;
        }

        if (wake_recv_flag)
        {
            printf(">>> 唤醒第%d次收到串口数据，但433未在%ums内到齐，判定失败\n",
                   i + 1, WAKEUP_LISTEN_MS);
            break;
        }
    }

    wakeup_gpio_set_level(1);
    if (!wake_recv_flag)
        printf(">>> WAKEUP_FAIL：%d次唤醒、每次监听%ums内均未收到数据\n",
               WAKEUP_ATTEMPTS, WAKEUP_LISTEN_MS);
    report_semi_failure();
    xEventGroupClearBits(xEventFlags, UART1_ENABLE_BIT | RF_ENABLE_BIT | ADC_ENABLE_BIT);
}
static void worker_up_task(void *pvParameters)
{
    uint32_t state = PIN_STANDBY;
    printf("工作任务启动，等待通知...\n");
    while (1)
    {
        // 等待任务通知
        if (xTaskNotifyWait(0, 0, &state, portMAX_DELAY) == pdTRUE)
        {
            if (state == PIN_ACTIVE)
            {
                printf(">>> 收到激活通知，开始工作！\n");
                sensor_wakeup_sequence();  // 执行唤醒序列（拉低3次，未收到数据则判定失败）
            }
            else
            {
                printf(">>> 收到待机通知，进入待机状态\n");
                sp49t_vbat_set_power(false);  // 兜底断开 SP49T 供电
                wakeup_gpio_set_level(1);     // 设置唤醒引脚为高电平
                xEventGroupClearBits(xEventFlags, UART1_ENABLE_BIT | RF_ENABLE_BIT | ADC_ENABLE_BIT);  // 失能 UART1 和 433接收模式
            }
        }
    }
}
//两路开关引脚读取
static uint8_t control_gpio_read_level(uint8_t gpio_num)
{
    return gpio_get_level(gpio_num);
}

// A7169 GIO1 中断服务程序 (GPIO39)
static void IRAM_ATTR gpio10_isr_handler(void* arg)
{
    state1=1;
    
    if (xRfRecvTaskHandle != NULL) 
    {
        xTaskNotifyFromISR(xRfRecvTaskHandle, 1, eSetValueWithOverwrite, NULL);
    }
}

// 初始化 A7169 GIO1 中断引脚 (GPIO39，新板子外置 R7 10K 上拉至 +3.3V_433，禁用内部下拉)
static void GPIO10_IRQ_INIT(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << A7169_GIO1_IRQ_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE  // 下降沿触发中断
    };
    gpio_config(&io_conf);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(A7169_GIO1_IRQ_PIN, gpio10_isr_handler, (void*) A7169_GIO1_IRQ_PIN);

    printf("GPIO%d 中断初始化完成 (A7169 GIO1, 下降沿触发)\n", A7169_GIO1_IRQ_PIN);
}

static void on_uart1_frame(const char *line, void *ctx)
{
    (void)ctx;
    EventBits_t bits = xEventGroupGetBits(xEventFlags);
    if (!(bits & UART1_ENABLE_BIT) || (bits & UART1_DATA_READY))
        return;

    uint16_t calc = 0;
    if (proto_crc_check(line, &calc) != 0)
    {
        printf("UART1 CRC 校验失败 (计算值 0x%04X): %s\n", calc, line);
        return;
    }

    proto_semi_t st;
    if (proto_parse_semi(line, &st) != 0)
    {
        printf("UART1 非 SEMI_TEST 或解析失败: %s\n", line);
        return;
    }

    printf("UART1 解析: MODEL=%s CHIP_ID=%s PRESS=%.1f TEMP=%.1f ACC_Z=%.2f BAT_V=%.2f\n",
           st.model, st.chip_id, st.press, st.temp, st.acc_z, st.bat_v);

    // 原始帧存入对比缓冲区，并检查本轮是否已经收到过匹配的 433 芯片 ID
    if (s_report_mutex)
        xSemaphoreTake(s_report_mutex, portMAX_DELAY);
    strncpy(uart1_chip_id, st.chip_id, sizeof(uart1_chip_id) - 1);
    uart1_chip_id[sizeof(uart1_chip_id) - 1] = '\0';
    uart1_semi = st;
    xEventGroupSetBits(xEventFlags, UART1_DATA_READY);
    wake_recv_flag = 1;   // 标记唤醒序列已收到数据
    if (rf_seen_contains(uart1_chip_id))
    {
        strncpy(rf_chip_id, uart1_chip_id, sizeof(rf_chip_id) - 1);
        rf_chip_id[sizeof(rf_chip_id) - 1] = '\0';
        xEventGroupSetBits(xEventFlags, RF_DATA_READY);
    }
    if (s_report_mutex)
        xSemaphoreGive(s_report_mutex);
    compare_and_report();
}

static void uart1_rx_reset(void)
{
    if (uart1_rx_mutex && xSemaphoreTake(uart1_rx_mutex, pdMS_TO_TICKS(50)) == pdTRUE)
    {
        uart1_rx.len = 0;
        uart1_rx.buf[0] = '\0';
        xSemaphoreGive(uart1_rx_mutex);
        return;
    }

    uart1_rx.len = 0;
    uart1_rx.buf[0] = '\0';
}

static void uart1_process_rx_bytes(const uint8_t *data, int len, const char *source)
{
    (void)source;

    if (!data || len <= 0)
        return;

    if (uart1_rx_mutex)
        xSemaphoreTake(uart1_rx_mutex, portMAX_DELAY);

    proto_rx_feed(&uart1_rx, data, len, on_uart1_frame, NULL);

    if (uart1_rx_mutex)
        xSemaphoreGive(uart1_rx_mutex);
}

static int uart1_poll_buffered_data(const char *source)
{
    uint8_t data[BUF_SIZE];
    size_t buffered = 0;
    int total = 0;

    if (uart_get_buffered_data_len(UART1_PORT, &buffered) != ESP_OK || buffered == 0)
        return 0;

    while (buffered > 0)
    {
        size_t want = buffered;
        if (want >= BUF_SIZE)
            want = BUF_SIZE - 1;

        int len = uart_read_bytes(UART1_PORT, data, want, 0);
        if (len <= 0)
            break;

        uart1_process_rx_bytes(data, len, source);
        total += len;

        if ((size_t)len >= buffered)
            break;
        buffered -= (size_t)len;
    }

    return total;
}

//传感器数据接收函数
static void uart1_discard_event_data(const uart_event_t *event, uint8_t *data, size_t data_size)
{
    if (!event || !data || data_size == 0)
        return;

    if (event->type == UART_DATA)
    {
        size_t remaining = event->size;
        while (remaining > 0)
        {
            size_t chunk = remaining;
            if (chunk > data_size)
                chunk = data_size;

            int len = uart_read_bytes(UART1_PORT, data, chunk, 0);
            if (len <= 0)
                break;

            remaining -= (size_t)len;
        }
        uart1_rx_reset();
        return;
    }

    if (event->type == UART_FIFO_OVF ||
        event->type == UART_BUFFER_FULL ||
        event->type == UART_BREAK)
    {
        wakeup_break_expected = 0;
        uart_flush_input(UART1_PORT);
        xQueueReset(uart1_queue);
        uart1_rx_reset();
    }
}

static void uart1_event_task(void *pvParameters)
{
    uart_event_t event;
    uint8_t data[BUF_SIZE];
    while (1) 
    {
        // 等待UART事件
        if (xQueueReceive(uart1_queue, &event, portMAX_DELAY)) 
        {
            // 未使能时丢弃数据，不处理
            memset(data, 0, sizeof(data));
            if (!(xEventGroupGetBits(xEventFlags) & UART1_ENABLE_BIT))
            {
                uart1_discard_event_data(&event, data, sizeof(data));
                continue;
            }
            switch (event.type) 
            {
                case UART_DATA:  // 收到数据
                    // 读取数据
                    if (event.size >= BUF_SIZE) event.size = BUF_SIZE - 1;
                    int len = uart_read_bytes(UART1_PORT, data, event.size, pdMS_TO_TICKS(100));
                    uart1_process_rx_bytes(data, len, "事件");
                    break;
                case UART_FIFO_OVF:  // FIFO溢出
                    printf("UART1 FIFO 溢出\n");
                    uart_flush_input(UART1_PORT);
                    xQueueReset(uart1_queue);
                    uart1_rx_reset();
                    break;

                case UART_BUFFER_FULL:  // 缓冲区满
                    printf("UART1 缓冲区满\n");
                    uart_flush_input(UART1_PORT);
                    xQueueReset(uart1_queue);
                    uart1_rx_reset();
                    break;

                case UART_PARITY_ERR:  // 校验错误
                    printf("UART1 校验错误\n");
                    break;

                case UART_FRAME_ERR:  // 帧错误
                    printf("UART1 帧错误\n");
                    break;

                case UART_BREAK:
                    if (wakeup_break_expected)
                    {
                        wakeup_break_expected = 0;
                    }
                    else
                    {
                        uart_flush_input(UART1_PORT);
                        xQueueReset(uart1_queue);
                        uart1_rx_reset();
                    }
                    break;

                default:
                    printf("UART1 事件类型: %d\n", event.type);
                    break;
            }
        }
    }
    vTaskDelete(NULL);
}

// 433 RF 数据接收任务 (中断方式)
static void rf_recv_task(void *pvParameters)
{
    uint8_t rf_buf[64];
    uint32_t notify_value;
    bool rf_enabled_prev = false;

    printf("433 RF 接收任务启动 (中断模式)\n");

    while (1)
    {
        bool rf_enabled = (xEventGroupGetBits(xEventFlags) & RF_ENABLE_BIT) != 0;

        if (!rf_enabled)
        {
            // 未使能：天线仍在收帧，A7169 收到帧会把 GIO1 拉低并一直锁存。
            // 若不清走，下次使能后 GIO1 无法产生下降沿，中断接收会失效，故静默排空复位。
            if (GIO1S == 0)
                A7169_RxFifoReset();

            // 丢弃 RF 关闭期间残留的中断通知，避免使能后读到陈旧数据
            xTaskNotifyWait(0, UINT32_MAX, &notify_value, 0);
            rf_enabled_prev = false;
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        // 由关到开的瞬间：先排空残留帧、复位 GIO1，保证后续真帧能触发下降沿中断
        if (!rf_enabled_prev)
        {
            A7169_RxFifoReset();
            printf(">>> RF 已使能，接收通路已复位，等待433数据中断...\n");
        }
        rf_enabled_prev = true;

        // 等待 A7169 GIO1 中断通知 (超时 100ms)；若错过下降沿且 GIO1 已锁存为低电平，仍兜底读取 FIFO
        bool notified = xTaskNotifyWait(0, 0, &notify_value, pdMS_TO_TICKS(100)) == pdTRUE;
        if (!notified && GIO1S != 0)
        {
            continue;
        }
        {
            // 收到中断通知或 GIO1 已锁存低电平，读取数据
            uint8_t len = A7169_GetData(rf_buf, RF_NORMAL_FRAME_LEN - 1);
            if (len > 0)
            {
                EventBits_t bits = xEventGroupGetBits(xEventFlags);
                if (!(bits & RF_ENABLE_BIT) || (bits & RF_DATA_READY))
                    continue;

                rf_normal_data_t rf_data;
                if (A7169_ParseNormalData(rf_buf, len, &rf_data))
                {
                    char cand_id[PROTO_CHIP_ID_MAX + 1];
                    if (proto_build_rf_chip_id(cand_id, sizeof(cand_id),
                                               rf_data.vendor_type,
                                               rf_data.sensor_type,
                                               rf_data.sensor_id) > 0)
                    {
                        bool trigger_report = false;
                        if (s_report_mutex)
                            xSemaphoreTake(s_report_mutex, portMAX_DELAY);

                        bits = xEventGroupGetBits(xEventFlags);
                        if ((bits & RF_ENABLE_BIT) && !(bits & RF_DATA_READY))
                        {
                            printf("433 normal data: ID=%s ACC=%.1fg TEMP=%dC PRESS=%.1fkPa "
                                   "vendor=0x%02X type=0x%02X status=0x%02X\n",
                                   cand_id,
                                   rf_data.acceleration_g,
                                   rf_data.temperature_c,
                                   rf_data.pressure_kpa,
                                   rf_data.vendor_type,
                                   rf_data.sensor_type,
                                   rf_data.status);

                            rf_seen_record(cand_id);
                            if (bits & UART1_DATA_READY)
                            {
                                if (proto_chip_id_equal(uart1_chip_id, cand_id))
                                {
                                    strncpy(rf_chip_id, cand_id, sizeof(rf_chip_id) - 1);
                                    rf_chip_id[sizeof(rf_chip_id) - 1] = '\0';
                                    xEventGroupSetBits(xEventFlags, RF_DATA_READY);
                                    trigger_report = true;
                                }
                                else if (rf_chip_id[0] == '\0')
                                {
                                    strncpy(rf_chip_id, cand_id, sizeof(rf_chip_id) - 1);
                                    rf_chip_id[sizeof(rf_chip_id) - 1] = '\0';
                                }
                            }
                            else
                            {
                                strncpy(rf_chip_id, cand_id, sizeof(rf_chip_id) - 1);
                                rf_chip_id[sizeof(rf_chip_id) - 1] = '\0';
                            }
                        }

                        if (s_report_mutex)
                            xSemaphoreGive(s_report_mutex);

                        if (trigger_report)
                            compare_and_report();
                    }
                }
            }
        }
    }
}
// ADC采集任务
static esp_err_t battery_adc_init(void)
{
    adc_unit_t unit = ADC_UNIT_1;
    adc_channel_t channel = ADC_CHANNEL_0;
    esp_err_t ret = adc_oneshot_io_to_channel(BATTERY_ADC_GPIO, &unit, &channel);
    if (ret != ESP_OK) {
        return ret;
    }

    if (unit != BATTERY_ADC_UNIT || channel != BATTERY_ADC_CHANNEL) {
        return ESP_ERR_INVALID_STATE;
    }

    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = BATTERY_ADC_UNIT,
        .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };

    ret = adc_oneshot_new_unit(&init_config, &battery_adc_handle);
    if (ret != ESP_OK) {
        return ret;
    }

    adc_oneshot_chan_cfg_t channel_config = {
        .atten = BATTERY_ADC_ATTEN,
        .bitwidth = BATTERY_ADC_BITWIDTH,
    };

    ret = adc_oneshot_config_channel(battery_adc_handle, BATTERY_ADC_CHANNEL, &channel_config);
    if (ret != ESP_OK) {
        adc_oneshot_del_unit(battery_adc_handle);
        battery_adc_handle = NULL;
        return ret;
    }

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = BATTERY_ADC_UNIT,
        .chan = BATTERY_ADC_CHANNEL,
        .atten = BATTERY_ADC_ATTEN,
        .bitwidth = BATTERY_ADC_BITWIDTH,
    };

    ret = adc_cali_create_scheme_curve_fitting(&cali_config, &battery_adc_cali_handle);
    if (ret == ESP_OK) {
        battery_adc_cali_enabled = true;
    }
#endif

    return ESP_OK;
}

static esp_err_t battery_adc_read(int *raw_avg, int *battery_mv)
{
    if (!battery_adc_handle || !raw_avg || !battery_mv) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 跨时间窗口采 5 组(间隔 20ms，总跨度 ~80ms)，避开 R42(100Ω) 因上电/433 发射脉冲引起的瞬态压降 */
    int window_raw[BATTERY_ADC_WINDOW_COUNT];
    for (int w = 0; w < BATTERY_ADC_WINDOW_COUNT; w++) {
        int raw_sum = 0;
        for (int i = 0; i < BATTERY_ADC_SAMPLE_COUNT; i++) {
            int raw = 0;
            esp_err_t ret = adc_oneshot_read(battery_adc_handle, BATTERY_ADC_CHANNEL, &raw);
            if (ret != ESP_OK) {
                return ret;
            }
            raw_sum += raw;
        }
        window_raw[w] = raw_sum / BATTERY_ADC_SAMPLE_COUNT;

        if (w + 1 < BATTERY_ADC_WINDOW_COUNT) {
            vTaskDelay(pdMS_TO_TICKS(BATTERY_ADC_WINDOW_GAP_MS));
            if (!(xEventGroupGetBits(xEventFlags) & ADC_ENABLE_BIT)) {
                return ESP_ERR_INVALID_STATE;
            }
        }
    }

    /* 升序排序后取次高值：可滤除多达 3 个拉载压降凹坑，同时过滤单个正向毛刺，不虚高真实欠压板 */
    for (int i = 1; i < BATTERY_ADC_WINDOW_COUNT; i++) {
        int key = window_raw[i];
        int j = i - 1;
        while (j >= 0 && window_raw[j] > key) {
            window_raw[j + 1] = window_raw[j];
            j--;
        }
        window_raw[j + 1] = key;
    }

    *raw_avg = window_raw[BATTERY_ADC_WINDOW_COUNT - 2];

    int adc_mv = 0;
    if (battery_adc_cali_enabled)
    {
        esp_err_t ret = adc_cali_raw_to_voltage(battery_adc_cali_handle, *raw_avg, &adc_mv);
        if (ret != ESP_OK) {
            return ret;
        }
    } else {
        adc_mv = (*raw_avg * BATTERY_ADC_REF_MV) / BATTERY_ADC_MAX_RAW;
    }

    *battery_mv = (adc_mv * BATTERY_DIVIDER_NUM) / BATTERY_DIVIDER_DEN;
    return ESP_OK;
}

static void adc_read_task(void *pvParameters)
{
    (void)pvParameters;

    esp_err_t ret = battery_adc_init();
    if (ret != ESP_OK) {
        printf("Battery ADC init failed: %s\n", esp_err_to_name(ret));
        vTaskDelete(NULL);
        return;
    }

    printf("Battery ADC ready: GPIO%d ADC%d_CH%d\n",
           BATTERY_ADC_GPIO, BATTERY_ADC_UNIT + 1, BATTERY_ADC_CHANNEL);

    bool adc_enabled_prev = false;
    while (1)
    {
        if (!(xEventGroupGetBits(xEventFlags) & ADC_ENABLE_BIT))
        {
            adc_enabled_prev = false;
            xEventGroupWaitBits(xEventFlags, ADC_ENABLE_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
        }

        if (!adc_enabled_prev || battery_adc_last_mv < 0)
        {
            adc_enabled_prev = true;
            /* 跳过 Q62 刚打开供电、探针压实及传感器上电启动瞬态压降期 */
            vTaskDelay(pdMS_TO_TICKS(BATTERY_ADC_SETTLE_DELAY_MS));
            if (!(xEventGroupGetBits(xEventFlags) & ADC_ENABLE_BIT))
            {
                adc_enabled_prev = false;
                continue;
            }
        }

        int raw = 0;
        int battery_mv = 0;
        ret = battery_adc_read(&raw, &battery_mv);
        if (ret == ESP_OK && (xEventGroupGetBits(xEventFlags) & ADC_ENABLE_BIT))
        {
            if (battery_adc_last_mv < 0 || battery_mv > battery_adc_last_mv)
            {
                battery_adc_last_mv = battery_mv;
            }
            printf("BAT=%d.%03dV (hold=%d.%03dV) raw=%d\n",
                   battery_mv / 1000, battery_mv % 1000,
                   battery_adc_last_mv / 1000, battery_adc_last_mv % 1000, raw);
            compare_and_report();
        }
        vTaskDelay(pdMS_TO_TICKS(BATTERY_ADC_SAMPLE_PERIOD_MS));
    }
}
void app_main(void)
{
    GPIO_INIT();
    UART0_INIT();
    UART1_INIT();

    // 创建事件标志组 存放各种状态标志位
    xEventFlags = xEventGroupCreate();
    uart1_rx_mutex = xSemaphoreCreateMutex();
    s_report_mutex = xSemaphoreCreateMutex();
    host_uart_tx_mutex = xSemaphoreCreateMutex();

    bool rf_ok = false;
    for (int attempt = 1; attempt <= 5; attempt++)
    {
        if (InitRF() == 0)
        {
            printf("433 RF 初始化成功 (第%d次)\n", attempt);
            rf_ok = true;
            break;
        }
        printf("433 RF 初始化失败 (第%d次)，重试...\n", attempt);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (!rf_ok)
    {
        printf("433 RF 初始化最终失败\n");
    }
    GPIO10_IRQ_INIT();
    xTaskCreate(rf_recv_task, "rf_recv", 4096, NULL, 9, &xRfRecvTaskHandle);
    xTaskCreate(uart1_event_task, "uart1_event", 4096, NULL, 8, NULL);
    xTaskCreate(worker_up_task, "worker_up", 4096, NULL, 6, &xWorkerTaskHandle);
    xTaskCreate(pin_detect_task, "pin_detect", 4096, NULL, 7, &xDetectTaskHandle);
    //创建ADC采集任务
    xTaskCreate(adc_read_task, "adc_read", 4096, NULL, 4, NULL);
    while (1)
    {

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
