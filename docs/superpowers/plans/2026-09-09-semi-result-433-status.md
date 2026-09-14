# SEMI_RESULT 433 Status Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add the half-product `433_OK` status field to UART0 `SEMI_RESULT` reports and update their CRC16 regression coverage.

**Architecture:** Extend the existing `proto_build_semi_result()` formatter with a `uint8_t rf_ok` argument, append its normalized status after `BAT_V`, and preserve the existing CRC16 calculation. The current UART1-plus-parsed-RF completion path reports `433_OK=0`, because it is reached only after successful 433 reception and parsing.

**Tech Stack:** ESP-IDF C, existing `CRC16()` helper, Python source-level regression tests.

## Global Constraints

- The reported frame is `$TPMS_S01,SEMI_RESULT,<RESULT>,<CHIP_ID>,<PRESS>,<TEMP>,<ACC_Z>,<BAT_V>,<433_OK>,<CRC16>#\r\n`.
- `RESULT` and `433_OK` are normalized to `0` or `1`.
- `433_OK=0` means 433 function normal; `433_OK=1` means abnormal.
- Preserve half-product behavior and do not add a `FINAL_TEST` flow or a 433 timeout state machine.
- CRC16 values for `(RESULT, 433_OK)` pairs `(0,0)`, `(0,1)`, `(1,0)`, `(1,1)` are `B159`, `A0D0`, `0B06`, and `1A8F`.

---

### Task 1: Extend the Protocol Formatter and UART0 Normal Path

**Files:**
- Modify: `main/protocol/protocol.h:10-12,48-52`
- Modify: `main/protocol/protocol.c:138-160`
- Modify: `main/test.c:184-204`
- Test: `tests/test_uart0_semi_result_report.py`

**Interfaces:**
- Consumes: `proto_semi_t` parsed from the UART1 `SEMI_TEST` frame.
- Produces: `int proto_build_semi_result(char *out, size_t out_size, uint8_t result, uint8_t rf_ok, const proto_semi_t *semi)`.
- UART0 calls the formatter with `rf_ok=0` after an RF frame has been parsed.

- [ ] **Step 1: Write the failing regression assertions**

```python
success_payload = b"TPMS_S01,SEMI_RESULT,0,A1B2C3D4E5F6,101.3,24.5,0.98,3.25,0"
assert _crc16_kermit(success_payload) == 0xB159
assert '"TPMS_S01,SEMI_RESULT,%u,%s,%.1f,%.1f,%.2f,%.2f,%u"' in source
assert "proto_build_semi_result(frame, sizeof(frame), result, 0, &semi)" in test_c
```

- [ ] **Step 2: Run the focused test and verify it fails**

Run: `python tests/test_uart0_semi_result_report.py`

Expected: an assertion failure because the implementation does not contain the `433_OK` field or the new call signature.

- [ ] **Step 3: Implement the minimal formatter and call-site change**

```c
int proto_build_semi_result(char *out, size_t out_size, uint8_t result,
                            uint8_t rf_ok, const proto_semi_t *semi);

body_len = snprintf(body, sizeof(body),
                    "TPMS_S01,SEMI_RESULT,%u,%s,%.1f,%.1f,%.2f,%.2f,%u",
                    result ? 1u : 0u, semi->chip_id, semi->press, semi->temp,
                    semi->acc_z, semi->bat_v, rf_ok ? 1u : 0u);

proto_build_semi_result(frame, sizeof(frame), result, 0, &semi);
```

Update the nearby comments to describe the `433_OK` field and normal/abnormal values.

- [ ] **Step 4: Run the focused test and verify it passes**

Run: `python tests/test_uart0_semi_result_report.py`

Expected: exit code `0`.

- [ ] **Step 5: Commit**

```bash
git add main/protocol/protocol.h main/protocol/protocol.c main/test.c tests/test_uart0_semi_result_report.py
git commit -m "feat: add 433 status to semi result"
```

### Task 2: Update the Published Protocol Specification

**Files:**
- Modify: `生产测试工装通用通信协议规范.md:53,83-91,136-137`
- Test: `tests/test_uart0_semi_result_report.py`

**Interfaces:**
- Consumes: the UART0 frame produced in Task 1.
- Produces: protocol examples and field descriptions identical to the code format.

- [ ] **Step 1: Write the failing documentation assertions**

```python
specification = SPECIFICATION.read_text(encoding="utf-8")
assert "<BAT_V>,<433_OK>,<CRC16>" in specification
assert "3.25,0,B159" in specification
assert "3.25,1,A0D0" in specification
assert "3.25,0,0B06" in specification
assert "3.25,1,1A8F" in specification
```

- [ ] **Step 2: Run the focused test and verify it fails**

Run: `python tests/test_uart0_semi_result_report.py`

Expected: an assertion failure because the published specification lacks `433_OK` and its four CRC examples.

- [ ] **Step 3: Update the protocol table and detailed frame layout**

Add `433_OK` after `BAT_V`; define `0` as normal and `1` as abnormal; replace the prior two `SEMI_RESULT` examples with all four specified `RESULT`/`433_OK` examples. Add a V1.3 change-record entry dated `2026-09-09`.

- [ ] **Step 4: Run all regression scripts and verify they pass**

Run: `python tests/test_uart0_semi_result_report.py`

Run: `python tests/test_adc_lifecycle.py`

Expected: both commands exit with code `0`.

- [ ] **Step 5: Commit**

```bash
git add 生产测试工装通用通信协议规范.md tests/test_uart0_semi_result_report.py
git commit -m "docs: define semi result 433 status"
```
