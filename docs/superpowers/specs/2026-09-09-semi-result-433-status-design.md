# SEMI_RESULT 433 Status Design

## Scope

Extend the existing semi-finished-product UART0 result report with the
`433_OK` field. This project has no finished-product test flow, so it does not
add `FINAL_TEST` parsing or reporting.

## Frame

```text
$TPMS_S01,SEMI_RESULT,<RESULT>,<CHIP_ID>,<PRESS>,<TEMP>,<ACC_Z>,<BAT_V>,<433_OK>,<CRC16>#\r\n
```

- `RESULT`: `0` for a matching UART1/RF CHIP_ID, otherwise `1`.
- `433_OK`: `0` when the 433 function is normal; `1` when abnormal.
- `PRESS` and `TEMP` use one decimal place; `ACC_Z` and `BAT_V` use two.
- CRC16 covers the ASCII payload after `$` through the comma before `CRC16`,
  using the project's existing `CRC16()` implementation.

## Runtime Behavior

`compare_and_report()` continues to wait for parsed UART1 data and a parsed
433 RF frame. A successful parsed RF frame proves the existing 433 reception
path is normal, so the current half-product call site passes `433_OK=0`.
The frame builder accepts either value so that a future 433 fault path can
report `433_OK=1`, but this change does not create a timeout or fault state
machine.

## Verification

The regression test covers all `RESULT` and `433_OK` combinations with these
expected CRC values:

| RESULT | 433_OK | CRC16 |
| --- | --- | --- |
| 0 | 0 | B159 |
| 0 | 1 | A0D0 |
| 1 | 0 | 0B06 |
| 1 | 1 | 1A8F |

The test also verifies that the UART0 integration sends `433_OK=0` through
the existing normal RF completion path.
