# UART Communication Protocol

10-byte fixed-length frames over UART3 at 115200 baud (DMA-buffered receive on STM32F4).

## Frame Layout

```
Byte  0    1    2    3    4    5    6    7    8    9
     [S] [type][cmd][dir][arg0][arg1][arg2][mod1][mod2][E]
```

| Index | Field | Values |
|-------|-------|--------|
| 0 | Start byte | `S` (0x53) |
| 1 | Frame type | `C` = command, `R` = request |
| 2 | Subsystem | `M` = motor, `s` = sensor |
| 3 | Direction / ID | See tables below |
| 4–6 | Argument | ASCII decimal `000`–`999` |
| 7 | Modifier 1 | `V` = linear arc, `X` = none |
| 8 | Modifier 2 | `W` = crawl speed, `X` = none |
| 9 | End byte | `E` (0x45) |

## Motor Commands (`type=C, cmd=M`)

| Direction byte | Command | Arg meaning |
|---|---|---|
| `F` | Forward | Distance (cm) |
| `B` | Backward | Distance (cm) |
| `L` | Left turn | Angle (degrees) |
| `R` | Right turn | Angle (degrees) |
| `H` | Halt | — |
| `c` | Calibrate gyro | — |
| `p` | Park (approach box) | — |

**Modifier `V` in byte 7:** turn becomes arc (radius embedded in firmware based on direction).

**Modifier `W` in byte 8:** crawl speed (used for precise final alignment).

### Examples

```python
# Forward 90 cm (normal speed)
b'SCMF090XXE'   # bytes: [83,67,77,70,48,57,48,88,88,69]

# Left arc turn 30°
b'SCML030VXE'

# Emergency halt
b'SCMH000XXE'

# Calibrate gyro
b'SCMc000XXE'
```

## Sensor Requests (`type=R, cmd=s`)

| ID byte | Sensor | Response format |
|---|---|---|
| `z` | Gyro yaw (degrees) | `"-123.45\r\n"` |
| `u` | Ultrasonic distance (cm) | `"34.20\r\n"` |
| `?` | Motor busy flag | `"0\r\n"` or `"1\r\n"` |

### Example

```python
# Request yaw
b'SRsz000XXE'
# STM32 responds: b'-47.23\r\n'
```

## ACK / NACK

- Valid frame: STM32 transmits `ACK\r\n`
- Invalid frame / unknown command: `NACK\r\n` + UART resync flush

## Frame Guard & Resync

The parser validates `buffer[0] == 'S'` and `buffer[9] == 'E'`.
On mismatch, it calls `UART_Resync()` to flush the DMA receive buffer,
ensuring one corrupted frame cannot desynchronise the entire stream.

## Python Frame Builder

```python
def build_cmd_frame(direction, arg=0, mod1=ord('X'), mod2=ord('X')):
    arg_b = f"{arg:03d}".encode("ascii")
    return bytes([
        ord('S'), ord('C'), ord('M'), direction,
        arg_b[0], arg_b[1], arg_b[2],
        mod1, mod2, ord('E')
    ])
```
