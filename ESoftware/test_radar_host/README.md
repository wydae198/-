# 雷达主机单测

不需要雷达实物，在 PC 上验证协议字节、链路状态机与障碍坐标解析。按工程
`SelfTest/` 的结构组织：用例表驱动、`Report_Check` 记断言、分组打印成绩。

## 运行

在 `ESoftware` 目录执行：

```bash
bash test_radar_host/run_tests.sh
```

脚本只依赖 `g++`（C++17）。Windows 可用 MSYS2 / MinGW 的 g++，Linux / macOS
用系统自带的即可；换编译器时设置环境变量 `CXX`。

手动编译：

```bash
g++ -std=c++17 -IAlgorithm/Inc -IApplication/Inc \
    test_radar_host/main.cpp test_radar_host/test_protocol.cpp \
    test_radar_host/test_client.cpp test_radar_host/test_scan_coordinates.cpp \
    test_radar_host/test_radar_range.cpp test_radar_host/radar_test_report.cpp \
    Algorithm/Src/link_protocol.cpp Algorithm/Src/radar_range.cpp \
    Application/Src/radar_client.cpp Application/Src/radar_events.cpp \
    Application/Src/radar_scan_probe.cpp -o /tmp/test_radar_host
/tmp/test_radar_host
```

## 文件

| 文件 | 职责 |
| :--- | :--- |
| `main.cpp` | 用例表与入口，仿 `SelfTest/Src/self_test.cpp` |
| `radar_test_report.hpp/cpp` | 报告器，输出格式对齐 `SelfTest/Inc/test_report.hpp` |
| `radar_test_fixture.hpp` | 共用假端口、事件收集器、帧构造工具 |
| `test_protocol.cpp` | 固定向量、CRC/COBS、流式解码恢复 |
| `test_client.cpp` | 握手状态机、事件快照新鲜度 |
| `test_scan_coordinates.cpp` | 完整扫描坐标、序号/数量不一致、位姿编码 |
| `test_radar_range.cpp` | 距离换算、方位角、范围判定、测距整表输出 |

## 期望输出

```
RADARTEST begin
---- protocol
protocol PASS
---- client
client PASS
---- scan
  OBSTACLES sequence=4660 count=3 frames=14 locked=1 overflow=0
    0: x=120 y=360 grid=7 hits=14 confidence=90 points=25
    1: x=-80 y=1500 grid=12 hits=10 confidence=75 points=18
    2: x=2350 y=2380 grid=255 hits=8 confidence=60 points=12
scan PASS
---- range
OBSTACLES sequence=4660 count=3 frames=14 locked=1 overflow=0
  RANGE 100..3000 mm  scan=1/1
  0: x=120 y=360 dist=379mm bearing=+18deg in=1 grid=7 hits=14 conf=90 pts=25
  1: x=-80 y=1500 dist=1502mm bearing=-3deg in=1 grid=12 hits=10 conf=75 pts=18
  2: x=2350 y=2380 dist=3345mm bearing=+45deg in=0 grid=outside hits=8 conf=60 pts=12
  SUMMARY in_range=2 nearest=379mm
range PASS
RADARTEST pass=4 fail=0 checks=101
```

退出码 0 表示全过；有失败时打印 `FAIL:` 行并返回 1。

## 说明

- 单测只链接 `Algorithm/` 与 `Application/`，不碰 HAL / BSP，因此与目标板无关。
- `radar_events.cpp` 提供 `RadarEventSink` 实现，链接时不能漏。
- 本目录的 `.exe` 是本地编译产物，已在 `.gitignore` 中排除。
