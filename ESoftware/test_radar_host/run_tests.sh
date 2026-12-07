#!/usr/bin/env bash
# 雷达主机单测一键构建与运行。
# 用法：在 ESoftware 目录执行 bash test_radar_host/run_tests.sh
# 换编译器：CXX=clang++ bash test_radar_host/run_tests.sh
set -euo pipefail

cd "$(dirname "$0")/.."

CXX="${CXX:-g++}"
OUT="${TMPDIR:-/tmp}/test_radar_host.exe"

"$CXX" -std=c++17 -Wall -Wextra \
    -IAlgorithm/Inc -IApplication/Inc \
    test_radar_host/main.cpp \
    test_radar_host/test_protocol.cpp \
    test_radar_host/test_client.cpp \
    test_radar_host/test_scan_coordinates.cpp \
    test_radar_host/test_radar_range.cpp \
    test_radar_host/radar_test_report.cpp \
    Algorithm/Src/link_protocol.cpp \
    Algorithm/Src/radar_range.cpp \
    Application/Src/radar_client.cpp \
    Application/Src/radar_events.cpp \
    Application/Src/radar_scan_probe.cpp \
    -o "$OUT"

"$OUT"
