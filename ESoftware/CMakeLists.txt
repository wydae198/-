cmake_minimum_required(VERSION 3.22)


#语言标准
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

#构建类型
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

set(CMAKE_PROJECT_NAME Motor520)

# 供 clangd / IDE 索引使用
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(${CMAKE_PROJECT_NAME})

#  优化等级
#   Debug   : -Og  保留调试信息 + 基本优化（比 -O0 快 ）
#   Release : -O2  速度优先
set(CMAKE_C_FLAGS_DEBUG     "-Og -g3")
set(CMAKE_CXX_FLAGS_DEBUG   "-Og -g3")
set(CMAKE_C_FLAGS_RELEASE   "-O2 -g0")
set(CMAKE_CXX_FLAGS_RELEASE "-O2 -g0")

message("Build type: " ${CMAKE_BUILD_TYPE})

# 工程里同时存在 .c 和 .cpp，三种语言都要显式启用
enable_language(C ASM CXX)

# 源文件由下面的 GLOB 统一收集，这里不要填具体文件
add_executable(${CMAKE_PROJECT_NAME})

# CubeMX 生成的 Core/Drivers/FreeRTOS
add_subdirectory(cmake/stm32cubemx)

# ---------------- 用户代码 ----------------
# 按目录自动收集，新增 .c/.cpp 无需修改本文件（CONFIGURE_DEPENDS 会让 CMake 自动重配）
file(GLOB_RECURSE USER_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/BSP/Src/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/Instance/Src/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/Tool/Src/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/Application/Src/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/Algorithm/Src/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/SelfTest/Src/*.cpp"
)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${USER_SOURCES})

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    BSP/Inc
    Instance/Inc
    Application/Inc
    Algorithm/Inc
    Tool/Inc
    SelfTest/Inc
)

# ---------------- 固件模式 ----------------
# 改下面这一行，然后直接重新编译。构建系统检测到本文件变化会自动重新 configure，
# 只重编 app_runtime.cpp 一个 TU 再链接，实测约 0.6 秒。
#   ON  = 自检固件：上电跑一遍硬件自检 → 串口打报告 → 停机，底盘/机械臂/任务流程不执行
#   OFF = 正式固件：完整业务流程
# 这里刻意用普通变量 set()，不用 option()：option 只在缓存里没有该项时才写默认值，
# 已经 configure 过的构建目录会一直沿用旧缓存，改文件里的 ON/OFF 将毫无效果（踩过）。
set(SELFTEST OFF)

if(SELFTEST)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE APP_SELFTEST=1)
else()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE APP_SELFTEST=0)
endif()

# ---------------- 雷达模块 ----------------
# ON  = 装配 USART6 雷达口并每拍跑 RadarClient::Poll()；需先接好 PC6/PC7
# OFF = 只编译代码不启用（默认），现有上电流程不受影响
# 与 SELFTEST 一样用普通变量 set()，改完直接重新 configure。
set(RADAR_ENABLE OFF)

# 一次性扫描探针：RADAR_ENABLE=ON 时，READY 后自动发一次 SCAN_ONCE 并把
# 障碍坐标表打到上位机串口（调试用）。可以单独设 OFF 只保留链路、不自动扫描。
set(RADAR_SCAN_PROBE ON)

if(RADAR_ENABLE)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RADAR_ENABLE=1)
else()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RADAR_ENABLE=0)
endif()

if(RADAR_SCAN_PROBE)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RADAR_SCAN_PROBE=1)
else()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RADAR_SCAN_PROBE=0)
endif()

# 嵌入式 C++ 常规裁剪：异常与 RTTI 会带来大量 Flash 与运行时开销，本项目不需要
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti -fno-threadsafe-statics>
)

# 使用 C++ 编译时，GCC 会隐式链接 libstdc++ 需要的这些库，裸机环境里必须去掉
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)
list(REMOVE_ITEM CMAKE_CXX_IMPLICIT_LINK_LIBRARIES ob)

target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
)
