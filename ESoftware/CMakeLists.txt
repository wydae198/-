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
)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${USER_SOURCES})

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    BSP/Inc
    Instance/Inc
    Application/Inc
    Algorithm/Inc
    Tool/Inc
)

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
