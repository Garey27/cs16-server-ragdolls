cmake_minimum_required(VERSION 3.24)
project(cs16_server_ragdolls LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(UNIX AND NOT APPLE)
    # Prevent CMake from implicitly linking dynamic libgcc_s alongside -static-libgcc
    list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES gcc_s gcc_s_asneeded)
    list(REMOVE_ITEM CMAKE_CXX_IMPLICIT_LINK_LIBRARIES gcc_s gcc_s_asneeded)
endif()

if(MSVC)
    cmake_policy(SET CMP0091 NEW)
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")
endif()

include(FetchContent)

# Bullet 3.25 uses cmake_minimum_required(VERSION 2.4.3), which CMake 4.x requires >= 3.5 policy for
set(CMAKE_POLICY_VERSION_MINIMUM 3.5 CACHE STRING "" FORCE)

# Fetch minimal Bullet3 (LinearMath, BulletCollision, BulletDynamics only)
set(BUILD_BULLET2_DEMOS OFF CACHE BOOL "" FORCE)
set(BUILD_CPU_DEMOS OFF CACHE BOOL "" FORCE)
set(BUILD_OPENGL3_DEMOS OFF CACHE BOOL "" FORCE)
set(BUILD_EXTRAS OFF CACHE BOOL "" FORCE)
set(BUILD_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(BUILD_CLSOCKET OFF CACHE BOOL "" FORCE)
set(BUILD_ENET OFF CACHE BOOL "" FORCE)
set(BUILD_PYBULLET OFF CACHE BOOL "" FORCE)
set(INSTALL_LIBS OFF CACHE BOOL "" FORCE)
set(USE_MSVC_RUNTIME_LIBRARY_DLL ON CACHE BOOL "" FORCE)
set(USE_DOUBLE_PRECISION OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    bullet3
    GIT_REPOSITORY https://github.com/bulletphysics/bullet3.git
    GIT_TAG 3.25
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(bullet3)

# =============================================================================
# ragdoll_core (independent C++20 static library)
# =============================================================================
add_library(ragdoll_core STATIC
    ragdoll_core/src/math_utils.cpp
    ragdoll_core/src/mdl_slicer.cpp
    ragdoll_core/src/bsp_extractor.cpp
    ragdoll_core/src/bullet_backend.cpp
    ragdoll_core/src/delirium_backend.cpp
    ragdoll_core/src/ragdoll_manager.cpp
)

target_include_directories(ragdoll_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/ragdoll_core/include
    ${bullet3_SOURCE_DIR}/src
)

target_link_libraries(ragdoll_core PUBLIC
    BulletDynamics
    BulletCollision
    LinearMath
)

if(WIN32)
    target_compile_definitions(ragdoll_core PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS)
elseif(UNIX)
    find_package(Threads REQUIRED)
    target_link_libraries(ragdoll_core PUBLIC Threads::Threads ${CMAKE_DL_LIBS})
endif()

if(MSVC)
    target_compile_options(ragdoll_core PRIVATE /W3 /EHsc)
endif()

# =============================================================================
# tools/mdl_slicer_cli (standalone .mdl slicer & verifier CLI)
# =============================================================================
add_executable(mdl_slicer_cli
    tools/mdl_slicer_cli.cpp
)
target_link_libraries(mdl_slicer_cli PRIVATE ragdoll_core)
if(WIN32)
    target_compile_definitions(mdl_slicer_cli PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS)
elseif(UNIX AND NOT APPLE)
    target_link_options(mdl_slicer_cli PRIVATE -static-libstdc++ -static-libgcc)
endif()

# =============================================================================
# tests/ragdoll_tests (automated verification suite)
# =============================================================================
add_executable(ragdoll_tests
    tests/ragdoll_tests.cpp
)
target_link_libraries(ragdoll_tests PRIVATE ragdoll_core)
if(WIN32)
    target_compile_definitions(ragdoll_tests PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS)
elseif(UNIX AND NOT APPLE)
    target_link_options(ragdoll_tests PRIVATE -static-libstdc++ -static-libgcc)
endif()

# =============================================================================
# rehlds_module/cs16_ragdolls_mm (32-bit Metamod + ReHLDS + ReGameDLL_CS DLL/SO)
# =============================================================================
set(CS16_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/rehlds_module/sdk" CACHE PATH "Path to cssdk + metamod include root")

if(CMAKE_SIZEOF_VOID_P EQUAL 4)
    set(MM_SOURCES
        rehlds_module/src/meta_api.cpp
        rehlds_module/src/ragdoll_plugin.cpp
    )
    if(WIN32)
        list(APPEND MM_SOURCES rehlds_module/src/ragdoll_mm.def)
    endif()

    add_library(cs16_ragdolls_mm SHARED ${MM_SOURCES})

    target_include_directories(cs16_ragdolls_mm PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/rehlds_module/src
        ${CS16_SDK_ROOT}
        ${CS16_SDK_ROOT}/cssdk
        ${CS16_SDK_ROOT}/cssdk/common
        ${CS16_SDK_ROOT}/cssdk/dlls
        ${CS16_SDK_ROOT}/cssdk/engine
        ${CS16_SDK_ROOT}/cssdk/game_shared
        ${CS16_SDK_ROOT}/cssdk/pm_shared
        ${CS16_SDK_ROOT}/cssdk/public
        ${CS16_SDK_ROOT}/metamod
    )

    target_link_libraries(cs16_ragdolls_mm PRIVATE ragdoll_core)

    if(WIN32)
        target_compile_definitions(cs16_ragdolls_mm PRIVATE
            NOMINMAX
            WIN32_LEAN_AND_MEAN
            _CRT_SECURE_NO_WARNINGS
            WIN32
            _WINDOWS
            CLIENT_WEAPONS
        )
        if(MSVC)
            target_compile_options(cs16_ragdolls_mm PRIVATE /W3 /EHsc /permissive)
        endif()
    elseif(UNIX)
        set_target_properties(cs16_ragdolls_mm PROPERTIES
            PREFIX ""
            OUTPUT_NAME "cs16_ragdolls_mm_i386"
        )
        target_compile_definitions(cs16_ragdolls_mm PRIVATE
            LINUX
            POSIX
            _LINUX
            CLIENT_WEAPONS
            _vsnprintf=vsnprintf
        )
        target_compile_options(cs16_ragdolls_mm PRIVATE -fPIC -fvisibility=hidden -fpermissive -Wno-write-strings)
        if(NOT APPLE)
            target_link_options(cs16_ragdolls_mm PRIVATE -static-libstdc++ -static-libgcc -Wl,--exclude-libs,ALL)
        endif()
    endif()
endif()
