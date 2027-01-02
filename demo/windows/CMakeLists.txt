cmake_minimum_required(VERSION 3.16)
project(cherryecat_windows C)

if(NOT MINGW OR NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
    message(FATAL_ERROR "Use 64-bit MinGW-w64")
endif()
set(NPCAP_SDK "$ENV{NPCAP_SDK}" CACHE PATH "Extracted Npcap SDK directory")
if(NOT NPCAP_SDK)
    include(FetchContent)
    if(POLICY CMP0135)
        cmake_policy(SET CMP0135 NEW)
    endif()
    FetchContent_Declare(npcap
        URL https://npcap.com/dist/npcap-sdk-1.15.zip
        URL_HASH SHA256=52c7b9fb4abee3ad9fe739bb545c3efe77b731c8e127122bdf328eafdae3ed4f
        TLS_VERIFY ON
    )
    FetchContent_MakeAvailable(npcap)
    set(NPCAP_SDK "${npcap_SOURCE_DIR}")
endif()

if(NOT EXISTS "${NPCAP_SDK}/Include/pcap.h" OR NOT EXISTS "${NPCAP_SDK}/Lib/x64/wpcap.lib")
    message(FATAL_ERROR "Invalid Npcap SDK at ${NPCAP_SDK}. Set NPCAP_SDK to the extracted SDK root or use -UNPCAP_SDK to clear the cached path.")
endif()

set(CONFIG_CHERRYECAT ON)
set(CONFIG_CHERRYECAT_OSAL windows)
include(../../CMakeLists.txt)
add_executable(cherryecat main.c ../slave_demo/hpm_slave_demo.c
    ${cherryec_srcs} ../../port/netdev_windows.c)
option(CONFIG_EC_WINDOWS_ASYNC_TX "Send cyclic EtherCAT frames on a dedicated thread" ON)
if(CONFIG_EC_WINDOWS_ASYNC_TX)
    target_compile_definitions(cherryecat PRIVATE CONFIG_EC_WINDOWS_ASYNC_TX)
endif()
add_executable(timer_bench timer_bench.c ../../osal/ec_osal_windows.c ../../port/netdev_windows.c)
target_compile_definitions(timer_bench PRIVATE EC_TIMER_BENCH)
foreach(target cherryecat timer_bench)
    target_include_directories(${target} PRIVATE . ../../port ${cherryec_incs})
    target_compile_definitions(${target} PRIVATE
        _WIN32_WINNT=0x0A00 WIN32_LEAN_AND_MEAN NOMINMAX)
endforeach()
target_include_directories(cherryecat PRIVATE ../slave_demo "${NPCAP_SDK}/Include")
target_link_libraries(cherryecat PRIVATE
    "${NPCAP_SDK}/Lib/x64/wpcap.lib" iphlpapi ole32 ws2_32)
