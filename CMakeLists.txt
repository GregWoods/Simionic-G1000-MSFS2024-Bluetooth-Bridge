cmake_minimum_required(VERSION 3.21)

project(msfs_ble_g1000 LANGUAGES CXX)

if (CMAKE_SIZEOF_VOID_P EQUAL 4)
    message(FATAL_ERROR "x86 build not supported. Reconfigure with x64 toolchain.")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Enable IPO/LTO for Release when available
if (CMAKE_BUILD_TYPE STREQUAL "Release")
    include(CheckIPOSupported)
    check_ipo_supported(RESULT ipo_supported OUTPUT ipo_msg)
    if (ipo_supported)
        message(STATUS "IPO/LTO enabled")
        set(CMAKE_INTERPROCEDURAL_OPTIMIZATION ON)
    endif()
endif()

# Dependencies
add_subdirectory(libs/simpleble/simpleble EXCLUDE_FROM_ALL)
add_subdirectory(cmake/FSUIPC_WAPI_wrapper EXCLUDE_FROM_ALL)

function(apply_common_settings target)
    if (MSVC AND CMAKE_BUILD_TYPE STREQUAL "Release")
        target_compile_options(${target} PRIVATE /O2 /GL)
        target_link_options(${target} PRIVATE /LTCG)
    endif()
    if (MSVC)
        target_compile_definitions(${target} PRIVATE UNICODE _UNICODE)
    endif()
endfunction()

set(SRC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/src")
set(SHB1000_MSFS2024_BLE_BRIDGE_SRC "apps/SHB1000_MSFS2024_BLE_Bridge_main.cpp")
set(BLE_COMMON_SRC "${SRC_DIR}/ble_session.cpp")

include(FetchContent)

FetchContent_Declare(
  nlohmann_json
  URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
)

set(JSON_Install OFF CACHE INTERNAL "")
FetchContent_MakeAvailable(nlohmann_json)

# main target
add_executable(SHB1000_MSFS2024_BLE_Bridge
    "${SHB1000_MSFS2024_BLE_BRIDGE_SRC}"
    "${BLE_COMMON_SRC}"
)

# Damit dein Hauptprogramm die Bibliothek findet:
target_link_libraries(SHB1000_MSFS2024_BLE_Bridge PRIVATE nlohmann_json::nlohmann_json)

target_include_directories(SHB1000_MSFS2024_BLE_Bridge PRIVATE ${SRC_DIR})
target_link_libraries(SHB1000_MSFS2024_BLE_Bridge PRIVATE
    simpleble::simpleble
    FSUIPC_WAPI::FSUIPC_WAPI
)
apply_common_settings(SHB1000_MSFS2024_BLE_Bridge)
install(TARGETS SHB1000_MSFS2024_BLE_Bridge RUNTIME DESTINATION .)

add_custom_command(TARGET SHB1000_MSFS2024_BLE_Bridge POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
    "${CMAKE_CURRENT_SOURCE_DIR}/SHB1000.config"
    "$<TARGET_FILE_DIR:SHB1000_MSFS2024_BLE_Bridge>/SHB1000.config"
    COMMENT "Kopiere SHB1000.config in das Build-Verzeichnis..."
)
# Kopiere die Config-Dateien in den Build-Ordner
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/SHB1000_known_devices.config"
    "${CMAKE_CURRENT_BINARY_DIR}/SHB1000_known_devices.config"
    COPYONLY
)

file(GLOB MAP_FILES "${CMAKE_CURRENT_SOURCE_DIR}/*.map")
foreach(MAP_FILE ${MAP_FILES})
    get_filename_component(FILE_NAME "${MAP_FILE}" NAME)
    configure_file(
        "${MAP_FILE}"
        "${CMAKE_CURRENT_BINARY_DIR}/${FILE_NAME}"
        COPYONLY
    )
endforeach()

configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/readme.md"
    "${CMAKE_CURRENT_BINARY_DIR}/readme.md"
    COPYONLY
)

install(FILES "SHB1000_known_devices.config" "SHB1000.config" "readme.md" ${MAP_FILES} DESTINATION .)


# ble_scanner target (utility to discover nearby BLE devices and their UUIDs)
add_executable(ble_scanner
    "apps/ble_scanner_main.cpp"
    "${BLE_COMMON_SRC}"
)
target_include_directories(ble_scanner PRIVATE ${SRC_DIR})
target_link_libraries(ble_scanner PRIVATE
    simpleble::simpleble
)
apply_common_settings(ble_scanner)
install(TARGETS ble_scanner RUNTIME DESTINATION .)


# hdg_tuner target (measures the MSFS heading bug to tune knob acceleration)
add_executable(hdg_tuner "apps/hdg_tuner_main.cpp")
target_link_libraries(hdg_tuner PRIVATE FSUIPC_WAPI::FSUIPC_WAPI Ws2_32) # static SimConnect needs Winsock
apply_common_settings(hdg_tuner)
install(TARGETS hdg_tuner RUNTIME DESTINATION .)


# msfs_ble_bridge target (original bridge, configured via default.bleconfig)
add_executable(msfs_ble_bridge
    "apps/msfs_ble_bridge_main.cpp"
    "${BLE_COMMON_SRC}"
)
target_include_directories(msfs_ble_bridge PRIVATE ${SRC_DIR})
target_link_libraries(msfs_ble_bridge PRIVATE
    simpleble::simpleble
    FSUIPC_WAPI::FSUIPC_WAPI
)
apply_common_settings(msfs_ble_bridge)
install(TARGETS msfs_ble_bridge RUNTIME DESTINATION .)