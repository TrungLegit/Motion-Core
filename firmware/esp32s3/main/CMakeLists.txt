set(MOTION_CORE_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../packages/motion-core")
set(SCANNER_APP_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../apps/high-detail-3d-scanner")

file(GLOB_RECURSE MOTION_CORE_PROTOCOL_SRCS "${MOTION_CORE_DIR}/src/protocol/*.cpp")
file(GLOB_RECURSE MOTION_CORE_PLANNER_SRCS "${MOTION_CORE_DIR}/src/planner/*.cpp")
file(GLOB_RECURSE MOTION_CORE_HAL_SRCS "${MOTION_CORE_DIR}/src/hal/*.cpp")

set(ESP32S3_HAL_SRCS
    "${MOTION_CORE_DIR}/hal_impl/esp32s3/ESP32S3_HAL.cpp"
)

set(SCANNER_SRCS
    "${SCANNER_APP_DIR}/src/main.cpp"
    "${SCANNER_APP_DIR}/src/ScanPathGenerator.cpp"
    "${SCANNER_APP_DIR}/src/CaptureEngine.cpp"
    "${SCANNER_APP_DIR}/src/PoseExporter.cpp"
)

idf_component_register(
    SRCS
        ${MOTION_CORE_PROTOCOL_SRCS}
        ${MOTION_CORE_PLANNER_SRCS}
        ${MOTION_CORE_HAL_SRCS}
        ${ESP32S3_HAL_SRCS}
        ${SCANNER_SRCS}
    INCLUDE_DIRS
        "${SCANNER_APP_DIR}/include"
        "${MOTION_CORE_DIR}"
        "${MOTION_CORE_DIR}/include"
        "${MOTION_CORE_DIR}/hal_impl"
        "${MOTION_CORE_DIR}/hal_impl/esp32s3"
    REQUIRES
        driver
        esp_timer
)

target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu++17)
target_compile_definitions(${COMPONENT_LIB} PRIVATE SCANNER_USE_TMC_UART=1)
