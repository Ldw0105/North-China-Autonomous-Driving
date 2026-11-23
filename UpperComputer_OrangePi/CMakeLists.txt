cmake_minimum_required(VERSION 3.10)

project(icar)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(INCLUDE_PATH "/usr/local/include")
set(LIB_PATH "/usr/local/lib")

find_package(Threads REQUIRED)
option(ICAR_SERIAL_ONLY "Build USB serial tools without camera/EdgeBoard AI dependencies" OFF)

add_executable(serial_probe tools/serial_probe.cpp)
target_link_libraries(serial_probe PRIVATE Threads::Threads)
add_executable(actuator_probe tools/actuator_probe.cpp)
target_link_libraries(actuator_probe PRIVATE Threads::Threads)
add_executable(drive_probe tools/drive_probe.cpp)
target_link_libraries(drive_probe PRIVATE Threads::Threads)
add_executable(encoder_probe tools/encoder_probe.cpp)
target_link_libraries(encoder_probe PRIVATE Threads::Threads)

include(CTest)
if(BUILD_TESTING)
    set(ICAR_FIRMWARE_USER "${CMAKE_CURRENT_SOURCE_DIR}/../LowerComputer_TC264/src/User")
    set(ICAR_VALIDATION "${CMAKE_CURRENT_SOURCE_DIR}/../Validation_Tools")
    add_library(icar_firmware_host SHARED "${ICAR_FIRMWARE_USER}/car_link.c" "${ICAR_FIRMWARE_USER}/car_odometry.c")
    target_include_directories(icar_firmware_host PUBLIC "${ICAR_FIRMWARE_USER}")
    target_link_libraries(icar_firmware_host PRIVATE m)
    foreach(firmware_case IN ITEMS car_link bench drive low_demand odometry)
        set(firmware_test_source "${ICAR_VALIDATION}/test_${firmware_case}.c")
        if(EXISTS "${firmware_test_source}")
            add_executable(firmware_${firmware_case}_tests "${firmware_test_source}")
            target_link_libraries(firmware_${firmware_case}_tests PRIVATE icar_firmware_host m)
            target_compile_options(firmware_${firmware_case}_tests PRIVATE -UNDEBUG)
            add_test(NAME firmware_${firmware_case} COMMAND firmware_${firmware_case}_tests)
        endif()
    endforeach()
    find_package(Python3 COMPONENTS Interpreter QUIET)
    add_executable(competition_controller_tests tests/competition_controller_tests.cpp)
    target_compile_options(competition_controller_tests PRIVATE -UNDEBUG)
    add_test(NAME competition_controller COMMAND competition_controller_tests)
    foreach(task_suite IN ITEMS competition_extensions competition_distance competition_gate runtime_config)
        add_executable(${task_suite}_tests tests/${task_suite}_tests.cpp)
        target_link_libraries(${task_suite}_tests PRIVATE Threads::Threads)
        target_compile_options(${task_suite}_tests PRIVATE -UNDEBUG)
        add_test(NAME ${task_suite} COMMAND ${task_suite}_tests)
    endforeach()
    add_executable(motion_transport_tests tests/motion_transport_tests.cpp)
    target_link_libraries(motion_transport_tests PRIVATE Threads::Threads util)
    target_compile_options(motion_transport_tests PRIVATE -UNDEBUG)
    add_test(NAME motion_transport COMMAND motion_transport_tests)
    set_tests_properties(motion_transport PROPERTIES TIMEOUT 20)
    add_executable(speed_output_transport tests/speed_output_transport.cpp)
    target_link_libraries(speed_output_transport PRIVATE Threads::Threads)
    if(Python3_Interpreter_FOUND AND EXISTS "${ICAR_VALIDATION}/test_encoder_probe.py")
        add_test(NAME encoder_probe COMMAND ${Python3_EXECUTABLE} "${ICAR_VALIDATION}/test_encoder_probe.py"
            $<TARGET_FILE:encoder_probe>)
        set_tests_properties(encoder_probe PROPERTIES TIMEOUT 15)
    endif()
    if(Python3_Interpreter_FOUND AND EXISTS "${ICAR_VALIDATION}/test_speed_output.py")
        add_test(NAME speed_output COMMAND ${Python3_EXECUTABLE} "${ICAR_VALIDATION}/test_speed_output.py"
            $<TARGET_FILE:icar_firmware_host> $<TARGET_FILE:speed_output_transport>)
        set_tests_properties(speed_output PROPERTIES TIMEOUT 30)
    endif()
    add_executable(serial_tests tests/serial_tests.cpp)
    target_link_libraries(serial_tests PRIVATE Threads::Threads util)
    add_test(NAME usb_serial COMMAND serial_tests)
    set_tests_properties(usb_serial PROPERTIES WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}" TIMEOUT 15)
endif()

if(ICAR_SERIAL_ONLY)
    return()
endif()

find_package(OpenCV REQUIRED)

option(ICAR_ENABLE_EDGEBOARD "Also build the legacy EdgeBoard AI entry point" OFF)
set(ICAR_TRACK_SOURCES
	param/param.hpp
	include/common.hpp
	include/predict_types.hpp
	include/json.hpp
	include/uart.hpp
	include/logger.hpp
	track/imgprocess/imgprocess.h
	track/imgprocess/imgprocess.cpp
	track/standard/standard.h
	track/standard/standard.cpp
	track/standard/general.h
	track/basic/ring.cpp
	track/basic/ring.h
	track/basic/cross.cpp
	track/basic/cross.h
	track/special/catering.h
	track/special/catering.cpp
	track/special/obstacle.h
	track/special/obstacle.cpp
	track/special/layby.h
	track/special/layby.cpp
	track/special/bridge.h
	track/special/bridge.cpp
	track/special/charging.h
	track/special/charging.cpp
	track/special/crosswalk.h
	track/special/crosswalk.cpp
	)


add_library(icar_track STATIC ${ICAR_TRACK_SOURCES})
target_include_directories(icar_track PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(icar_track PUBLIC ${OpenCV_LIBRARIES} Threads::Threads)
target_compile_options(icar_track PRIVATE -Wall -Wno-sign-compare -Wno-unused-variable -Wno-unused-but-set-variable)
add_executable(icar track_main.cpp)
target_link_libraries(icar PRIVATE icar_track)

option(ICAR_ENABLE_YOLO "Enable the 2026 YOLO11 ONNX competition controller" OFF)
if(ICAR_ENABLE_YOLO)
    set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime C/C++ package")
    find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
        HINTS "${ONNXRUNTIME_ROOT}/include" PATH_SUFFIXES onnxruntime onnxruntime/core/session)
    find_library(ONNXRUNTIME_LIBRARY onnxruntime HINTS "${ONNXRUNTIME_ROOT}/lib")
    if(NOT ONNXRUNTIME_INCLUDE_DIR OR NOT ONNXRUNTIME_LIBRARY)
        message(FATAL_ERROR "ICAR_ENABLE_YOLO needs ONNX Runtime headers/library; set ONNXRUNTIME_ROOT")
    endif()
    add_library(icar_yolo_runtime INTERFACE)
    target_include_directories(icar_yolo_runtime INTERFACE "${ONNXRUNTIME_INCLUDE_DIR}" ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(icar_yolo_runtime INTERFACE "${ONNXRUNTIME_LIBRARY}" ${OpenCV_LIBRARIES} Threads::Threads)
    target_compile_definitions(icar PRIVATE ICAR_ENABLE_YOLO=1)
    target_link_libraries(icar PRIVATE icar_yolo_runtime)
    add_executable(yolo_inspect tools/yolo_inspect.cpp)
    target_link_libraries(yolo_inspect PRIVATE icar_yolo_runtime)
endif()
add_executable(track_inspect tools/track_inspect.cpp)
target_link_libraries(track_inspect PRIVATE icar_track)
add_executable(entry_path_replay tools/entry_path_replay.cpp)
target_link_libraries(entry_path_replay PRIVATE icar_track)
add_executable(camera_fov_probe tools/camera_fov_probe.cpp)
target_link_libraries(camera_fov_probe PRIVATE icar_track)

if(BUILD_TESTING)
    add_executable(vision_tuning_tests tests/vision_tuning_tests.cpp)
    target_link_libraries(vision_tuning_tests PRIVATE icar_track)
    target_compile_options(vision_tuning_tests PRIVATE -UNDEBUG)
    foreach(vision_mode IN ITEMS config crop vision clearance ordinary_clearance)
        add_test(NAME vision_tuning_${vision_mode} COMMAND vision_tuning_tests ${vision_mode})
    endforeach()
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_Interpreter_FOUND)
        add_test(NAME runtime_cli COMMAND ${Python3_EXECUTABLE} "${CMAKE_SOURCE_DIR}/tests/runtime_cli_tests.py"
            $<TARGET_FILE:icar> "${CMAKE_SOURCE_DIR}/param/config_track.json")
        set_tests_properties(runtime_cli PROPERTIES TIMEOUT 30)
        add_test(NAME live_preview_cli COMMAND ${Python3_EXECUTABLE} "${CMAKE_SOURCE_DIR}/tests/live_preview_cli_tests.py"
            $<TARGET_FILE:icar> "${CMAKE_SOURCE_DIR}/param/config_track.json")
        set_tests_properties(live_preview_cli PROPERTIES TIMEOUT 30)
    endif()
    add_executable(camera_recording_tests tests/camera_recording_tests.cpp)
    target_link_libraries(camera_recording_tests PRIVATE icar_track)
    target_compile_options(camera_recording_tests PRIVATE -UNDEBUG)
    add_test(NAME camera_recording COMMAND camera_recording_tests)
    add_executable(live_preview_tests tests/live_preview_tests.cpp)
    target_link_libraries(live_preview_tests PRIVATE icar_track)
    target_compile_options(live_preview_tests PRIVATE -UNDEBUG)
    add_test(NAME live_preview COMMAND live_preview_tests)
    set_tests_properties(live_preview PROPERTIES TIMEOUT 20)
    add_executable(entry_path_tests tests/entry_path_tests.cpp)
    target_link_libraries(entry_path_tests PRIVATE icar_track)
    target_compile_options(entry_path_tests PRIVATE -UNDEBUG)
    add_test(NAME parking_entry_path COMMAND entry_path_tests)
    add_executable(yolo_geometry_tests tests/yolo_geometry_tests.cpp)
    target_link_libraries(yolo_geometry_tests PRIVATE icar_track)
    target_compile_options(yolo_geometry_tests PRIVATE -UNDEBUG)
    add_test(NAME yolo_geometry COMMAND yolo_geometry_tests)
    add_executable(track_tests tests/track_tests.cpp)
    add_executable(track_transport tests/track_transport.cpp)
    target_link_libraries(track_transport PRIVATE Threads::Threads)
    target_link_libraries(track_tests PRIVATE icar_track)
    target_compile_options(track_tests PRIVATE -UNDEBUG)
    add_test(NAME track_safety COMMAND track_tests)
    set_tests_properties(track_safety PROPERTIES WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}" TIMEOUT 20)
endif()

if(ICAR_ENABLE_EDGEBOARD)
    find_package(PkgConfig REQUIRED)
    pkg_search_module(PPNC REQUIRED IMPORTED_TARGET ppnc)
    pkg_search_module(ONNX REQUIRED IMPORTED_TARGET onnx)
    add_executable(icar_edgeboard main.cpp capture/capture.cpp thread/thread.cpp)
    target_link_libraries(icar_edgeboard PRIVATE icar_track PkgConfig::PPNC PkgConfig::ONNX)
endif()

