cmake_minimum_required(VERSION 3.20)
project(MotionCoreRecording LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Linux 离屏构建只需 Qt Widgets 的头文件、链接库及 moc，不需显示服务器。
find_package(PkgConfig REQUIRED)
pkg_check_modules(QT REQUIRED IMPORTED_TARGET Qt6Widgets)
pkg_get_variable(QT_LIBEXECDIR Qt6Core libexecdir)
find_program(QT_MOC NAMES moc HINTS "${QT_LIBEXECDIR}" NO_DEFAULT_PATH REQUIRED)
get_filename_component(ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
add_subdirectory("${ROOT}" motioncore-build EXCLUDE_FROM_ALL)
set(GUI_SOURCES "")
foreach(name mainwindow simulation_worker telemetry_view trajectory_view)
    set(moc_file "${CMAKE_CURRENT_BINARY_DIR}/moc_${name}.cpp")
    add_custom_command(OUTPUT "${moc_file}"
        COMMAND "${QT_MOC}" "-I${ROOT}/程序源码/接口头文件" "-I${ROOT}/程序源码/上位机" ${QT_CFLAGS}
                "${ROOT}/程序源码/上位机/${name}.hpp" -o "${moc_file}"
        DEPENDS "${ROOT}/程序源码/上位机/${name}.hpp" VERBATIM)
    list(APPEND GUI_SOURCES "${ROOT}/程序源码/上位机/${name}.cpp" "${moc_file}")
endforeach()
add_executable(motioncore_native_recording 录制原生窗口.cpp ${GUI_SOURCES})
target_include_directories(motioncore_native_recording PRIVATE "${ROOT}/程序源码/上位机")
target_link_libraries(motioncore_native_recording PRIVATE motioncore PkgConfig::QT)
