cmake_minimum_required(VERSION 3.5)
project(visionplugin LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_AUTOMOC ON)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
add_library(visionplugin STATIC
    src/visionplugin/visioncore.cpp
    src/visionplugin/visionoverlay.cpp
    src/visionplugin/visionwidget.cpp
)
target_include_directories(visionplugin PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(visionplugin PUBLIC Qt5::Widgets)
