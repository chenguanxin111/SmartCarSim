cmake_minimum_required(VERSION 3.20)
project(SmartCarSim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(WIN32 AND NOT DEFINED OpenCV_DIR AND NOT DEFINED ENV{OpenCV_DIR})
    set(OpenCV_DIR "Your_OpenCV_Path" CACHE PATH "OpenCV build directory")
endif()

find_package(OpenCV REQUIRED)
if(UNIX)
    find_package(Threads REQUIRED)
endif()

# ---------------------------------------------------------------------------
# 1. SmartCarSimServer: 3D Simulator, Physics, Evaluator, Exam UI & TCP Server
# ---------------------------------------------------------------------------
add_executable(SmartCarSimServer
    src/server_main.cpp
    src/sim/SimConfig.cpp
    src/sim/VehicleModel.cpp
    src/sim/TrackGenerator.cpp
    src/sim/ArenaScene3D.cpp
    src/sim/CarMesh3D.cpp
    src/sim/CameraRenderer.cpp
    src/eval/Evaluator.cpp
    src/ui/Renderer3D.cpp
    src/ui/OpenCvVisualizer.cpp
    src/net/TcpTransport.cpp
    src/util/Sha256.cpp
)

target_include_directories(SmartCarSimServer PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(SmartCarSimServer PRIVATE
    ${OpenCV_LIBS}
)

set(ALL_SIM_TARGETS SmartCarSimServer)

# ---------------------------------------------------------------------------
# 2. UserController_map1/2/3: Standalone C++ Clients (auto-collect each map dir)
# ---------------------------------------------------------------------------
foreach(map_name map1 map2 map3)
    set(tgt "UserController_${map_name}")
    file(GLOB_RECURSE USER_CPP_SOURCES_${map_name} CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/user_code/cpp/${map_name}/*.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/user_code/cpp/${map_name}/*.cc"
        "${CMAKE_CURRENT_SOURCE_DIR}/user_code/cpp/${map_name}/*.c"
    )

    add_executable(${tgt}
        src/client_main.cpp
        src/sim/SimConfig.cpp
        src/net/TcpTransport.cpp
        ${USER_CPP_SOURCES_${map_name}}
    )

    target_include_directories(${tgt} PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/user_code/cpp/${map_name}"
        ${OpenCV_INCLUDE_DIRS}
    )

    target_link_libraries(${tgt} PRIVATE
        ${OpenCV_LIBS}
    )

    list(APPEND ALL_SIM_TARGETS ${tgt})
endforeach()

foreach(tgt ${ALL_SIM_TARGETS})
    if(WIN32)
        target_compile_definitions(${tgt} PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
        target_link_libraries(${tgt} PRIVATE ws2_32)
    endif()
    if(UNIX)
        target_link_libraries(${tgt} PRIVATE Threads::Threads)
    endif()
    if(MSVC)
        target_compile_options(${tgt} PRIVATE /utf-8 /W3 $<$<CONFIG:Release>:/O2>)
    else()
        target_compile_options(${tgt} PRIVATE -Wall -Wextra $<$<CONFIG:Release>:-O2>)
    endif()
endforeach()
