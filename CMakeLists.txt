cmake_minimum_required(VERSION 3.16)
project(2D-Box VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找SFML 3
find_package(SFML 3.0 COMPONENTS Graphics Window System QUIET)

if(NOT SFML_FOUND)
    if(DEFINED ENV{SFML_DIR})
        set(SFML_DIR $ENV{SFML_DIR})
    endif()
    find_package(SFML 3.0 COMPONENTS Graphics Window System REQUIRED)
endif()

# 源文件
set(SOURCES
    src/main.cpp
    src/RigidBody.cpp
    src/Collision.cpp
    src/SpatialGrid.cpp
    src/SoftBody.cpp
    src/Recorder.cpp
    src/Renderer.cpp
    src/PhysicsWorld.cpp
    src/SPHKernels.cpp
    src/SPHFluid.cpp
    src/FluidRenderer.cpp
    src/DestructibleTerrain.cpp
)

# 可执行文件
add_executable(${PROJECT_NAME} ${SOURCES})

target_include_directories(${PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(${PROJECT_NAME} PRIVATE SFML::Graphics SFML::Window SFML::System)

# Windows下复制SFML DLL到输出目录
if(WIN32)
    add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_FILE:SFML::Graphics>
            $<TARGET_FILE:SFML::Window>
            $<TARGET_FILE:SFML::System>
            $<TARGET_FILE_DIR:${PROJECT_NAME}>
    )
endif()
