cmake_minimum_required(VERSION 3.16)
project(BackroomsLevel0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Build GLFW from bundled source
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/glfw)

add_executable(backrooms
    src/main.cpp
    src/WorldGen.cpp
    src/GeometryBuilder.cpp
    src/Renderer.cpp
    third_party/glad/src/glad.c
)

target_include_directories(backrooms PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/third_party/glad/include
    ${CMAKE_SOURCE_DIR}/third_party/glm
    ${CMAKE_SOURCE_DIR}/third_party/glfw/include
)

find_package(OpenGL REQUIRED)
target_link_libraries(backrooms PRIVATE glfw OpenGL::GL)

# Statically link C/C++ runtime on Windows so the executable runs without extra runtime DLLs
if(MINGW)
    target_link_options(backrooms PRIVATE -static -static-libgcc -static-libstdc++ -s)
elseif(MSVC)
    set_property(TARGET backrooms PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

# Copy shaders next to executable after build
add_custom_command(TARGET backrooms POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        ${CMAKE_SOURCE_DIR}/shaders
        $<TARGET_FILE_DIR:backrooms>/shaders
)
