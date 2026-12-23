@echo off
setlocal
if not exist build mkdir build

echo [1/3] Compiling GLFW + GLAD...
set CC_FLAGS=-O2 -D_GLFW_WIN32 -Ithird_party/glfw/include -Ithird_party/glad/include
for %%F in (context init input monitor platform vulkan window egl_context osmesa_context null_init null_monitor null_window null_joystick win32_init win32_joystick win32_module win32_monitor win32_thread win32_time win32_window wgl_context) do (
    if not exist build\glfw_%%F.o (
        gcc %CC_FLAGS% -c third_party/glfw/src/%%F.c -o build/glfw_%%F.o || exit /b 1
    )
)
if not exist build\glad.o (
    gcc %CC_FLAGS% -c third_party/glad/src/glad.c -o build/glad.o || exit /b 1
)

echo [2/3] Compiling Backrooms C++ sources...
set CXX_FLAGS=-O2 -std=c++17 -Wall -Wextra -Wno-unused-parameter -Iinclude -Isrc -Ithird_party/glad/include -Ithird_party/glfw/include -Ithird_party/glm
for %%F in (main WorldGen GeometryBuilder Renderer) do (
    g++ %CXX_FLAGS% -c src/%%F.cpp -o build/%%F.o || exit /b 1
)

echo [3/3] Linking standalone build\backrooms.exe...
g++ build\main.o build\WorldGen.o build\GeometryBuilder.o build\Renderer.o build\glad.o build\glfw_*.o -o build\backrooms.exe -static -static-libgcc -static-libstdc++ -s -lopengl32 -lgdi32 -luser32 -lshell32 || exit /b 1
copy /Y build\backrooms.exe backrooms.exe >nul || exit /b 1

echo Build succeeded: backrooms.exe and build\backrooms.exe
endlocal
