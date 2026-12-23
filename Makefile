CC  = gcc
CXX = g++

CFLAGS   = -O2 -D_GLFW_WIN32 -Ithird_party/glfw/include -Ithird_party/glad/include
CXXFLAGS = -O2 -std=c++17 -Wall -Wextra -Wno-unused-parameter \
           -Iinclude -Isrc -Ithird_party/glad/include -Ithird_party/glfw/include -Ithird_party/glm
LDFLAGS  = -static -static-libgcc -static-libstdc++ -s -lopengl32 -lgdi32 -luser32 -lshell32

BUILD_DIR = build
GLFW_DIR  = third_party/glfw/src

GLFW_SRCS = \
	$(GLFW_DIR)/context.c \
	$(GLFW_DIR)/init.c \
	$(GLFW_DIR)/input.c \
	$(GLFW_DIR)/monitor.c \
	$(GLFW_DIR)/platform.c \
	$(GLFW_DIR)/vulkan.c \
	$(GLFW_DIR)/window.c \
	$(GLFW_DIR)/egl_context.c \
	$(GLFW_DIR)/osmesa_context.c \
	$(GLFW_DIR)/null_init.c \
	$(GLFW_DIR)/null_monitor.c \
	$(GLFW_DIR)/null_window.c \
	$(GLFW_DIR)/null_joystick.c \
	$(GLFW_DIR)/win32_init.c \
	$(GLFW_DIR)/win32_joystick.c \
	$(GLFW_DIR)/win32_module.c \
	$(GLFW_DIR)/win32_monitor.c \
	$(GLFW_DIR)/win32_thread.c \
	$(GLFW_DIR)/win32_time.c \
	$(GLFW_DIR)/win32_window.c \
	$(GLFW_DIR)/wgl_context.c

GLFW_OBJS = $(patsubst $(GLFW_DIR)/%.c,$(BUILD_DIR)/glfw_%.o,$(GLFW_SRCS))
GLAD_OBJ  = $(BUILD_DIR)/glad.o

APP_SRCS = src/main.cpp src/WorldGen.cpp src/GeometryBuilder.cpp src/Renderer.cpp
APP_OBJS = $(patsubst src/%.cpp,$(BUILD_DIR)/%.o,$(APP_SRCS))

TARGET = $(BUILD_DIR)/backrooms.exe

all: $(TARGET)

$(BUILD_DIR):
	@mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/glfw_%.o: $(GLFW_DIR)/%.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(GLAD_OBJ): third_party/glad/src/glad.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: src/%.cpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(TARGET): $(GLFW_OBJS) $(GLAD_OBJ) $(APP_OBJS)
	$(CXX) $(APP_OBJS) $(GLAD_OBJ) $(GLFW_OBJS) -o $@ $(LDFLAGS)

clean:
	rm -rf $(BUILD_DIR)

.PHONY: all clean
