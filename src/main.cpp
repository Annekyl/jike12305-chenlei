#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>

#include "Camera.h"
#include "WorldGen.h"
#include "Renderer.h"

#include <iostream>
#include <iomanip>
#include <sstream>
#include <random>
#include <chrono>
#include <cmath>
#include <string>
#include <filesystem>

namespace {

struct AppState {
    Camera camera;
    BackroomsWorld world;
    BackroomsRenderer renderer;

    float lastX = 640.0f;
    float lastY = 360.0f;
    bool firstMouse = true;
    bool cursorLocked = true;
    bool flashlightOn = false;
    float walkBobPhase = 0.0f;
    float walkBobAmp = 0.0f;

    int winWidth = 1280;
    int winHeight = 720;
};

uint32_t generateRandomSeed() {
    std::random_device rd;
    auto now = static_cast<uint64_t>(
        std::chrono::high_resolution_clock::now().time_since_epoch().count());
    return static_cast<uint32_t>(rd() ^ (now & 0xFFFFFFFFu) ^ (now >> 32));
}

void framebufferSizeCallback(GLFWwindow* window, int width, int height) {
    auto* app = static_cast<AppState*>(glfwGetWindowUserPointer(window));
    if (!app || width <= 0 || height <= 0) return;
    app->winWidth = width;
    app->winHeight = height;
    app->renderer.resize(width, height);
}

void mouseCallback(GLFWwindow* window, double xposIn, double yposIn) {
    auto* app = static_cast<AppState*>(glfwGetWindowUserPointer(window));
    if (!app || !app->cursorLocked) return;

    float xpos = static_cast<float>(xposIn);
    float ypos = static_cast<float>(yposIn);

    if (app->firstMouse) {
        app->lastX = xpos;
        app->lastY = ypos;
        app->firstMouse = false;
    }

    float xoffset = xpos - app->lastX;
    float yoffset = app->lastY - ypos;
    app->lastX = xpos;
    app->lastY = ypos;

    app->camera.ProcessMouseMovement(xoffset, yoffset);
}

void scrollCallback(GLFWwindow* window, double /*xoffset*/, double yoffset) {
    auto* app = static_cast<AppState*>(glfwGetWindowUserPointer(window));
    if (!app) return;
    app->camera.ProcessMouseScroll(static_cast<float>(yoffset));
    if (app->camera.Zoom < 35.0f) app->camera.Zoom = 35.0f;
    if (app->camera.Zoom > 72.0f) app->camera.Zoom = 72.0f;
}

void keyCallback(GLFWwindow* window, int key, int /*scancode*/, int action, int /*mods*/) {
    auto* app = static_cast<AppState*>(glfwGetWindowUserPointer(window));
    if (!app || action != GLFW_PRESS) return;

    if (key == GLFW_KEY_ESCAPE) {
        glfwSetWindowShouldClose(window, true);
    } else if (key == GLFW_KEY_TAB) {
        app->cursorLocked = !app->cursorLocked;
        glfwSetInputMode(window, GLFW_CURSOR,
                         app->cursorLocked ? GLFW_CURSOR_DISABLED : GLFW_CURSOR_NORMAL);
        app->firstMouse = true;
    } else if (key == GLFW_KEY_F) {
        app->flashlightOn = !app->flashlightOn;
    } else if (key == GLFW_KEY_R) {
        // Regenerate a brand-new random Backrooms layout on demand
        uint32_t newSeed = generateRandomSeed();
        app->world.generate(newSeed);
        app->renderer.uploadWorld(app->world);
        app->camera = Camera(app->world.spawnPos, glm::vec3(0, 1, 0), app->world.spawnYaw, 0.0f);
        app->camera.Zoom = 62.0f;
        app->camera.MovementSpeed = 3.2f;
        std::cout << "[World] Regenerated Seed=" << app->world.stats.seed
                  << " | Corridors=" << app->world.stats.corridorCount
                  << " | Turns=" << app->world.stats.turnCount
                  << " | Branches=" << app->world.stats.branchCount
                  << " | Ramps=" << app->world.stats.rampCount << std::endl;
    } else if (key == GLFW_KEY_P) {
        std::string fname = "screenshot_" + std::to_string(app->world.stats.seed) + ".bmp";
        if (app->renderer.saveScreenshotBMP(fname)) {
            std::cout << "[Screenshot] Saved " << fname << std::endl;
        }
    }
}

void processMovement(GLFWwindow* window, AppState& app, float dt) {
    // Grounded horizontal movement vector (looking up/down never makes player fly)
    glm::vec3 flatFront = glm::normalize(glm::vec3(app.camera.Front.x, 0.0f, app.camera.Front.z));
    glm::vec3 flatRight = glm::normalize(glm::cross(flatFront, glm::vec3(0.0f, 1.0f, 0.0f)));

    glm::vec3 moveDir(0.0f);
    if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS) moveDir += flatFront;
    if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS) moveDir -= flatFront;
    if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS) moveDir += flatRight;
    if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS) moveDir -= flatRight;

    // Optional keyboard look with arrow keys for accessibility
    float rotSpeed = 85.0f * dt;
    if (glfwGetKey(window, GLFW_KEY_LEFT)  == GLFW_PRESS) app.camera.ProcessMouseMovement(-rotSpeed / app.camera.MouseSensitivity * 0.1f, 0.0f);
    if (glfwGetKey(window, GLFW_KEY_RIGHT) == GLFW_PRESS) app.camera.ProcessMouseMovement( rotSpeed / app.camera.MouseSensitivity * 0.1f, 0.0f);

    float speed = app.camera.MovementSpeed;
    if (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS) speed *= 1.45f;

    bool moving = glm::length(moveDir) > 1e-4f;
    glm::vec3 desiredDelta(0.0f);
    if (moving) {
        moveDir = glm::normalize(moveDir);
        desiredDelta = moveDir * speed * dt;
        app.walkBobPhase += dt * (speed * 2.5f);
        app.walkBobAmp = glm::mix(app.walkBobAmp, 0.032f, std::min(1.0f, dt * 8.0f));
    } else {
        app.walkBobAmp = glm::mix(app.walkBobAmp, 0.0f, std::min(1.0f, dt * 8.0f));
    }

    // Resolve collision against walls, ramp retaining walls, and props
    glm::vec3 basePos = app.world.resolveMovement(app.camera.Position, desiredDelta);

    // Subtle breathing / footstep eye-height modulation (strictly clamped below ceiling)
    float timeSec = static_cast<float>(glfwGetTime());
    float breathOffset = std::sin(timeSec * 1.45f) * 0.008f;
    float bobOffset = std::sin(app.walkBobPhase) * app.walkBobAmp;
    float ceilY = app.world.getCeilingHeight(basePos.x, basePos.z);
    float floorY = app.world.getFloorHeight(basePos.x, basePos.z);

    app.camera.Position = basePos;
    app.camera.Position.y = glm::clamp(basePos.y + breathOffset + bobOffset,
                                       floorY + 0.6f, ceilY - 0.30f);

    app.world.markVisited(app.camera.Position.x, app.camera.Position.z);
}

std::string resolveShaderDir(const char* argv0) {
    namespace fs = std::filesystem;
    if (fs::exists("shaders/scene.vert")) return "shaders";
    if (fs::exists("../shaders/scene.vert")) return "../shaders";
    if (argv0) {
        fs::path exeDir = fs::path(argv0).parent_path();
        if (fs::exists(exeDir / "shaders" / "scene.vert")) return (exeDir / "shaders").string();
        if (fs::exists(exeDir.parent_path() / "shaders" / "scene.vert")) return (exeDir.parent_path() / "shaders").string();
    }
    return "shaders";
}

} // namespace

int main(int argc, char** argv) {
    // Parse optional CLI flags:
    //   --seed <N>             : use deterministic seed instead of random startup seed
    //   --capture-shots <dir>  : automatically render & save 8 multi-zone showcase BMP screenshots and exit
    bool hasCustomSeed = false;
    uint32_t seed = 0;
    std::string captureDir;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--seed" && i + 1 < argc) {
            seed = static_cast<uint32_t>(std::stoul(argv[++i]));
            hasCustomSeed = true;
        } else if (arg == "--capture-shots" && i + 1 < argc) {
            captureDir = argv[++i];
        }
    }
    if (!hasCustomSeed) {
        seed = generateRandomSeed();
    }

    if (!glfwInit()) {
        std::cerr << "Failed to initialize GLFW" << std::endl;
        return -1;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES, 4);

    AppState app;
    GLFWwindow* window = glfwCreateWindow(app.winWidth, app.winHeight,
                                          "Backrooms Level 0 | Loading...", nullptr, nullptr);
    if (!window) {
        std::cerr << "Failed to create GLFW window" << std::endl;
        glfwTerminate();
        return -1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress))) {
        std::cerr << "Failed to initialize GLAD" << std::endl;
        glfwTerminate();
        return -1;
    }

    glfwSetWindowUserPointer(window, &app);
    glfwSetFramebufferSizeCallback(window, framebufferSizeCallback);
    glfwSetCursorPosCallback(window, mouseCallback);
    glfwSetScrollCallback(window, scrollCallback);
    glfwSetKeyCallback(window, keyCallback);

    if (captureDir.empty()) {
        glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_DISABLED);
    }

    std::string shaderDir = resolveShaderDir(argc > 0 ? argv[0] : nullptr);
    if (!app.renderer.init(app.winWidth, app.winHeight, shaderDir)) {
        std::cerr << "Renderer initialization failed." << std::endl;
        glfwTerminate();
        return -1;
    }

    // Generate procedural Backrooms world on startup
    app.world.generate(seed);
    app.renderer.uploadWorld(app.world);

    app.camera = Camera(app.world.spawnPos, glm::vec3(0.0f, 1.0f, 0.0f), app.world.spawnYaw, 0.0f);
    app.camera.Zoom = 62.0f;
    app.camera.MovementSpeed = 3.2f;

    std::cout << "=== Backrooms Level 0 (Procedural OpenGL 3.3) ===\n"
              << "Seed: " << app.world.stats.seed
              << " | Walkable Cells: " << app.world.stats.walkableCells
              << " | Corridors: " << app.world.stats.corridorCount
              << " | Turns: " << app.world.stats.turnCount
              << " | Branches: " << app.world.stats.branchCount
              << " | Ramps: " << app.world.stats.rampCount << "\n"
              << "Lights: " << app.world.stats.steadyLights << " steady, "
              << app.world.stats.flickerLights << " aging ballast, "
              << app.world.stats.deadLights << " dead\n"
              << "Controls: WASD Move | Mouse Look | Shift Sprint | F Utility Torch | R New Random Map | Tab Toggle Cursor | P Screenshot | ESC Quit"
              << std::endl;

    // Optional automated showcase screenshot capture mode for project documentation
    if (!captureDir.empty()) {
        std::filesystem::create_directories(captureDir);
        // Mark all cells partially explored along a simulated walk for rich minimap display
        auto shots = app.world.buildShowcaseShots();
        for (size_t i = 0; i < shots.size(); ++i) {
            const auto& shot = shots[i];
            app.world.markVisited(shot.pos.x, shot.pos.z);
            app.camera = Camera(shot.pos, glm::vec3(0.0f, 1.0f, 0.0f), shot.yaw, shot.pitch);
            app.camera.Zoom = 64.0f;

            // Update window title to reflect shot coordinates
            std::ostringstream title;
            title << std::fixed << std::setprecision(2)
                  << "Backrooms Level 0 | FPS: 60.0 | Pos: ("
                  << shot.pos.x << ", " << shot.pos.y << ", " << shot.pos.z << ") | "
                  << app.world.getZoneName(shot.pos.x, shot.pos.z);
            glfwSetWindowTitle(window, title.str().c_str());

            // Render two frames to guarantee fresh swapchain and readback
            float simTime = 3.5f + static_cast<float>(i) * 1.7f;
            for (int f = 0; f < 2; ++f) {
                app.renderer.renderFrame(app.world, app.camera, simTime, false);
                glfwSwapBuffers(window);
                glfwPollEvents();
            }
            // Render one final time to backbuffer before reading
            app.renderer.renderFrame(app.world, app.camera, simTime, false);
            std::string outPath = captureDir + "/" + shot.name + ".bmp";
            if (app.renderer.saveScreenshotBMP(outPath)) {
                std::cout << "[Capture] Saved " << outPath << " (" << shot.description << ")" << std::endl;
            }
            glfwSwapBuffers(window);
        }
        glfwTerminate();
        return 0;
    }

    // Main interactive loop
    double lastFrameTime = glfwGetTime();
    double fpsAccumTime = 0.0;
    int fpsFrames = 0;
    double currentFps = 60.0;

    while (!glfwWindowShouldClose(window)) {
        double now = glfwGetTime();
        float dt = static_cast<float>(std::min(now - lastFrameTime, 0.05));
        lastFrameTime = now;

        processMovement(window, app, dt);
        app.renderer.renderFrame(app.world, app.camera, static_cast<float>(now), app.flashlightOn);

        // Periodic title bar refresh (every 0.25s) showing FPS + Camera (x, y, z) + Zone
        fpsAccumTime += dt;
        fpsFrames++;
        if (fpsAccumTime >= 0.25) {
            currentFps = static_cast<double>(fpsFrames) / fpsAccumTime;
            fpsAccumTime = 0.0;
            fpsFrames = 0;

            std::ostringstream title;
            title << std::fixed << std::setprecision(1)
                  << "Backrooms Level 0 | FPS: " << currentFps
                  << std::setprecision(2)
                  << " | Pos: (" << app.camera.Position.x
                  << ", " << app.camera.Position.y
                  << ", " << app.camera.Position.z << ")"
                  << " | " << app.world.getZoneName(app.camera.Position.x, app.camera.Position.z)
                  << " | Seed: " << app.world.stats.seed
                  << " [WASD/Mouse, F:Torch, R:Regen]";
            glfwSetWindowTitle(window, title.str().c_str());
        }

        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    glfwTerminate();
    return 0;
}
