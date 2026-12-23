#pragma once

#include <glad/glad.h>
#include <glm/glm.hpp>
#include <memory>
#include <vector>
#include <string>

#include "Shader.h"
#include "Camera.h"
#include "WorldGen.h"
#include "GeometryBuilder.h"

class BackroomsRenderer {
public:
    BackroomsRenderer() = default;
    ~BackroomsRenderer();

    bool init(int width, int height, const std::string& shaderDir);
    void resize(int width, int height);
    void uploadWorld(const BackroomsWorld& world);

    // Render full 3D frame -> post-processing -> top-right top-down minimap
    void renderFrame(const BackroomsWorld& world,
                     Camera& camera,
                     float timeSec,
                     bool flashlightOn);

    // Capture current framebuffer to a 24-bit BMP file (zero external libraries)
    bool saveScreenshotBMP(const std::string& filepath) const;

private:
    void createFramebuffer(int width, int height);
    void destroyFramebuffer();
    void updateMinimapTexture(const BackroomsWorld& world);
    void uploadMesh(const MeshData& mesh, GLuint& vao, GLuint& vbo, GLsizei& count);

    int fbWidth = 1280;
    int fbHeight = 720;

    std::unique_ptr<Shader> sceneShader;
    std::unique_ptr<Shader> emissiveShader;
    std::unique_ptr<Shader> postShader;
    std::unique_ptr<Shader> minimapShader;

    GLuint worldVAO = 0, worldVBO = 0;
    GLsizei worldVertexCount = 0;

    GLuint diffuserVAO = 0, diffuserVBO = 0;
    GLsizei diffuserVertexCount = 0;

    GLuint quadVAO = 0, quadVBO = 0;

    // Offscreen HDR-like FBO for tone mapping & subtle found-footage post-processing
    GLuint fbo = 0;
    GLuint colorTex = 0;
    GLuint depthRbo = 0;

    // Procedural runtime minimap RGBA texture (generated purely in memory from BackroomsWorld grid)
    GLuint minimapTex = 0;
    std::vector<uint8_t> minimapPixels;
};
