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

    // Multi-pass HDR pipeline:
    //   1. Main 3D world (grid shadow raymarch + procedural normal map + corner AO) -> HDR FBO
    //   2. Ceiling fluorescent diffusers + floating dust motes -> HDR FBO
    //   3. Bright-pass extraction + separable Gaussian Bloom ping-pong FBOs
    //   4. ACES tone mapping + Bloom composite + camcorder post-process -> screen
    //   5. Top-right top-down minimap overlay
    void renderFrame(const BackroomsWorld& world,
                     Camera& camera,
                     float timeSec,
                     bool flashlightOn);

    bool saveScreenshotBMP(const std::string& filepath) const;

private:
    void createFramebuffers(int width, int height);
    void destroyFramebuffers();
    void updateMinimapTexture(const BackroomsWorld& world);
    void uploadShadowGridTexture(const BackroomsWorld& world);
    void uploadMesh(const MeshData& mesh, GLuint& vao, GLuint& vbo, GLsizei& count);

    int fbWidth = 1280;
    int fbHeight = 720;
    int bloomWidth = 640;
    int bloomHeight = 360;

    std::unique_ptr<Shader> sceneShader;
    std::unique_ptr<Shader> emissiveShader;
    std::unique_ptr<Shader> particleShader;
    std::unique_ptr<Shader> bloomBrightShader;
    std::unique_ptr<Shader> bloomBlurShader;
    std::unique_ptr<Shader> postShader;
    std::unique_ptr<Shader> minimapShader;

    GLuint worldVAO = 0, worldVBO = 0;
    GLsizei worldVertexCount = 0;

    GLuint diffuserVAO = 0, diffuserVBO = 0;
    GLsizei diffuserVertexCount = 0;

    GLuint dustVAO = 0, dustVBO = 0;
    GLsizei dustCount = 0;

    GLuint quadVAO = 0, quadVBO = 0;

    // Offscreen HDR scene FBO
    GLuint fbo = 0;
    GLuint colorTex = 0;
    GLuint depthRbo = 0;

    // Half-res ping-pong Gaussian Bloom FBOs
    GLuint bloomFbo[2] = {0, 0};
    GLuint bloomTex[2] = {0, 0};

    // Procedural runtime textures (generated purely in memory from BackroomsWorld)
    GLuint shadowGridTex = 0;
    GLuint minimapTex = 0;
    std::vector<uint8_t> minimapPixels;
};
