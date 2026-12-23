#include "Renderer.h"

#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>

namespace {
constexpr int MAX_SHADER_LIGHTS = 16;
constexpr float PI = 3.14159265358979323846f;
}

BackroomsRenderer::~BackroomsRenderer() {
    destroyFramebuffers();
    if (worldVAO) glDeleteVertexArrays(1, &worldVAO);
    if (worldVBO) glDeleteBuffers(1, &worldVBO);
    if (diffuserVAO) glDeleteVertexArrays(1, &diffuserVAO);
    if (diffuserVBO) glDeleteBuffers(1, &diffuserVBO);
    if (dustVAO) glDeleteVertexArrays(1, &dustVAO);
    if (dustVBO) glDeleteBuffers(1, &dustVBO);
    if (quadVAO) glDeleteVertexArrays(1, &quadVAO);
    if (quadVBO) glDeleteBuffers(1, &quadVBO);
    if (minimapTex) glDeleteTextures(1, &minimapTex);
    if (shadowGridTex) glDeleteTextures(1, &shadowGridTex);
}

bool BackroomsRenderer::init(int width, int height, const std::string& shaderDir) {
    fbWidth = std::max(1, width);
    fbHeight = std::max(1, height);

    sceneShader       = std::make_unique<Shader>((shaderDir + "/scene.vert").c_str(),
                                                 (shaderDir + "/scene.frag").c_str());
    emissiveShader    = std::make_unique<Shader>((shaderDir + "/emissive.vert").c_str(),
                                                 (shaderDir + "/emissive.frag").c_str());
    particleShader    = std::make_unique<Shader>((shaderDir + "/particles.vert").c_str(),
                                                 (shaderDir + "/particles.frag").c_str());
    bloomBrightShader = std::make_unique<Shader>((shaderDir + "/post.vert").c_str(),
                                                 (shaderDir + "/bloom_bright.frag").c_str());
    bloomBlurShader   = std::make_unique<Shader>((shaderDir + "/post.vert").c_str(),
                                                 (shaderDir + "/bloom_blur.frag").c_str());
    postShader        = std::make_unique<Shader>((shaderDir + "/post.vert").c_str(),
                                                 (shaderDir + "/post.frag").c_str());
    minimapShader     = std::make_unique<Shader>((shaderDir + "/minimap.vert").c_str(),
                                                 (shaderDir + "/minimap.frag").c_str());

    MeshData diffMesh = GeometryBuilder::buildTrofferDiffuserUnit();
    uploadMesh(diffMesh, diffuserVAO, diffuserVBO, diffuserVertexCount);

    float quadVerts[] = {
        -1.0f, -1.0f,  0.0f, 0.0f,
         1.0f, -1.0f,  1.0f, 0.0f,
         1.0f,  1.0f,  1.0f, 1.0f,
        -1.0f, -1.0f,  0.0f, 0.0f,
         1.0f,  1.0f,  1.0f, 1.0f,
        -1.0f,  1.0f,  0.0f, 1.0f
    };
    glGenVertexArrays(1, &quadVAO);
    glGenBuffers(1, &quadVBO);
    glBindVertexArray(quadVAO);
    glBindBuffer(GL_ARRAY_BUFFER, quadVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(quadVerts), quadVerts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)(2 * sizeof(float)));
    glBindVertexArray(0);

    // Procedural minimap texture
    minimapPixels.resize(GRID_SIZE * GRID_SIZE * 4, 0);
    glGenTextures(1, &minimapTex);
    glBindTexture(GL_TEXTURE_2D, minimapTex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, GRID_SIZE, GRID_SIZE, 0, GL_RGBA, GL_UNSIGNED_BYTE, minimapPixels.data());
    glBindTexture(GL_TEXTURE_2D, 0);

    // Procedural 2D wall/pillar shadow occupancy grid texture (100x100 GL_R8)
    glGenTextures(1, &shadowGridTex);
    glBindTexture(GL_TEXTURE_2D, shadowGridTex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);

    createFramebuffers(fbWidth, fbHeight);
    return true;
}

void BackroomsRenderer::createFramebuffers(int width, int height) {
    destroyFramebuffers();

    // 1. Main HDR scene FBO
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);

    glGenTextures(1, &colorTex);
    glBindTexture(GL_TEXTURE_2D, colorTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, width, height, 0, GL_RGBA, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, colorTex, 0);

    glGenRenderbuffers(1, &depthRbo);
    glBindRenderbuffer(GL_RENDERBUFFER, depthRbo);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width, height);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, depthRbo);

    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        std::cerr << "ERROR::FRAMEBUFFER::Incomplete offscreen HDR framebuffer!" << std::endl;
    }

    // 2. Half-resolution ping-pong HDR Bloom FBOs
    bloomWidth  = std::max(1, width / 2);
    bloomHeight = std::max(1, height / 2);
    glGenFramebuffers(2, bloomFbo);
    glGenTextures(2, bloomTex);
    for (int i = 0; i < 2; ++i) {
        glBindFramebuffer(GL_FRAMEBUFFER, bloomFbo[i]);
        glBindTexture(GL_TEXTURE_2D, bloomTex[i]);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, bloomWidth, bloomHeight, 0, GL_RGBA, GL_FLOAT, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, bloomTex[i], 0);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void BackroomsRenderer::destroyFramebuffers() {
    if (fbo) { glDeleteFramebuffers(1, &fbo); fbo = 0; }
    if (colorTex) { glDeleteTextures(1, &colorTex); colorTex = 0; }
    if (depthRbo) { glDeleteRenderbuffers(1, &depthRbo); depthRbo = 0; }
    for (int i = 0; i < 2; ++i) {
        if (bloomFbo[i]) { glDeleteFramebuffers(1, &bloomFbo[i]); bloomFbo[i] = 0; }
        if (bloomTex[i]) { glDeleteTextures(1, &bloomTex[i]); bloomTex[i] = 0; }
    }
}

void BackroomsRenderer::resize(int width, int height) {
    fbWidth = std::max(1, width);
    fbHeight = std::max(1, height);
    createFramebuffers(fbWidth, fbHeight);
}

void BackroomsRenderer::uploadMesh(const MeshData& mesh, GLuint& vao, GLuint& vbo, GLsizei& count) {
    if (!vao) glGenVertexArrays(1, &vao);
    if (!vbo) glGenBuffers(1, &vbo);

    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(mesh.vertices.size() * sizeof(Vertex)),
                 mesh.vertices.data(), GL_STATIC_DRAW);

    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, pos));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, normal));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, uv));
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, materialId));
    glEnableVertexAttribArray(4);
    glVertexAttribPointer(4, 1, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, extra));
    glEnableVertexAttribArray(5);
    glVertexAttribPointer(5, 1, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, ao));

    glBindVertexArray(0);
    count = static_cast<GLsizei>(mesh.vertices.size());
}

void BackroomsRenderer::uploadShadowGridTexture(const BackroomsWorld& world) {
    if (world.shadowGrid.size() != SHADOW_GRID_RES * SHADOW_GRID_RES) return;
    glBindTexture(GL_TEXTURE_2D, shadowGridTex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, SHADOW_GRID_RES, SHADOW_GRID_RES, 0,
                 GL_RED, GL_UNSIGNED_BYTE, world.shadowGrid.data());
    glBindTexture(GL_TEXTURE_2D, 0);
}

void BackroomsRenderer::uploadWorld(const BackroomsWorld& world) {
    MeshData worldMesh = GeometryBuilder::buildStaticWorld(world);
    uploadMesh(worldMesh, worldVAO, worldVBO, worldVertexCount);

    // Upload floating humid dust motes
    std::vector<DustParticle> motes = GeometryBuilder::buildDustMotes(world);
    if (!dustVAO) glGenVertexArrays(1, &dustVAO);
    if (!dustVBO) glGenBuffers(1, &dustVBO);
    glBindVertexArray(dustVAO);
    glBindBuffer(GL_ARRAY_BUFFER, dustVBO);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(motes.size() * sizeof(DustParticle)),
                 motes.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(DustParticle), (void*)offsetof(DustParticle, basePos));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 1, GL_FLOAT, GL_FALSE, sizeof(DustParticle), (void*)offsetof(DustParticle, phase));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 1, GL_FLOAT, GL_FALSE, sizeof(DustParticle), (void*)offsetof(DustParticle, size));
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(DustParticle), (void*)offsetof(DustParticle, elevTag));
    glBindVertexArray(0);
    dustCount = static_cast<GLsizei>(motes.size());

    uploadShadowGridTexture(world);
    updateMinimapTexture(world);
}

void BackroomsRenderer::updateMinimapTexture(const BackroomsWorld& world) {
    for (int gz = 0; gz < GRID_SIZE; ++gz) {
        for (int gx = 0; gx < GRID_SIZE; ++gx) {
            const Cell& c = world.grid[gx][gz];
            size_t idx = static_cast<size_t>((gz * GRID_SIZE + gx) * 4);
            uint8_t r = 14, g = 16, b = 18, a = 215;

            if (c.isWalkable()) {
                float boost = c.visited ? 1.0f : 0.54f;
                if (c.type == CellType::UPPER_LOBBY) {
                    r = static_cast<uint8_t>(228 * boost);
                    g = static_cast<uint8_t>(205 * boost);
                    b = static_cast<uint8_t>(128 * boost);
                    a = 245;
                } else if (c.type == CellType::UPPER_CORRIDOR) {
                    r = static_cast<uint8_t>(196 * boost);
                    g = static_cast<uint8_t>(178 * boost);
                    b = static_cast<uint8_t>(108 * boost);
                    a = 240;
                } else if (c.isRamp()) {
                    r = static_cast<uint8_t>(238 * boost);
                    g = static_cast<uint8_t>(138 * boost);
                    b = static_cast<uint8_t>(68 * boost);
                    a = 250;
                } else if (c.type == CellType::LOWER_LOBBY) {
                    r = static_cast<uint8_t>(105 * boost);
                    g = static_cast<uint8_t>(172 * boost);
                    b = static_cast<uint8_t>(160 * boost);
                    a = 245;
                } else if (c.type == CellType::LOWER_CORRIDOR) {
                    r = static_cast<uint8_t>(84 * boost);
                    g = static_cast<uint8_t>(145 * boost);
                    b = static_cast<uint8_t>(138 * boost);
                    a = 240;
                }
            }
            minimapPixels[idx + 0] = r;
            minimapPixels[idx + 1] = g;
            minimapPixels[idx + 2] = b;
            minimapPixels[idx + 3] = a;
        }
    }

    for (const auto& lf : world.lights) {
        if (!BackroomsWorld::inBounds(lf.gx, lf.gz)) continue;
        size_t idx = static_cast<size_t>((lf.gz * GRID_SIZE + lf.gx) * 4);
        if (lf.behavior == LightBehavior::SLIT_CYAN) {
            minimapPixels[idx + 0] = 110;
            minimapPixels[idx + 1] = 235;
            minimapPixels[idx + 2] = 248;
        } else if (lf.behavior == LightBehavior::DEAD) {
            minimapPixels[idx + 0] = static_cast<uint8_t>(minimapPixels[idx + 0] * 0.55f);
            minimapPixels[idx + 1] = static_cast<uint8_t>(minimapPixels[idx + 1] * 0.55f);
            minimapPixels[idx + 2] = static_cast<uint8_t>(minimapPixels[idx + 2] * 0.55f);
        }
    }

    glBindTexture(GL_TEXTURE_2D, minimapTex);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, GRID_SIZE, GRID_SIZE, GL_RGBA, GL_UNSIGNED_BYTE, minimapPixels.data());
    glBindTexture(GL_TEXTURE_2D, 0);
}

void BackroomsRenderer::renderFrame(const BackroomsWorld& world,
                                    Camera& camera,
                                    float timeSec,
                                    bool flashlightOn) {
    // -------------------------------------------------------------
    // PASS 1: Render 3D Backrooms scene into offscreen HDR FBO
    // -------------------------------------------------------------
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glViewport(0, 0, fbWidth, fbHeight);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);

    float elevT = glm::clamp((camera.Position.y - (LOWER_FLOOR_Y + 1.0f)) / (UPPER_FLOOR_Y - LOWER_FLOOR_Y), 0.0f, 1.0f);
    glm::vec3 lowerFog(0.048f, 0.068f, 0.062f);
    glm::vec3 upperFog(0.125f, 0.115f, 0.072f);
    glm::vec3 fogColor = glm::mix(lowerFog, upperFog, elevT);

    glClearColor(fogColor.r, fogColor.g, fogColor.b, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    float aspect = static_cast<float>(fbWidth) / static_cast<float>(fbHeight);
    glm::mat4 projection = glm::perspective(glm::radians(camera.Zoom), aspect, 0.08f, 65.0f);
    glm::mat4 view = camera.GetViewMatrix();
    glm::mat4 model(1.0f);

    struct RankedLight { size_t index; float distSq; };
    std::vector<RankedLight> ranked;
    ranked.reserve(world.lights.size());
    for (size_t i = 0; i < world.lights.size(); ++i) {
        if (world.lights[i].behavior == LightBehavior::DEAD) continue;
        glm::vec3 d = world.lights[i].position - camera.Position;
        ranked.push_back({i, glm::dot(d, d)});
    }
    std::sort(ranked.begin(), ranked.end(), [](const RankedLight& a, const RankedLight& b) {
        return a.distSq < b.distSq;
    });
    int activeCount = std::min(static_cast<int>(ranked.size()), MAX_SHADER_LIGHTS);

    // Draw static world geometry with 2D shadow grid raymarching + procedural normal maps
    sceneShader->use();
    sceneShader->setMat4("uModel", model);
    sceneShader->setMat4("uView", view);
    sceneShader->setMat4("uProjection", projection);
    sceneShader->setInt("uShadowGridTex", 0);
    sceneShader->setFloat("uWorldSize", static_cast<float>(GRID_SIZE) * CELL_SIZE);
    sceneShader->setVec3("uViewPos", camera.Position);
    sceneShader->setVec3("uViewFront", camera.Front);
    sceneShader->setFloat("uTime", timeSec);
    sceneShader->setVec3("uFogColorUpper", upperFog);
    sceneShader->setVec3("uFogColorLower", lowerFog);
    sceneShader->setFloat("uFogDensity", 0.064f);
    sceneShader->setBool("uFlashlightOn", flashlightOn);
    sceneShader->setInt("uLightCount", activeCount);

    for (int i = 0; i < activeCount; ++i) {
        const LightFixture& lf = world.lights[ranked[i].index];
        float mul = BackroomsWorld::evaluateLightMultiplier(lf, timeSec);
        std::string prefix = "uLights[" + std::to_string(i) + "].";
        sceneShader->setVec3(prefix + "pos", lf.position);
        sceneShader->setVec3(prefix + "axis", lf.axis);
        sceneShader->setVec3(prefix + "color", lf.color);
        sceneShader->setFloat(prefix + "intensity", lf.intensity * mul);
        sceneShader->setInt(prefix + "type", static_cast<int>(lf.behavior));
    }

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, shadowGridTex);
    glBindVertexArray(worldVAO);
    glDrawArrays(GL_TRIANGLES, 0, worldVertexCount);
    glBindVertexArray(0);

    // Draw dynamic ceiling fluorescent diffuser panels (HDR values > 1.0 trigger Bloom!)
    emissiveShader->use();
    emissiveShader->setMat4("uView", view);
    emissiveShader->setMat4("uProjection", projection);
    emissiveShader->setVec3("uViewPos", camera.Position);
    emissiveShader->setVec3("uFogColorUpper", upperFog);
    emissiveShader->setVec3("uFogColorLower", lowerFog);
    emissiveShader->setFloat("uFogDensity", 0.064f);
    emissiveShader->setFloat("uTime", timeSec);

    glBindVertexArray(diffuserVAO);
    for (const auto& lf : world.lights) {
        if (lf.behavior == LightBehavior::EXIT_EMERALD || lf.behavior == LightBehavior::SLIT_CYAN)
            continue;

        float mul = BackroomsWorld::evaluateLightMultiplier(lf, timeSec);
        bool alongX = (std::fabs(lf.axis.x) >= std::fabs(lf.axis.z));

        glm::mat4 m(1.0f);
        m = glm::translate(m, lf.position);
        if (std::fabs(lf.slopeTiltX) > 1e-4f) m = glm::rotate(m, lf.slopeTiltX, glm::vec3(1, 0, 0));
        if (std::fabs(lf.slopeTiltZ) > 1e-4f) m = glm::rotate(m, lf.slopeTiltZ, glm::vec3(0, 0, 1));
        if (!alongX) m = glm::rotate(m, PI * 0.5f, glm::vec3(0, 1, 0));

        emissiveShader->setMat4("uModel", m);
        emissiveShader->setVec3("uColor", lf.color);
        emissiveShader->setFloat("uBrightness", (lf.behavior == LightBehavior::DEAD) ? 0.0f : mul);
        emissiveShader->setFloat("uSeed", lf.phase);
        glDrawArrays(GL_TRIANGLES, 0, diffuserVertexCount);
    }
    glBindVertexArray(0);

    // Draw drifting humid atmospheric dust motes
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    glDepthMask(GL_FALSE);
    glEnable(GL_PROGRAM_POINT_SIZE);

    particleShader->use();
    particleShader->setMat4("uView", view);
    particleShader->setMat4("uProjection", projection);
    particleShader->setVec3("uViewPos", camera.Position);
    particleShader->setFloat("uTime", timeSec);
    glBindVertexArray(dustVAO);
    glDrawArrays(GL_POINTS, 0, dustCount);
    glBindVertexArray(0);

    glDisable(GL_PROGRAM_POINT_SIZE);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);

    // -------------------------------------------------------------
    // PASS 2: Multi-Pass Half-Res HDR Gaussian Bloom
    // -------------------------------------------------------------
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glViewport(0, 0, bloomWidth, bloomHeight);

    // 2a. Extract HDR bright highlights -> bloomFbo[0]
    glBindFramebuffer(GL_FRAMEBUFFER, bloomFbo[0]);
    bloomBrightShader->use();
    bloomBrightShader->setInt("uSceneTex", 0);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, colorTex);
    glBindVertexArray(quadVAO);
    glDrawArrays(GL_TRIANGLES, 0, 6);

    // 2b. Separable 2-iteration horizontal + vertical Gaussian blur
    bloomBlurShader->use();
    bloomBlurShader->setInt("uInputTex", 0);
    for (int iter = 0; iter < 2; ++iter) {
        // Horizontal: 0 -> 1
        glBindFramebuffer(GL_FRAMEBUFFER, bloomFbo[1]);
        bloomBlurShader->setVec2("uDirection", glm::vec2(1.0f / bloomWidth, 0.0f));
        glBindTexture(GL_TEXTURE_2D, bloomTex[0]);
        glDrawArrays(GL_TRIANGLES, 0, 6);

        // Vertical: 1 -> 0
        glBindFramebuffer(GL_FRAMEBUFFER, bloomFbo[0]);
        bloomBlurShader->setVec2("uDirection", glm::vec2(0.0f, 1.0f / bloomHeight));
        glBindTexture(GL_TEXTURE_2D, bloomTex[1]);
        glDrawArrays(GL_TRIANGLES, 0, 6);
    }

    // -------------------------------------------------------------
    // PASS 3: Final Composite (HDR + Bloom + ACES Tone Map + Vignette + Camcorder Framing)
    // -------------------------------------------------------------
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, fbWidth, fbHeight);

    float localLight = world.estimateIllumination(camera.Position, timeSec);
    float darkTension = glm::clamp(1.0f - localLight * 1.15f, 0.0f, 1.0f);

    postShader->use();
    postShader->setInt("uSceneTex", 0);
    postShader->setInt("uBloomTex", 1);
    postShader->setFloat("uTime", timeSec);
    postShader->setFloat("uDarkTension", darkTension);
    postShader->setVec2("uResolution", glm::vec2(static_cast<float>(fbWidth), static_cast<float>(fbHeight)));

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, colorTex);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, bloomTex[0]);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);

    // -------------------------------------------------------------
    // PASS 4: Top-Right Top-Down Minimap Overlay
    // -------------------------------------------------------------
    updateMinimapTexture(world);

    int mapSize = std::clamp(static_cast<int>(std::min(fbWidth, fbHeight) * 0.29f), 170, 260);
    int margin = 18;
    int mapX = fbWidth - mapSize - margin;
    int mapY = fbHeight - mapSize - margin;

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glViewport(mapX, mapY, mapSize, mapSize);

    minimapShader->use();
    minimapShader->setInt("uMapTex", 0);
    glm::vec2 playerNorm(camera.Position.x / (GRID_SIZE * CELL_SIZE),
                         camera.Position.z / (GRID_SIZE * CELL_SIZE));
    minimapShader->setVec2("uPlayerUV", playerNorm);
    glm::vec2 fwdXZ = glm::normalize(glm::vec2(camera.Front.x, camera.Front.z));
    minimapShader->setVec2("uPlayerDir", fwdXZ);
    minimapShader->setFloat("uGridSize", static_cast<float>(GRID_SIZE));
    minimapShader->setFloat("uTime", timeSec);

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, minimapTex);
    glBindVertexArray(quadVAO);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);

    glDisable(GL_BLEND);
    glViewport(0, 0, fbWidth, fbHeight);
}

bool BackroomsRenderer::saveScreenshotBMP(const std::string& filepath) const {
    std::vector<uint8_t> pixels(static_cast<size_t>(fbWidth) * fbHeight * 3);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, fbWidth, fbHeight, GL_BGR, GL_UNSIGNED_BYTE, pixels.data());

    uint32_t rowStride = (static_cast<uint32_t>(fbWidth) * 3u + 3u) & ~3u;
    uint32_t imgSize = rowStride * static_cast<uint32_t>(fbHeight);
    uint32_t fileSize = 54u + imgSize;

    uint8_t header[54] = {0};
    header[0] = 'B'; header[1] = 'M';
    header[2] = fileSize & 0xFF;
    header[3] = (fileSize >> 8) & 0xFF;
    header[4] = (fileSize >> 16) & 0xFF;
    header[5] = (fileSize >> 24) & 0xFF;
    header[10] = 54;
    header[14] = 40;
    header[18] = fbWidth & 0xFF;
    header[19] = (fbWidth >> 8) & 0xFF;
    header[20] = (fbWidth >> 16) & 0xFF;
    header[21] = (fbWidth >> 24) & 0xFF;
    header[22] = fbHeight & 0xFF;
    header[23] = (fbHeight >> 8) & 0xFF;
    header[24] = (fbHeight >> 16) & 0xFF;
    header[25] = (fbHeight >> 24) & 0xFF;
    header[26] = 1;
    header[28] = 24;
    header[34] = imgSize & 0xFF;
    header[35] = (imgSize >> 8) & 0xFF;
    header[36] = (imgSize >> 16) & 0xFF;
    header[37] = (imgSize >> 24) & 0xFF;

    std::ofstream f(filepath, std::ios::binary);
    if (!f) return false;
    f.write(reinterpret_cast<const char*>(header), 54);
    std::vector<uint8_t> pad(rowStride - fbWidth * 3, 0);
    for (int y = 0; y < fbHeight; ++y) {
        f.write(reinterpret_cast<const char*>(pixels.data() + static_cast<size_t>(y) * fbWidth * 3), fbWidth * 3);
        if (!pad.empty()) f.write(reinterpret_cast<const char*>(pad.data()), static_cast<std::streamsize>(pad.size()));
    }
    return f.good();
}
