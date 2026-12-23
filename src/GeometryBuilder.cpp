#include "GeometryBuilder.h"
#include <cmath>
#include <algorithm>
#include <random>

namespace {

constexpr float PI = 3.14159265358979323846f;

void pushTriAO(std::vector<Vertex>& out,
               const glm::vec3& a, const glm::vec3& b, const glm::vec3& c,
               const glm::vec3& n,
               const glm::vec2& uva, const glm::vec2& uvb, const glm::vec2& uvc,
               float matId, float extra,
               float aoa, float aob, float aoc) {
    out.push_back({a, n, uva, matId, extra, aoa});
    out.push_back({b, n, uvb, matId, extra, aob});
    out.push_back({c, n, uvc, matId, extra, aoc});
}

void pushQuadAO(std::vector<Vertex>& out,
                const glm::vec3& p0, const glm::vec3& p1,
                const glm::vec3& p2, const glm::vec3& p3,
                const glm::vec2& uv0, const glm::vec2& uv1,
                const glm::vec2& uv2, const glm::vec2& uv3,
                float matId, float extra,
                float ao0, float ao1, float ao2, float ao3) {
    glm::vec3 n = glm::normalize(glm::cross(p1 - p0, p2 - p0));
    pushTriAO(out, p0, p1, p2, n, uv0, uv1, uv2, matId, extra, ao0, ao1, ao2);
    pushTriAO(out, p0, p2, p3, n, uv0, uv2, uv3, matId, extra, ao0, ao2, ao3);
}

void pushQuad(std::vector<Vertex>& out,
              const glm::vec3& p0, const glm::vec3& p1,
              const glm::vec3& p2, const glm::vec3& p3,
              const glm::vec2& uv0, const glm::vec2& uv1,
              const glm::vec2& uv2, const glm::vec2& uv3,
              float matId, float extra, float ao = 1.0f) {
    pushQuadAO(out, p0, p1, p2, p3, uv0, uv1, uv2, uv3, matId, extra, ao, ao, ao, ao);
}

glm::vec3 xformY(const glm::vec3& local, const glm::vec3& origin, float yaw) {
    float c = std::cos(yaw), s = std::sin(yaw);
    return origin + glm::vec3(local.x * c + local.z * s, local.y, -local.x * s + local.z * c);
}

// Local transform with pitch around local Z (for sloped ramp handrails) then yaw around Y
glm::vec3 xformSlopeY(const glm::vec3& local, const glm::vec3& origin, float yaw, float slopeZ) {
    float cs = std::cos(slopeZ), ss = std::sin(slopeZ);
    glm::vec3 tilted(local.x * cs - local.y * ss, local.x * ss + local.y * cs, local.z);
    return xformY(tilted, origin, yaw);
}

void pushBox(std::vector<Vertex>& out,
             const glm::vec3& origin, float yaw,
             const glm::vec3& lc, const glm::vec3& he,
             float matId, float extra, bool worldMetricUV = false, float ao = 0.95f) {
    glm::vec3 v[8] = {
        xformY(lc + glm::vec3(-he.x, -he.y, -he.z), origin, yaw),
        xformY(lc + glm::vec3( he.x, -he.y, -he.z), origin, yaw),
        xformY(lc + glm::vec3( he.x,  he.y, -he.z), origin, yaw),
        xformY(lc + glm::vec3(-he.x,  he.y, -he.z), origin, yaw),
        xformY(lc + glm::vec3(-he.x, -he.y,  he.z), origin, yaw),
        xformY(lc + glm::vec3( he.x, -he.y,  he.z), origin, yaw),
        xformY(lc + glm::vec3( he.x,  he.y,  he.z), origin, yaw),
        xformY(lc + glm::vec3(-he.x,  he.y,  he.z), origin, yaw)
    };
    float sx = worldMetricUV ? he.x * 2.0f : 1.0f;
    float sy = worldMetricUV ? he.y * 2.0f : 1.0f;
    float sz = worldMetricUV ? he.z * 2.0f : 1.0f;

    float botAO = ao * 0.72f;
    float topAO = ao;

    pushQuadAO(out, v[4], v[5], v[6], v[7], {0,0}, {sx,0}, {sx,sy}, {0,sy}, matId, extra, botAO, botAO, topAO, topAO);
    pushQuadAO(out, v[1], v[0], v[3], v[2], {0,0}, {sx,0}, {sx,sy}, {0,sy}, matId, extra, botAO, botAO, topAO, topAO);
    pushQuadAO(out, v[5], v[1], v[2], v[6], {0,0}, {sz,0}, {sz,sy}, {0,sy}, matId, extra, botAO, botAO, topAO, topAO);
    pushQuadAO(out, v[0], v[4], v[7], v[3], {0,0}, {sz,0}, {sz,sy}, {0,sy}, matId, extra, botAO, botAO, topAO, topAO);
    pushQuad(out, v[7], v[6], v[2], v[3], {0,0}, {sx,0}, {sx,sz}, {0,sz}, matId, extra, topAO);
    pushQuad(out, v[0], v[1], v[5], v[4], {0,0}, {sx,0}, {sx,sz}, {0,sz}, matId, extra, botAO);
}

void pushPipeX(std::vector<Vertex>& out,
               const glm::vec3& origin, float yaw, float slopeZ,
               float length, float radius, int segs,
               float matId, float extra) {
    float hx = length * 0.5f;
    for (int i = 0; i < segs; ++i) {
        float a0 = (2.0f * PI * i) / segs;
        float a1 = (2.0f * PI * (i + 1)) / segs;
        glm::vec3 p0 = xformSlopeY(glm::vec3(-hx, std::cos(a0) * radius, std::sin(a0) * radius), origin, yaw, slopeZ);
        glm::vec3 p1 = xformSlopeY(glm::vec3( hx, std::cos(a0) * radius, std::sin(a0) * radius), origin, yaw, slopeZ);
        glm::vec3 p2 = xformSlopeY(glm::vec3( hx, std::cos(a1) * radius, std::sin(a1) * radius), origin, yaw, slopeZ);
        glm::vec3 p3 = xformSlopeY(glm::vec3(-hx, std::cos(a1) * radius, std::sin(a1) * radius), origin, yaw, slopeZ);
        float u0 = static_cast<float>(i) / segs;
        float u1 = static_cast<float>(i + 1) / segs;
        pushQuad(out, p0, p1, p2, p3, {0, u0}, {length, u0}, {length, u1}, {0, u1}, matId, extra, 0.92f);
    }
}

// Push a thin 3D tube segment between arbitrary points pA and pB (for dangling cables & chair tubes)
void pushTubeSegment(std::vector<Vertex>& out, const glm::vec3& pA, const glm::vec3& pB,
                     float radius, int segs, float matId, float extra) {
    glm::vec3 axis = pB - pA;
    float len = glm::length(axis);
    if (len < 1e-4f) return;
    glm::vec3 dir = axis / len;
    glm::vec3 upRef = (std::fabs(dir.y) < 0.9f) ? glm::vec3(0, 1, 0) : glm::vec3(1, 0, 0);
    glm::vec3 t1 = glm::normalize(glm::cross(dir, upRef));
    glm::vec3 t2 = glm::cross(dir, t1);

    for (int i = 0; i < segs; ++i) {
        float a0 = (2.0f * PI * i) / segs;
        float a1 = (2.0f * PI * (i + 1)) / segs;
        glm::vec3 o0 = (t1 * std::cos(a0) + t2 * std::sin(a0)) * radius;
        glm::vec3 o1 = (t1 * std::cos(a1) + t2 * std::sin(a1)) * radius;
        pushQuad(out, pA + o0, pB + o0, pB + o1, pA + o1,
                 {0, 0}, {len, 0}, {len, 1}, {0, 1}, matId, extra, 0.85f);
    }
}

void buildMissingTileCeiling(std::vector<Vertex>& out,
                             float x0, float x1, float z0, float z1,
                             float cy, float damp, bool withCables) {
    float hx0 = x0 + 0.55f;
    float hx1 = hx0 + 0.64f;
    float hz0 = z0 + 0.55f;
    float hz1 = hz0 + 0.64f;

    auto addFlatCeilStrip = [&](float ax0, float ax1, float az0, float az1) {
        pushQuad(out, {ax0, cy, az0}, {ax1, cy, az0}, {ax1, cy, az1}, {ax0, cy, az1},
                 {ax0, az0}, {ax1, az0}, {ax1, az1}, {ax0, az1},
                 static_cast<float>(MAT_CEILING_TILE), damp, 0.95f);
    };

    addFlatCeilStrip(x0, x1, z0, hz0);
    addFlatCeilStrip(x0, x1, hz1, z1);
    addFlatCeilStrip(x0, hx0, hz0, hz1);
    addFlatCeilStrip(hx1, x1, hz0, hz1);

    // Deep pitch-dark plenum void above opening
    float topY = cy + 0.62f;
    float matVoid = static_cast<float>(MAT_PLENUM_VOID);
    pushQuad(out, {hx0, topY, hz0}, {hx1, topY, hz0}, {hx1, topY, hz1}, {hx0, topY, hz1},
             {0,0}, {1,0}, {1,1}, {0,1}, matVoid, damp, 0.35f);
    pushQuadAO(out, {hx0, cy, hz0}, {hx1, cy, hz0}, {hx1, topY, hz0}, {hx0, topY, hz0},
               {0,0}, {1,0}, {1,1}, {0,1}, matVoid, damp, 0.7f, 0.7f, 0.3f, 0.3f);
    pushQuadAO(out, {hx1, cy, hz1}, {hx0, cy, hz1}, {hx0, topY, hz1}, {hx1, topY, hz1},
               {0,0}, {1,0}, {1,1}, {0,1}, matVoid, damp, 0.7f, 0.7f, 0.3f, 0.3f);
    pushQuadAO(out, {hx0, cy, hz1}, {hx0, cy, hz0}, {hx0, topY, hz0}, {hx0, topY, hz1},
               {0,0}, {1,0}, {1,1}, {0,1}, matVoid, damp, 0.7f, 0.7f, 0.3f, 0.3f);
    pushQuadAO(out, {hx1, cy, hz0}, {hx1, cy, hz1}, {hx1, topY, hz1}, {hx1, topY, hz0},
               {0,0}, {1,0}, {1,1}, {0,1}, matVoid, damp, 0.7f, 0.7f, 0.3f, 0.3f);

    // Displaced tilted ceiling tile resting crookedly inside the plenum lip
    glm::vec3 tOrigin((hx0 + hx1) * 0.5f + 0.14f, cy + 0.14f, (hz0 + hz1) * 0.5f - 0.08f);
    pushBox(out, tOrigin, 0.24f, glm::vec3(0.0f), glm::vec3(0.28f, 0.015f, 0.26f),
            static_cast<float>(MAT_CEILING_TILE), damp + 0.3f, true, 0.70f);

    // Drooping black industrial cables hanging silently out of the dark ceiling opening!
    if (withCables) {
        glm::vec3 anchorA(hx0 + 0.16f, cy + 0.22f, hz0 + 0.20f);
        glm::vec3 anchorB(hx1 - 0.14f, cy + 0.18f, hz1 - 0.18f);
        const int segs = 7;
        glm::vec3 prev = anchorA;
        for (int i = 1; i <= segs; ++i) {
            float t = static_cast<float>(i) / segs;
            float sag = std::sin(t * PI) * 0.52f;
            glm::vec3 cur = glm::mix(anchorA, anchorB, t) - glm::vec3(0.0f, sag, 0.0f);
            pushTubeSegment(out, prev, cur, 0.011f, 5, static_cast<float>(MAT_DARK_CABLE), 0.0f);
            prev = cur;
        }
        // Second shorter loose hanging cable tail
        glm::vec3 looseTop(hx0 + 0.44f, cy + 0.25f, hz0 + 0.18f);
        glm::vec3 looseMid(hx0 + 0.41f, cy - 0.12f, hz0 + 0.25f);
        glm::vec3 looseEnd(hx0 + 0.43f, cy - 0.38f, hz0 + 0.22f);
        pushTubeSegment(out, looseTop, looseMid, 0.009f, 5, static_cast<float>(MAT_DARK_CABLE), 0.0f);
        pushTubeSegment(out, looseMid, looseEnd, 0.009f, 5, static_cast<float>(MAT_DARK_CABLE), 0.0f);
    }
}

void buildPropGeometry(std::vector<Vertex>& out, const PropInstance& p) {
    switch (p.type) {
        case PropType::PILLAR: {
            float hx = p.scale.x * 0.5f;
            float hy = p.scale.y * 0.5f;
            float hz = p.scale.z * 0.5f;
            pushBox(out, p.position, p.yawRad, glm::vec3(0, hy, 0), glm::vec3(hx, hy, hz),
                    static_cast<float>(MAT_WALLPAPER), 0.28f, true, 0.96f);
            pushBox(out, p.position, p.yawRad, glm::vec3(0, 0.068f, 0), glm::vec3(hx + 0.024f, 0.068f, hz + 0.024f),
                    static_cast<float>(MAT_WOOD_TRIM), 0.0f, true, 0.80f);
            pushBox(out, p.position, p.yawRad, glm::vec3(0, p.scale.y - 0.045f, 0), glm::vec3(hx + 0.022f, 0.045f, hz + 0.022f),
                    static_cast<float>(MAT_WOOD_TRIM), 0.0f, true, 0.85f);
            break;
        }
        case PropType::CEILING_BEAM: {
            float hx = p.scale.x * 0.5f;
            float hy = p.scale.y * 0.5f;
            float hz = p.scale.z * 0.5f;
            // Wallpapered recessed structural soffit beam spanning corridor opening
            pushBox(out, p.position, p.yawRad, glm::vec3(0.0f), glm::vec3(hx, hy, hz),
                    static_cast<float>(MAT_WALLPAPER), 0.18f, true, 0.86f);
            // Slim wood/trim bottom lip for crisp architectural framing
            pushBox(out, p.position, p.yawRad, glm::vec3(0.0f, -hy - 0.012f, 0.0f),
                    glm::vec3(hx, 0.012f, hz + 0.014f),
                    static_cast<float>(MAT_WOOD_TRIM), 0.0f, true, 0.82f);
            break;
        }
        case PropType::RAMP_HANDRAIL: {
            float length = p.scale.x;
            float slopeAngle = p.customParam;
            float matMetal = static_cast<float>(MAT_METAL_FRAME);
            // Main sloped brushed-steel tubular handrail
            pushPipeX(out, p.position, p.yawRad, slopeAngle, length, 0.024f, 8, matMetal, 0.1f);
            // Lower mid safety bar
            glm::vec3 lowerOrigin = p.position - glm::vec3(0.0f, 0.36f, 0.0f);
            pushPipeX(out, lowerOrigin, p.yawRad, slopeAngle, length - 0.10f, 0.014f, 6, matMetal, 0.1f);
            // 4 vertical stanchion posts anchoring rail to sloped floor
            for (float frac : {-0.44f, -0.15f, 0.15f, 0.44f}) {
                float lx = frac * length;
                glm::vec3 topPt = xformSlopeY({lx, 0.0f, 0.0f}, p.position, p.yawRad, slopeAngle);
                glm::vec3 botPt = topPt - glm::vec3(0.0f, 0.92f, 0.0f);
                pushTubeSegment(out, botPt, topPt, 0.017f, 6, static_cast<float>(MAT_INDUSTRIAL_METAL), 0.0f);
            }
            break;
        }
        case PropType::FOLDING_CHAIR: {
            // Solitary institutional steel folding office chair
            float matMetal = static_cast<float>(MAT_INDUSTRIAL_METAL);
            float matPad   = static_cast<float>(MAT_FALSE_DOOR);
            // 4 tubular metal legs (slightly splayed)
            glm::vec3 flB = xformY({-0.20f, 0.0f,  0.22f}, p.position, p.yawRad);
            glm::vec3 frB = xformY({ 0.20f, 0.0f,  0.22f}, p.position, p.yawRad);
            glm::vec3 blB = xformY({-0.20f, 0.0f, -0.24f}, p.position, p.yawRad);
            glm::vec3 brB = xformY({ 0.20f, 0.0f, -0.24f}, p.position, p.yawRad);

            glm::vec3 flT = xformY({-0.19f, 0.44f,  0.17f}, p.position, p.yawRad);
            glm::vec3 frT = xformY({ 0.19f, 0.44f,  0.17f}, p.position, p.yawRad);
            glm::vec3 blT = xformY({-0.19f, 0.86f, -0.21f}, p.position, p.yawRad);
            glm::vec3 brT = xformY({ 0.19f, 0.86f, -0.21f}, p.position, p.yawRad);

            pushTubeSegment(out, flB, flT, 0.013f, 6, matMetal, 0.0f);
            pushTubeSegment(out, frB, frT, 0.013f, 6, matMetal, 0.0f);
            pushTubeSegment(out, blB, blT, 0.013f, 6, matMetal, 0.0f);
            pushTubeSegment(out, brB, brT, 0.013f, 6, matMetal, 0.0f);
            // Cross bar between front legs
            pushTubeSegment(out, glm::mix(flB, flT, 0.35f), glm::mix(frB, frT, 0.35f), 0.010f, 5, matMetal, 0.0f);
            // Seat pan
            pushBox(out, p.position, p.yawRad, {0.0f, 0.45f, -0.01f}, {0.20f, 0.018f, 0.19f}, matPad, 0.2f, false, 0.85f);
            // Backrest panel
            pushBox(out, p.position, p.yawRad, {0.0f, 0.74f, -0.20f}, {0.19f, 0.105f, 0.016f}, matPad, 0.2f, false, 0.90f);
            break;
        }
        case PropType::CARDBOARD_BOXES: {
            float matBox = static_cast<float>(MAT_CARDBOARD);
            // Lower larger soggy archive box
            pushBox(out, p.position, p.yawRad, {0.0f, 0.19f, 0.0f}, {0.25f, 0.19f, 0.22f}, matBox, 0.0f, false, 0.82f);
            // Slightly crooked upper archive box resting on top
            pushBox(out, p.position + glm::vec3(0.02f, 0.38f, -0.01f), p.yawRad + 0.22f,
                    {0.0f, 0.15f, 0.0f}, {0.21f, 0.15f, 0.19f}, matBox, 0.4f, false, 0.90f);
            break;
        }
        case PropType::WALL_OUTLET: {
            // Protruding yellowed plastic electrical outlet faceplate
            pushBox(out, p.position, p.yawRad, {0, 0, 0}, p.scale * 0.5f,
                    static_cast<float>(MAT_WALL_OUTLET), 0.0f, false, 0.95f);
            break;
        }
        case PropType::ROOM_PLAQUE: {
            // Small dark institutional room number plaque mounted beside sealed doors
            pushBox(out, p.position, p.yawRad, {0, 0, 0}, p.scale * 0.5f,
                    static_cast<float>(MAT_ROOM_PLAQUE), p.customParam, false, 0.95f);
            break;
        }
        case PropType::WET_FLOOR_SIGN: {
            float w = p.scale.x * 0.5f, h = p.scale.y, spread = p.scale.z * 0.5f;
            float topGap = 0.03f, thick = 0.018f;
            float matYellow = static_cast<float>(MAT_WET_FLOOR_SIGN);

            glm::vec3 fBL = xformY({-w, 0.0f,  spread}, p.position, p.yawRad);
            glm::vec3 fBR = xformY({ w, 0.0f,  spread}, p.position, p.yawRad);
            glm::vec3 fTR = xformY({ w * 0.85f, h,  topGap}, p.position, p.yawRad);
            glm::vec3 fTL = xformY({-w * 0.85f, h,  topGap}, p.position, p.yawRad);
            pushQuadAO(out, fBL, fBR, fTR, fTL, {0,0}, {1,0}, {1,1}, {0,1}, matYellow, 0.0f, 0.72f, 0.72f, 1.0f, 1.0f);

            glm::vec3 fiBL = xformY({-w, 0.0f,  spread - thick}, p.position, p.yawRad);
            glm::vec3 fiBR = xformY({ w, 0.0f,  spread - thick}, p.position, p.yawRad);
            glm::vec3 fiTR = xformY({ w * 0.85f, h,  topGap - thick * 0.5f}, p.position, p.yawRad);
            glm::vec3 fiTL = xformY({-w * 0.85f, h,  topGap - thick * 0.5f}, p.position, p.yawRad);
            pushQuad(out, fiBR, fiBL, fiTL, fiTR, {0,0}, {1,0}, {1,1}, {0,1}, matYellow, 1.0f, 0.65f);

            glm::vec3 bBL = xformY({ w, 0.0f, -spread}, p.position, p.yawRad);
            glm::vec3 bBR = xformY({-w, 0.0f, -spread}, p.position, p.yawRad);
            glm::vec3 bTR = xformY({-w * 0.85f, h, -topGap}, p.position, p.yawRad);
            glm::vec3 bTL = xformY({ w * 0.85f, h, -topGap}, p.position, p.yawRad);
            pushQuadAO(out, bBL, bBR, bTR, bTL, {0,0}, {1,0}, {1,1}, {0,1}, matYellow, 0.0f, 0.72f, 0.72f, 1.0f, 1.0f);

            pushBox(out, p.position, p.yawRad, glm::vec3(0, h, 0), glm::vec3(w * 0.85f, 0.025f, topGap + 0.01f),
                    matYellow, 1.0f, false, 0.95f);
            break;
        }
        case PropType::METAL_CABINET: {
            float hx = p.scale.x * 0.5f, hy = p.scale.y * 0.5f, hz = p.scale.z * 0.5f;
            float matMetal = static_cast<float>(MAT_INDUSTRIAL_METAL);
            pushBox(out, p.position, p.yawRad, glm::vec3(0, hy, 0), glm::vec3(hx, hy, hz),
                    matMetal, 0.2f, false, 0.88f);
            for (int i = 0; i < 4; ++i) {
                float dy = 0.20f + i * 0.36f;
                pushBox(out, p.position, p.yawRad, glm::vec3(0, dy, hz + 0.012f),
                        glm::vec3(hx - 0.05f, 0.145f, 0.014f), matMetal, 0.35f, false, 0.90f);
                pushBox(out, p.position, p.yawRad, glm::vec3(0, dy + 0.03f, hz + 0.032f),
                        glm::vec3(0.09f, 0.014f, 0.012f), static_cast<float>(MAT_METAL_FRAME), 0.0f, false, 0.95f);
            }
            break;
        }
        case PropType::FALSE_DOOR: {
            float w = p.scale.x * 0.5f, h = p.scale.y;
            float matFrame = static_cast<float>(MAT_WOOD_TRIM);
            float matDoor  = static_cast<float>(MAT_FALSE_DOOR);
            pushBox(out, p.position, p.yawRad, {-w - 0.04f, h * 0.5f, 0.02f}, {0.045f, h * 0.5f, 0.045f}, matFrame, 0.0f, true, 0.85f);
            pushBox(out, p.position, p.yawRad, { w + 0.04f, h * 0.5f, 0.02f}, {0.045f, h * 0.5f, 0.045f}, matFrame, 0.0f, true, 0.85f);
            pushBox(out, p.position, p.yawRad, { 0.0f,      h + 0.04f, 0.02f}, {w + 0.09f, 0.045f, 0.045f}, matFrame, 0.0f, true, 0.85f);
            pushBox(out, p.position, p.yawRad, {0.0f, h * 0.5f, 0.0f}, {w, h * 0.5f, 0.025f}, matDoor, 0.0f, false, 0.92f);
            pushBox(out, p.position, p.yawRad, {w - 0.13f, 1.02f, 0.045f}, {0.06f, 0.016f, 0.025f},
                    static_cast<float>(MAT_METAL_FRAME), 0.0f, false, 0.95f);
            break;
        }
        case PropType::GLOW_SLIT_DOOR: {
            float w = p.scale.x * 0.5f, h = p.scale.y;
            float matFrame = static_cast<float>(MAT_WOOD_TRIM);
            float matDoor  = static_cast<float>(MAT_FALSE_DOOR);
            float matSlit  = static_cast<float>(MAT_GLOW_SLIT);
            pushBox(out, p.position, p.yawRad, {-w - 0.05f, h * 0.5f, 0.03f}, {0.05f, h * 0.5f, 0.06f}, matFrame, 0.0f, true, 0.82f);
            pushBox(out, p.position, p.yawRad, { w + 0.05f, h * 0.5f, 0.03f}, {0.05f, h * 0.5f, 0.06f}, matFrame, 0.0f, true, 0.82f);
            pushBox(out, p.position, p.yawRad, { 0.0f,      h + 0.05f, 0.03f}, {w + 0.10f, 0.05f, 0.06f}, matFrame, 0.0f, true, 0.82f);
            float slitWidth = 0.065f;
            pushBox(out, p.position, p.yawRad, {-slitWidth * 0.5f, h * 0.5f, 0.02f},
                    {w - slitWidth * 0.5f, h * 0.5f, 0.025f}, matDoor, 0.5f, false, 0.88f);
            pushBox(out, p.position, p.yawRad, {w - slitWidth * 0.45f, h * 0.5f, 0.005f},
                    {slitWidth * 0.55f, h * 0.49f, 0.012f}, matSlit, 1.0f, false, 1.0f);
            pushBox(out, p.position, p.yawRad, {w - slitWidth - 0.12f, 1.02f, 0.065f}, {0.055f, 0.015f, 0.025f},
                    static_cast<float>(MAT_METAL_FRAME), 0.0f, false, 0.95f);
            break;
        }
        case PropType::EXIT_ARROW_SIGN: {
            float hx = p.scale.x * 0.5f, hy = p.scale.y * 0.5f, hz = p.scale.z * 0.5f;
            float matFrame = static_cast<float>(MAT_METAL_FRAME);
            float matFace  = static_cast<float>(MAT_EXIT_SIGN_FACE);
            pushBox(out, p.position, p.yawRad, {0, 0, 0}, {hx, hy, hz}, matFrame, 0.0f, false, 0.90f);
            pushBox(out, p.position, p.yawRad, {-hx * 0.65f, hy + 0.18f, 0}, {0.014f, 0.18f, 0.014f}, matFrame, 0.0f, false, 0.85f);
            pushBox(out, p.position, p.yawRad, { hx * 0.65f, hy + 0.18f, 0}, {0.014f, 0.18f, 0.014f}, matFrame, 0.0f, false, 0.85f);
            float fx = hx - 0.03f, fy = hy - 0.03f;
            glm::vec3 f0 = xformY({-fx, -fy,  hz + 0.004f}, p.position, p.yawRad);
            glm::vec3 f1 = xformY({ fx, -fy,  hz + 0.004f}, p.position, p.yawRad);
            glm::vec3 f2 = xformY({ fx,  fy,  hz + 0.004f}, p.position, p.yawRad);
            glm::vec3 f3 = xformY({-fx,  fy,  hz + 0.004f}, p.position, p.yawRad);
            pushQuad(out, f0, f1, f2, f3, {0,0}, {1,0}, {1,1}, {0,1}, matFace, 1.0f, 1.0f);

            glm::vec3 b0 = xformY({ fx, -fy, -hz - 0.004f}, p.position, p.yawRad);
            glm::vec3 b1 = xformY({-fx, -fy, -hz - 0.004f}, p.position, p.yawRad);
            glm::vec3 b2 = xformY({-fx,  fy, -hz - 0.004f}, p.position, p.yawRad);
            glm::vec3 b3 = xformY({ fx,  fy, -hz - 0.004f}, p.position, p.yawRad);
            pushQuad(out, b0, b1, b2, b3, {0,0}, {1,0}, {1,1}, {0,1}, matFace, 1.0f, 1.0f);
            break;
        }
        case PropType::VENT_GRILLE: {
            pushBox(out, p.position, p.yawRad, {0, 0, 0}, p.scale * 0.5f,
                    static_cast<float>(MAT_INDUSTRIAL_METAL), 0.85f, false, 0.88f);
            break;
        }
        case PropType::CONDUIT_PIPE: {
            float matMetal = static_cast<float>(MAT_INDUSTRIAL_METAL);
            pushPipeX(out, p.position, p.yawRad, 0.0f, p.scale.x, p.scale.y * 0.5f, 8, matMetal, 0.5f);
            pushBox(out, p.position, p.yawRad, {-p.scale.x * 0.35f, 0.08f, 0}, {0.04f, 0.09f, 0.06f},
                    static_cast<float>(MAT_METAL_FRAME), 0.0f, false, 0.82f);
            pushBox(out, p.position, p.yawRad, { p.scale.x * 0.35f, 0.08f, 0}, {0.04f, 0.09f, 0.06f},
                    static_cast<float>(MAT_METAL_FRAME), 0.0f, false, 0.82f);
            break;
        }
    }
}

} // namespace

MeshData GeometryBuilder::buildStaticWorld(const BackroomsWorld& world) {
    MeshData mesh;
    mesh.vertices.reserve(36000);
    auto& out = mesh.vertices;

    // -------------------------------------------------------------
    // 1. Floors, Ceilings, Ramp Thresholds, and Walls with Baked Concave Corner AO
    // -------------------------------------------------------------
    for (int gx = 0; gx < GRID_SIZE; ++gx) {
        for (int gz = 0; gz < GRID_SIZE; ++gz) {
            const Cell& cell = world.grid[gx][gz];
            if (!cell.isWalkable()) continue;

            float x0 = gx * CELL_SIZE, x1 = (gx + 1) * CELL_SIZE;
            float z0 = gz * CELL_SIZE, z1 = (gz + 1) * CELL_SIZE;

            float f00 = world.getCellCornerFloorY(gx, gz, 0, 0);
            float f10 = world.getCellCornerFloorY(gx, gz, 1, 0);
            float f01 = world.getCellCornerFloorY(gx, gz, 0, 1);
            float f11 = world.getCellCornerFloorY(gx, gz, 1, 1);

            float c00 = world.getCellCornerCeilY(gx, gz, 0, 0);
            float c10 = world.getCellCornerCeilY(gx, gz, 1, 0);
            float c01 = world.getCellCornerCeilY(gx, gz, 0, 1);
            float c11 = world.getCellCornerCeilY(gx, gz, 1, 1);

            // Check which edges of this cell are solid walls (for exact concave corner AO!)
            bool wE = !world.canTraverseEdge(gx, gz, 0); // +X
            bool wW = !world.canTraverseEdge(gx, gz, 1); // -X
            bool wS = !world.canTraverseEdge(gx, gz, 2); // +Z
            bool wN = !world.canTraverseEdge(gx, gz, 3); // -Z

            // Corner wall count -> floor & ceiling crevice AO
            auto cornerAO = [](bool wallA, bool wallB) -> float {
                int c = (wallA ? 1 : 0) + (wallB ? 1 : 0);
                if (c == 2) return 0.56f;
                if (c == 1) return 0.76f;
                return 1.0f;
            };
            float ao00 = cornerAO(wW, wN);
            float ao10 = cornerAO(wE, wN);
            float ao01 = cornerAO(wW, wS);
            float ao11 = cornerAO(wE, wS);

            float damp = cell.dampness;
            float floorExtra = cell.isRamp() ? (2.0f + damp) : damp;

            // Floor quad with smooth corner AO
            pushQuadAO(out,
                       {x0, f00, z0}, {x0, f01, z1}, {x1, f11, z1}, {x1, f10, z0},
                       {x0, z0}, {x0, z1}, {x1, z1}, {x1, z0},
                       static_cast<float>(MAT_CARPET), floorExtra,
                       ao00, ao01, ao11, ao10);

            // Hazard caution threshold strip at top & bottom of every ramp
            if (cell.type == CellType::RAMP_HIGH || cell.type == CellType::RAMP_LOW) {
                int rd = cell.rampDir;
                bool isTop = (cell.type == CellType::RAMP_HIGH);
                int edgeDir = isTop ? oppDir(rd) : rd; // Top threshold at entry edge, bottom at exit edge
                float stripW = 0.22f;
                float yOff = 0.008f;
                if (edgeDir == 3) { // -Z edge
                    pushQuad(out, {x0, f00 + yOff, z0}, {x0, f00 + yOff, z0 + stripW},
                             {x1, f10 + yOff, z0 + stripW}, {x1, f10 + yOff, z0},
                             {0, 0}, {0, 0.22f}, {CELL_SIZE, 0.22f}, {CELL_SIZE, 0},
                             static_cast<float>(MAT_HAZARD_STRIP), 0.0f, 0.92f);
                } else if (edgeDir == 2) { // +Z edge
                    pushQuad(out, {x0, f01 + yOff, z1 - stripW}, {x0, f01 + yOff, z1},
                             {x1, f11 + yOff, z1}, {x1, f11 + yOff, z1 - stripW},
                             {0, 0}, {0, 0.22f}, {CELL_SIZE, 0.22f}, {CELL_SIZE, 0},
                             static_cast<float>(MAT_HAZARD_STRIP), 0.0f, 0.92f);
                } else if (edgeDir == 1) { // -X edge
                    pushQuad(out, {x0, f00 + yOff, z0}, {x0, f01 + yOff, z1},
                             {x0 + stripW, f01 + yOff, z1}, {x0 + stripW, f00 + yOff, z0},
                             {0, 0}, {CELL_SIZE, 0}, {CELL_SIZE, 0.22f}, {0, 0.22f},
                             static_cast<float>(MAT_HAZARD_STRIP), 0.0f, 0.92f);
                } else if (edgeDir == 0) { // +X edge
                    pushQuad(out, {x1 - stripW, f10 + yOff, z0}, {x1 - stripW, f11 + yOff, z1},
                             {x1, f11 + yOff, z1}, {x1, f10 + yOff, z0},
                             {0, 0}, {CELL_SIZE, 0}, {CELL_SIZE, 0.22f}, {0, 0.22f},
                             static_cast<float>(MAT_HAZARD_STRIP), 0.0f, 0.92f);
                }
            }

            // Ceiling quad
            if (cell.hasMissingCeilingTile && !cell.isRamp()) {
                buildMissingTileCeiling(out, x0, x1, z0, z1, c00, damp, cell.hasHangingCables);
            } else {
                pushQuadAO(out,
                           {x0, c00, z0}, {x1, c10, z0}, {x1, c11, z1}, {x0, c01, z1},
                           {x0, z0}, {x1, z0}, {x1, z1}, {x0, z1},
                           static_cast<float>(MAT_CEILING_TILE), damp,
                           ao00 * 0.95f + 0.05f, ao10 * 0.95f + 0.05f, ao11 * 0.95f + 0.05f, ao01 * 0.95f + 0.05f);
            }

            // Walls with exact vertical concave corner AO + wooden baseboards + slim ceiling crown trim
            struct EdgeSpec {
                int dir;
                glm::vec3 fb, fa;
                glm::vec3 cb, ca;
                glm::vec3 inward;
                bool concaveStart; // Adjacent perpendicular wall at fb/cb?
                bool concaveEnd;   // Adjacent perpendicular wall at fa/ca?
            };
            EdgeSpec edges[4] = {
                {0, {x1, f10, z0}, {x1, f11, z1}, {x1, c10, z0}, {x1, c11, z1}, {-1, 0, 0}, wN, wS},
                {1, {x0, f01, z1}, {x0, f00, z0}, {x0, c01, z1}, {x0, c00, z0}, { 1, 0, 0}, wS, wN},
                {2, {x1, f11, z1}, {x0, f01, z1}, {x1, c11, z1}, {x0, c01, z1}, { 0, 0,-1}, wE, wW},
                {3, {x0, f00, z0}, {x1, f10, z0}, {x0, c00, z0}, {x1, c10, z0}, { 0, 0, 1}, wW, wE}
            };

            for (const auto& e : edges) {
                if (world.canTraverseEdge(gx, gz, e.dir)) continue;

                float hB = e.cb.y - e.fb.y;
                float hA = e.ca.y - e.fa.y;

                // Vertical corner AO: deep realistic crease darkening where two walls meet!
                float startAO = e.concaveStart ? 0.54f : 0.96f;
                float endAO   = e.concaveEnd   ? 0.54f : 0.96f;

                // Split wall horizontally into 3 vertical strips (0..0.22, 0.22..0.78, 0.78..1.0)
                // so the corner AO shadow hugs the vertical corner realistically without darkening the middle of the wall!
                float stops[4] = {0.0f, 0.18f, 0.82f, 1.0f};
                float aoProfile[4] = {startAO, 1.0f, 1.0f, endAO};
                for (int s = 0; s < 3; ++s) {
                    float t0 = stops[s], t1 = stops[s + 1];
                    glm::vec3 p0 = glm::mix(e.fb, e.fa, t0);
                    glm::vec3 p1 = glm::mix(e.fb, e.fa, t1);
                    glm::vec3 p2 = glm::mix(e.cb, e.ca, t1);
                    glm::vec3 p3 = glm::mix(e.cb, e.ca, t0);
                    float u0 = t0 * CELL_SIZE, u1 = t1 * CELL_SIZE;
                    float vh0 = glm::mix(hB, hA, t0);
                    float vh1 = glm::mix(hB, hA, t1);
                    float aL = aoProfile[s], aR = aoProfile[s + 1];
                    pushQuadAO(out, p0, p1, p2, p3,
                               {u0, 0.0f}, {u1, 0.0f}, {u1, vh1}, {u0, vh0},
                               static_cast<float>(MAT_WALLPAPER), damp,
                               aL * 0.82f, aR * 0.82f, aR * 0.86f, aL * 0.86f);
                }

                // Protruding 3D wooden baseboard along floor
                glm::vec3 off = e.inward * 0.026f;
                glm::vec3 bb0 = e.fb + off, bb1 = e.fa + off;
                glm::vec3 bt1 = e.fa + glm::vec3(0, 0.13f, 0) + off;
                glm::vec3 bt0 = e.fb + glm::vec3(0, 0.13f, 0) + off;
                pushQuadAO(out, bb0, bb1, bt1, bt0,
                           {0, 0}, {CELL_SIZE, 0}, {CELL_SIZE, 0.13f}, {0, 0.13f},
                           static_cast<float>(MAT_WOOD_TRIM), damp,
                           startAO * 0.72f, endAO * 0.72f, endAO * 0.90f, startAO * 0.90f);
                pushQuad(out, bt0, bt1, e.fa + glm::vec3(0, 0.13f, 0), e.fb + glm::vec3(0, 0.13f, 0),
                         {0, 0}, {CELL_SIZE, 0}, {CELL_SIZE, 0.026f}, {0, 0.026f},
                         static_cast<float>(MAT_WOOD_TRIM), damp, 0.86f);

                // Slim recessed metal/wood ceiling shadow trim along top of wall
                glm::vec3 cOff = e.inward * 0.016f;
                glm::vec3 ct0 = e.cb - glm::vec3(0, 0.042f, 0) + cOff;
                glm::vec3 ct1 = e.ca - glm::vec3(0, 0.042f, 0) + cOff;
                pushQuadAO(out, ct0, ct1, e.ca + cOff, e.cb + cOff,
                           {0, 0}, {CELL_SIZE, 0}, {CELL_SIZE, 0.042f}, {0, 0.042f},
                           static_cast<float>(MAT_METAL_FRAME), damp,
                           startAO * 0.80f, endAO * 0.80f, endAO * 0.72f, startAO * 0.72f);
            }
        }
    }

    // -------------------------------------------------------------
    // 2. Recessed 3D Metallic Frames for Flat Ceiling Fluorescent Troffers
    // -------------------------------------------------------------
    for (const auto& lf : world.lights) {
        if (lf.behavior == LightBehavior::EXIT_EMERALD || lf.behavior == LightBehavior::SLIT_CYAN)
            continue;
        if (std::fabs(lf.slopeTiltX) > 1e-4f || std::fabs(lf.slopeTiltZ) > 1e-4f)
            continue;

        bool alongX = (std::fabs(lf.axis.x) >= std::fabs(lf.axis.z));
        float yaw = alongX ? 0.0f : (PI * 0.5f);
        glm::vec3 fPos = lf.position + glm::vec3(0.0f, 0.02f, 0.0f);
        float matFrame = static_cast<float>(MAT_METAL_FRAME);
        pushBox(out, fPos, yaw, {0.0f, 0.0f,  0.305f}, {0.63f, 0.024f, 0.026f}, matFrame, 0.0f, false, 0.90f);
        pushBox(out, fPos, yaw, {0.0f, 0.0f, -0.305f}, {0.63f, 0.024f, 0.026f}, matFrame, 0.0f, false, 0.90f);
        pushBox(out, fPos, yaw, { 0.615f, 0.0f, 0.0f}, {0.026f, 0.024f, 0.28f}, matFrame, 0.0f, false, 0.90f);
        pushBox(out, fPos, yaw, {-0.615f, 0.0f, 0.0f}, {0.026f, 0.024f, 0.28f}, matFrame, 0.0f, false, 0.90f);
    }

    // -------------------------------------------------------------
    // 3. Props & Storytelling Architecture
    // -------------------------------------------------------------
    for (const auto& prop : world.props) {
        buildPropGeometry(out, prop);
    }

    return mesh;
}

MeshData GeometryBuilder::buildTrofferDiffuserUnit() {
    MeshData mesh;
    float hx = 0.59f, hz = 0.28f, y = -0.008f;
    pushQuad(mesh.vertices,
             {-hx, y, -hz}, { hx, y, -hz}, { hx, y,  hz}, {-hx, y,  hz},
             {0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f},
             0.0f, 0.0f, 1.0f);
    return mesh;
}

std::vector<DustParticle> GeometryBuilder::buildDustMotes(const BackroomsWorld& world) {
    std::vector<DustParticle> motes;
    std::mt19937 rng(world.stats.seed ^ 0x9E3779B9u);
    std::uniform_real_distribution<float> f01(0.0f, 1.0f);

    for (int gx = 0; gx < GRID_SIZE; ++gx) {
        for (int gz = 0; gz < GRID_SIZE; ++gz) {
            if (!world.grid[gx][gz].isWalkable()) continue;
            int count = world.grid[gx][gz].isLower() ? 7 : 5;
            for (int i = 0; i < count; ++i) {
                float wx = (gx + 0.12f + 0.76f * f01(rng)) * CELL_SIZE;
                float wz = (gz + 0.12f + 0.76f * f01(rng)) * CELL_SIZE;
                float fy = world.getFloorHeight(wx, wz);
                float cy = world.getCeilingHeight(wx, wz);
                float wy = fy + 0.35f + (cy - fy - 0.55f) * f01(rng);
                motes.push_back({
                    glm::vec3(wx, wy, wz),
                    f01(rng) * 6.28318f,
                    2.0f + f01(rng) * 3.0f,
                    world.grid[gx][gz].isLower() ? 0.0f : 1.0f
                });
            }
        }
    }
    return motes;
}
