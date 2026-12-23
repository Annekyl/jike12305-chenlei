#include "GeometryBuilder.h"
#include <cmath>
#include <algorithm>

namespace {

constexpr float PI = 3.14159265358979323846f;

void pushTri(std::vector<Vertex>& out,
             const glm::vec3& a, const glm::vec3& b, const glm::vec3& c,
             const glm::vec3& n,
             const glm::vec2& uva, const glm::vec2& uvb, const glm::vec2& uvc,
             float matId, float extra) {
    out.push_back({a, n, uva, matId, extra});
    out.push_back({b, n, uvb, matId, extra});
    out.push_back({c, n, uvc, matId, extra});
}

// Quad with counter-clockwise winding when viewed from +normal
void pushQuad(std::vector<Vertex>& out,
              const glm::vec3& p0, const glm::vec3& p1,
              const glm::vec3& p2, const glm::vec3& p3,
              const glm::vec2& uv0, const glm::vec2& uv1,
              const glm::vec2& uv2, const glm::vec2& uv3,
              float matId, float extra) {
    glm::vec3 n = glm::normalize(glm::cross(p1 - p0, p2 - p0));
    pushTri(out, p0, p1, p2, n, uv0, uv1, uv2, matId, extra);
    pushTri(out, p0, p2, p3, n, uv0, uv2, uv3, matId, extra);
}

// Local-to-world transform with Y-axis yaw rotation
glm::vec3 xformY(const glm::vec3& local, const glm::vec3& origin, float yaw) {
    float c = std::cos(yaw), s = std::sin(yaw);
    return origin + glm::vec3(local.x * c + local.z * s, local.y, -local.x * s + local.z * c);
}

// Push a box centered at localCenter with local half-extents (hx, hy, hz), rotated by yaw around origin
void pushBox(std::vector<Vertex>& out,
             const glm::vec3& origin, float yaw,
             const glm::vec3& lc, const glm::vec3& he,
             float matId, float extra, bool worldMetricUV = false) {
    glm::vec3 v[8] = {
        xformY(lc + glm::vec3(-he.x, -he.y, -he.z), origin, yaw), // 0
        xformY(lc + glm::vec3( he.x, -he.y, -he.z), origin, yaw), // 1
        xformY(lc + glm::vec3( he.x,  he.y, -he.z), origin, yaw), // 2
        xformY(lc + glm::vec3(-he.x,  he.y, -he.z), origin, yaw), // 3
        xformY(lc + glm::vec3(-he.x, -he.y,  he.z), origin, yaw), // 4
        xformY(lc + glm::vec3( he.x, -he.y,  he.z), origin, yaw), // 5
        xformY(lc + glm::vec3( he.x,  he.y,  he.z), origin, yaw), // 6
        xformY(lc + glm::vec3(-he.x,  he.y,  he.z), origin, yaw)  // 7
    };
    float sx = worldMetricUV ? he.x * 2.0f : 1.0f;
    float sy = worldMetricUV ? he.y * 2.0f : 1.0f;
    float sz = worldMetricUV ? he.z * 2.0f : 1.0f;

    // +Z front
    pushQuad(out, v[4], v[5], v[6], v[7], {0,0}, {sx,0}, {sx,sy}, {0,sy}, matId, extra);
    // -Z back
    pushQuad(out, v[1], v[0], v[3], v[2], {0,0}, {sx,0}, {sx,sy}, {0,sy}, matId, extra);
    // +X right
    pushQuad(out, v[5], v[1], v[2], v[6], {0,0}, {sz,0}, {sz,sy}, {0,sy}, matId, extra);
    // -X left
    pushQuad(out, v[0], v[4], v[7], v[3], {0,0}, {sz,0}, {sz,sy}, {0,sy}, matId, extra);
    // +Y top
    pushQuad(out, v[7], v[6], v[2], v[3], {0,0}, {sx,0}, {sx,sz}, {0,sz}, matId, extra);
    // -Y bottom
    pushQuad(out, v[0], v[1], v[5], v[4], {0,0}, {sx,0}, {sx,sz}, {0,sz}, matId, extra);
}

// Build a cylindrical pipe along local X axis of length L and radius R
void pushPipeX(std::vector<Vertex>& out,
               const glm::vec3& origin, float yaw,
               float length, float radius, int segs,
               float matId, float extra) {
    float hx = length * 0.5f;
    for (int i = 0; i < segs; ++i) {
        float a0 = (2.0f * PI * i) / segs;
        float a1 = (2.0f * PI * (i + 1)) / segs;
        glm::vec3 p0 = xformY(glm::vec3(-hx, std::cos(a0) * radius, std::sin(a0) * radius), origin, yaw);
        glm::vec3 p1 = xformY(glm::vec3( hx, std::cos(a0) * radius, std::sin(a0) * radius), origin, yaw);
        glm::vec3 p2 = xformY(glm::vec3( hx, std::cos(a1) * radius, std::sin(a1) * radius), origin, yaw);
        glm::vec3 p3 = xformY(glm::vec3(-hx, std::cos(a1) * radius, std::sin(a1) * radius), origin, yaw);
        float u0 = static_cast<float>(i) / segs;
        float u1 = static_cast<float>(i + 1) / segs;
        pushQuad(out, p0, p1, p2, p3, {0, u0}, {length, u0}, {length, u1}, {0, u1}, matId, extra);
    }
}

void buildMissingTileCeiling(std::vector<Vertex>& out,
                             float x0, float x1, float z0, float z1,
                             float cy, float damp) {
    // Opening rectangle slightly off-center (classic 0.64m x 0.64m acoustic tile bay)
    float hx0 = x0 + 0.55f;
    float hx1 = hx0 + 0.64f;
    float hz0 = z0 + 0.55f;
    float hz1 = hz0 + 0.64f;

    auto addFlatCeilStrip = [&](float ax0, float ax1, float az0, float az1) {
        // Normal facing down (-Y): winding p0(ax0,az0), p1(ax1,az0), p2(ax1,az1), p3(ax0,az1)
        glm::vec3 p0(ax0, cy, az0);
        glm::vec3 p1(ax1, cy, az0);
        glm::vec3 p2(ax1, cy, az1);
        glm::vec3 p3(ax0, cy, az1);
        pushQuad(out, p0, p1, p2, p3,
                 {ax0, az0}, {ax1, az0}, {ax1, az1}, {ax0, az1},
                 static_cast<float>(MAT_CEILING_TILE), damp);
    };

    // 4 surrounding strips
    addFlatCeilStrip(x0, x1, z0, hz0);
    addFlatCeilStrip(x0, x1, hz1, z1);
    addFlatCeilStrip(x0, hx0, hz0, hz1);
    addFlatCeilStrip(hx1, x1, hz0, hz1);

    // Recessed dark plenum box above the missing tile (height 0.55m)
    float topY = cy + 0.55f;
    float matVoid = static_cast<float>(MAT_PLENUM_VOID);

    // Plenum top cap (facing down)
    pushQuad(out, {hx0, topY, hz0}, {hx1, topY, hz0}, {hx1, topY, hz1}, {hx0, topY, hz1},
             {0,0}, {1,0}, {1,1}, {0,1}, matVoid, damp);
    // 4 inner walls facing inward into hole
    pushQuad(out, {hx0, cy, hz0}, {hx1, cy, hz0}, {hx1, topY, hz0}, {hx0, topY, hz0},
             {0,0}, {1,0}, {1,1}, {0,1}, matVoid, damp);
    pushQuad(out, {hx1, cy, hz1}, {hx0, cy, hz1}, {hx0, topY, hz1}, {hx1, topY, hz1},
             {0,0}, {1,0}, {1,1}, {0,1}, matVoid, damp);
    pushQuad(out, {hx0, cy, hz1}, {hx0, cy, hz0}, {hx0, topY, hz0}, {hx0, topY, hz1},
             {0,0}, {1,0}, {1,1}, {0,1}, matVoid, damp);
    pushQuad(out, {hx1, cy, hz0}, {hx1, cy, hz1}, {hx1, topY, hz1}, {hx1, topY, hz0},
             {0,0}, {1,0}, {1,1}, {0,1}, matVoid, damp);

    // Slightly shifted/tilted displaced ceiling tile resting inside the plenum lip
    glm::vec3 tOrigin((hx0 + hx1) * 0.5f + 0.14f, cy + 0.14f, (hz0 + hz1) * 0.5f - 0.08f);
    pushBox(out, tOrigin, 0.24f, glm::vec3(0.0f), glm::vec3(0.28f, 0.015f, 0.26f),
            static_cast<float>(MAT_CEILING_TILE), damp + 0.3f, true);
}

void buildPropGeometry(std::vector<Vertex>& out, const PropInstance& p) {
    switch (p.type) {
        case PropType::PILLAR: {
            float hx = p.scale.x * 0.5f;
            float hy = p.scale.y * 0.5f;
            float hz = p.scale.z * 0.5f;
            // Wallpapered main shaft
            pushBox(out, p.position, p.yawRad, glm::vec3(0, hy, 0), glm::vec3(hx, hy, hz),
                    static_cast<float>(MAT_WALLPAPER), 0.25f, true);
            // Wooden baseboard collar
            pushBox(out, p.position, p.yawRad, glm::vec3(0, 0.065f, 0), glm::vec3(hx + 0.02f, 0.065f, hz + 0.02f),
                    static_cast<float>(MAT_WOOD_TRIM), 0.0f, true);
            // Ceiling trim collar
            pushBox(out, p.position, p.yawRad, glm::vec3(0, p.scale.y - 0.04f, 0), glm::vec3(hx + 0.018f, 0.04f, hz + 0.018f),
                    static_cast<float>(MAT_WOOD_TRIM), 0.0f, true);
            break;
        }
        case PropType::WET_FLOOR_SIGN: {
            // Classic yellow folding A-frame caution sign
            float w = p.scale.x * 0.5f;
            float h = p.scale.y;
            float spread = p.scale.z * 0.5f;
            float topGap = 0.03f;
            float thick = 0.018f;
            float matYellow = static_cast<float>(MAT_WET_FLOOR_SIGN);

            // Front angled board (+Z side)
            glm::vec3 fBL = xformY({-w, 0.0f,  spread}, p.position, p.yawRad);
            glm::vec3 fBR = xformY({ w, 0.0f,  spread}, p.position, p.yawRad);
            glm::vec3 fTR = xformY({ w * 0.85f, h,  topGap}, p.position, p.yawRad);
            glm::vec3 fTL = xformY({-w * 0.85f, h,  topGap}, p.position, p.yawRad);
            pushQuad(out, fBL, fBR, fTR, fTL, {0,0}, {1,0}, {1,1}, {0,1}, matYellow, 0.0f);
            // Inner face of front board
            glm::vec3 fiBL = xformY({-w, 0.0f,  spread - thick}, p.position, p.yawRad);
            glm::vec3 fiBR = xformY({ w, 0.0f,  spread - thick}, p.position, p.yawRad);
            glm::vec3 fiTR = xformY({ w * 0.85f, h,  topGap - thick * 0.5f}, p.position, p.yawRad);
            glm::vec3 fiTL = xformY({-w * 0.85f, h,  topGap - thick * 0.5f}, p.position, p.yawRad);
            pushQuad(out, fiBR, fiBL, fiTL, fiTR, {0,0}, {1,0}, {1,1}, {0,1}, matYellow, 1.0f);

            // Back angled board (-Z side)
            glm::vec3 bBL = xformY({ w, 0.0f, -spread}, p.position, p.yawRad);
            glm::vec3 bBR = xformY({-w, 0.0f, -spread}, p.position, p.yawRad);
            glm::vec3 bTR = xformY({-w * 0.85f, h, -topGap}, p.position, p.yawRad);
            glm::vec3 bTL = xformY({ w * 0.85f, h, -topGap}, p.position, p.yawRad);
            pushQuad(out, bBL, bBR, bTR, bTL, {0,0}, {1,0}, {1,1}, {0,1}, matYellow, 0.0f);

            // Top hinge bridge
            pushBox(out, p.position, p.yawRad, glm::vec3(0, h, 0), glm::vec3(w * 0.85f, 0.025f, topGap + 0.01f),
                    matYellow, 1.0f, false);
            break;
        }
        case PropType::METAL_CABINET: {
            float hx = p.scale.x * 0.5f;
            float hy = p.scale.y * 0.5f;
            float hz = p.scale.z * 0.5f;
            float matMetal = static_cast<float>(MAT_INDUSTRIAL_METAL);
            // Main body (extra = 0.2 -> cabinet texture mode)
            pushBox(out, p.position, p.yawRad, glm::vec3(0, hy, 0), glm::vec3(hx, hy, hz),
                    matMetal, 0.2f, false);
            // 4 protruding drawer fronts + thin handle bars on +Z side
            for (int i = 0; i < 4; ++i) {
                float dy = 0.20f + i * 0.36f;
                pushBox(out, p.position, p.yawRad, glm::vec3(0, dy, hz + 0.012f),
                        glm::vec3(hx - 0.05f, 0.145f, 0.014f), matMetal, 0.35f, false);
                pushBox(out, p.position, p.yawRad, glm::vec3(0, dy + 0.03f, hz + 0.032f),
                        glm::vec3(0.09f, 0.014f, 0.012f), static_cast<float>(MAT_METAL_FRAME), 0.0f, false);
            }
            break;
        }
        case PropType::FALSE_DOOR: {
            float w = p.scale.x * 0.5f;
            float h = p.scale.y;
            float matFrame = static_cast<float>(MAT_WOOD_TRIM);
            float matDoor  = static_cast<float>(MAT_FALSE_DOOR);
            // Left, right, top wooden door jambs protruding slightly (+Z faces corridor)
            pushBox(out, p.position, p.yawRad, {-w - 0.04f, h * 0.5f, 0.02f}, {0.045f, h * 0.5f, 0.045f}, matFrame, 0.0f, true);
            pushBox(out, p.position, p.yawRad, { w + 0.04f, h * 0.5f, 0.02f}, {0.045f, h * 0.5f, 0.045f}, matFrame, 0.0f, true);
            pushBox(out, p.position, p.yawRad, { 0.0f,      h + 0.04f, 0.02f}, {w + 0.09f, 0.045f, 0.045f}, matFrame, 0.0f, true);
            // Sealed institutional door leaf
            pushBox(out, p.position, p.yawRad, {0.0f, h * 0.5f, 0.0f}, {w, h * 0.5f, 0.025f}, matDoor, 0.0f, false);
            // Metallic door handle
            pushBox(out, p.position, p.yawRad, {w - 0.13f, 1.02f, 0.045f}, {0.06f, 0.016f, 0.025f},
                    static_cast<float>(MAT_METAL_FRAME), 0.0f, false);
            break;
        }
        case PropType::GLOW_SLIT_DOOR: {
            float w = p.scale.x * 0.5f;
            float h = p.scale.y;
            float matFrame = static_cast<float>(MAT_WOOD_TRIM);
            float matDoor  = static_cast<float>(MAT_FALSE_DOOR);
            float matSlit  = static_cast<float>(MAT_GLOW_SLIT);
            // Heavy frame
            pushBox(out, p.position, p.yawRad, {-w - 0.05f, h * 0.5f, 0.03f}, {0.05f, h * 0.5f, 0.06f}, matFrame, 0.0f, true);
            pushBox(out, p.position, p.yawRad, { w + 0.05f, h * 0.5f, 0.03f}, {0.05f, h * 0.5f, 0.06f}, matFrame, 0.0f, true);
            pushBox(out, p.position, p.yawRad, { 0.0f,      h + 0.05f, 0.03f}, {w + 0.10f, 0.05f, 0.06f}, matFrame, 0.0f, true);
            // Dark door leaf shifted left slightly to expose a razor-thin vertical glowing crack on the right edge!
            float slitWidth = 0.065f;
            pushBox(out, p.position, p.yawRad, {-slitWidth * 0.5f, h * 0.5f, 0.02f},
                    {w - slitWidth * 0.5f, h * 0.5f, 0.025f}, matDoor, 0.5f, false);
            // Glowing vertical cyan-white slit recessed behind the ajar edge
            pushBox(out, p.position, p.yawRad, {w - slitWidth * 0.45f, h * 0.5f, 0.005f},
                    {slitWidth * 0.55f, h * 0.49f, 0.012f}, matSlit, 1.0f, false);
            // Handle
            pushBox(out, p.position, p.yawRad, {w - slitWidth - 0.12f, 1.02f, 0.065f}, {0.055f, 0.015f, 0.025f},
                    static_cast<float>(MAT_METAL_FRAME), 0.0f, false);
            break;
        }
        case PropType::EXIT_ARROW_SIGN: {
            float hx = p.scale.x * 0.5f;
            float hy = p.scale.y * 0.5f;
            float hz = p.scale.z * 0.5f;
            float matFrame = static_cast<float>(MAT_METAL_FRAME);
            float matFace  = static_cast<float>(MAT_EXIT_SIGN_FACE);
            // Metal box housing
            pushBox(out, p.position, p.yawRad, {0, 0, 0}, {hx, hy, hz}, matFrame, 0.0f, false);
            // Two suspension rods up to the ceiling
            pushBox(out, p.position, p.yawRad, {-hx * 0.65f, hy + 0.18f, 0}, {0.014f, 0.18f, 0.014f}, matFrame, 0.0f, false);
            pushBox(out, p.position, p.yawRad, { hx * 0.65f, hy + 0.18f, 0}, {0.014f, 0.18f, 0.014f}, matFrame, 0.0f, false);
            // Front (+Z) & Back (-Z) glowing emerald procedural arrow faces
            float fx = hx - 0.03f, fy = hy - 0.03f;
            glm::vec3 f0 = xformY({-fx, -fy,  hz + 0.004f}, p.position, p.yawRad);
            glm::vec3 f1 = xformY({ fx, -fy,  hz + 0.004f}, p.position, p.yawRad);
            glm::vec3 f2 = xformY({ fx,  fy,  hz + 0.004f}, p.position, p.yawRad);
            glm::vec3 f3 = xformY({-fx,  fy,  hz + 0.004f}, p.position, p.yawRad);
            pushQuad(out, f0, f1, f2, f3, {0,0}, {1,0}, {1,1}, {0,1}, matFace, 1.0f);

            glm::vec3 b0 = xformY({ fx, -fy, -hz - 0.004f}, p.position, p.yawRad);
            glm::vec3 b1 = xformY({-fx, -fy, -hz - 0.004f}, p.position, p.yawRad);
            glm::vec3 b2 = xformY({-fx,  fy, -hz - 0.004f}, p.position, p.yawRad);
            glm::vec3 b3 = xformY({ fx,  fy, -hz - 0.004f}, p.position, p.yawRad);
            pushQuad(out, b0, b1, b2, b3, {0,0}, {1,0}, {1,1}, {0,1}, matFace, 1.0f);
            break;
        }
        case PropType::VENT_GRILLE: {
            float hx = p.scale.x * 0.5f;
            float hy = p.scale.y * 0.5f;
            float hz = p.scale.z * 0.5f;
            // extra = 0.85 tells shader to draw louvered ventilation grille slats
            pushBox(out, p.position, p.yawRad, {0, 0, 0}, {hx, hy, hz},
                    static_cast<float>(MAT_INDUSTRIAL_METAL), 0.85f, false);
            break;
        }
        case PropType::CONDUIT_PIPE: {
            float matMetal = static_cast<float>(MAT_INDUSTRIAL_METAL);
            pushPipeX(out, p.position, p.yawRad, p.scale.x, p.scale.y * 0.5f, 8, matMetal, 0.5f);
            // Two pipe ceiling brackets
            pushBox(out, p.position, p.yawRad, {-p.scale.x * 0.35f, 0.08f, 0}, {0.04f, 0.09f, 0.06f},
                    static_cast<float>(MAT_METAL_FRAME), 0.0f, false);
            pushBox(out, p.position, p.yawRad, { p.scale.x * 0.35f, 0.08f, 0}, {0.04f, 0.09f, 0.06f},
                    static_cast<float>(MAT_METAL_FRAME), 0.0f, false);
            break;
        }
    }
}

} // namespace

MeshData GeometryBuilder::buildStaticWorld(const BackroomsWorld& world) {
    MeshData mesh;
    mesh.vertices.reserve(24000);
    auto& out = mesh.vertices;

    // -------------------------------------------------------------
    // 1. Floors, Ceilings, and Watertight Walls for every walkable cell
    // -------------------------------------------------------------
    for (int gx = 0; gx < GRID_SIZE; ++gx) {
        for (int gz = 0; gz < GRID_SIZE; ++gz) {
            const Cell& cell = world.grid[gx][gz];
            if (!cell.isWalkable()) continue;

            float x0 = gx * CELL_SIZE;
            float x1 = (gx + 1) * CELL_SIZE;
            float z0 = gz * CELL_SIZE;
            float z1 = (gz + 1) * CELL_SIZE;

            float f00 = world.getCellCornerFloorY(gx, gz, 0, 0);
            float f10 = world.getCellCornerFloorY(gx, gz, 1, 0);
            float f01 = world.getCellCornerFloorY(gx, gz, 0, 1);
            float f11 = world.getCellCornerFloorY(gx, gz, 1, 1);

            float c00 = world.getCellCornerCeilY(gx, gz, 0, 0);
            float c10 = world.getCellCornerCeilY(gx, gz, 1, 0);
            float c01 = world.getCellCornerCeilY(gx, gz, 0, 1);
            float c11 = world.getCellCornerCeilY(gx, gz, 1, 1);

            float damp = cell.dampness;
            // Encode ramp flag slightly in extra for floor anti-slip grip strips (> 1.5 => ramp)
            float floorExtra = cell.isRamp() ? (2.0f + damp) : damp;

            // Floor quad (normal faces +Y): (x0,z0) -> (x0,z1) -> (x1,z1) -> (x1,z0)
            pushQuad(out,
                     {x0, f00, z0}, {x0, f01, z1}, {x1, f11, z1}, {x1, f10, z0},
                     {x0, z0}, {x0, z1}, {x1, z1}, {x1, z0},
                     static_cast<float>(MAT_CARPET), floorExtra);

            // Ceiling quad (normal faces -Y)
            if (cell.hasMissingCeilingTile && !cell.isRamp()) {
                buildMissingTileCeiling(out, x0, x1, z0, z1, c00, damp);
            } else {
                pushQuad(out,
                         {x0, c00, z0}, {x1, c10, z0}, {x1, c11, z1}, {x0, c01, z1},
                         {x0, z0}, {x1, z0}, {x1, z1}, {x0, z1},
                         static_cast<float>(MAT_CEILING_TILE), damp);
            }

            // Build solid wall on any non-traversable edge
            // Winding order (fb -> fa -> ca -> cb) chosen so cross(fa-fb, ca-fb) points INWARD into the walkable cell!
            struct EdgeSpec {
                int dir;
                glm::vec3 fb, fa; // floor endpoints (tangent = fa - fb)
                glm::vec3 cb, ca; // ceiling endpoints
                glm::vec3 inward;
            };
            EdgeSpec edges[4] = {
                // dir 0: +X wall (x = x1), inward normal = -X
                {0, {x1, f10, z0}, {x1, f11, z1}, {x1, c10, z0}, {x1, c11, z1}, {-1, 0, 0}},
                // dir 1: -X wall (x = x0), inward normal = +X
                {1, {x0, f01, z1}, {x0, f00, z0}, {x0, c01, z1}, {x0, c00, z0}, { 1, 0, 0}},
                // dir 2: +Z wall (z = z1), inward normal = -Z
                {2, {x1, f11, z1}, {x0, f01, z1}, {x1, c11, z1}, {x0, c01, z1}, { 0, 0,-1}},
                // dir 3: -Z wall (z = z0), inward normal = +Z
                {3, {x0, f00, z0}, {x1, f10, z0}, {x0, c00, z0}, {x1, c10, z0}, { 0, 0, 1}}
            };

            for (const auto& e : edges) {
                if (world.canTraverseEdge(gx, gz, e.dir)) continue;

                float hB = e.cb.y - e.fb.y;
                float hA = e.ca.y - e.fa.y;
                // Keep vertical wallpaper UV relative to local floor so stripes & baseboards follow slopes cleanly
                pushQuad(out, e.fb, e.fa, e.ca, e.cb,
                         {0.0f, 0.0f}, {CELL_SIZE, 0.0f}, {CELL_SIZE, hA}, {0.0f, hB},
                         static_cast<float>(MAT_WALLPAPER), damp);

                // Protruding 3D wooden baseboard along wall bottom (0.13m high, 0.025m proud)
                glm::vec3 off = e.inward * 0.025f;
                glm::vec3 bb0 = e.fb + off;
                glm::vec3 bb1 = e.fa + off;
                glm::vec3 bt1 = e.fa + glm::vec3(0, 0.13f, 0) + off;
                glm::vec3 bt0 = e.fb + glm::vec3(0, 0.13f, 0) + off;
                pushQuad(out, bb0, bb1, bt1, bt0,
                         {0, 0}, {CELL_SIZE, 0}, {CELL_SIZE, 0.13f}, {0, 0.13f},
                         static_cast<float>(MAT_WOOD_TRIM), damp);
                // Top ledge of baseboard (normal points +Y)
                pushQuad(out, bt0, bt1, e.fa + glm::vec3(0, 0.13f, 0), e.fb + glm::vec3(0, 0.13f, 0),
                         {0, 0}, {CELL_SIZE, 0}, {CELL_SIZE, 0.025f}, {0, 0.025f},
                         static_cast<float>(MAT_WOOD_TRIM), damp);
            }
        }
    }

    // -------------------------------------------------------------
    // 2. Recessed 3D Metallic Frames for Ceiling Fluorescent Troffers
    // -------------------------------------------------------------
    for (const auto& lf : world.lights) {
        if (lf.behavior == LightBehavior::EXIT_EMERALD || lf.behavior == LightBehavior::SLIT_CYAN)
            continue;
        // Skip static flat frame on sloped ramps so diffuser sits cleanly flush with sloped ceiling
        if (std::fabs(lf.slopeTiltX) > 1e-4f || std::fabs(lf.slopeTiltZ) > 1e-4f)
            continue;

        bool alongX = (std::fabs(lf.axis.x) >= std::fabs(lf.axis.z));
        float yaw = alongX ? 0.0f : (PI * 0.5f);
        glm::vec3 fPos = lf.position + glm::vec3(0.0f, 0.02f, 0.0f);
        float matFrame = static_cast<float>(MAT_METAL_FRAME);
        // Outer perimeter rails around the 1.20m x 0.58m diffuser panel
        pushBox(out, fPos, yaw, {0.0f, 0.0f,  0.305f}, {0.63f, 0.022f, 0.025f}, matFrame, 0.0f, false);
        pushBox(out, fPos, yaw, {0.0f, 0.0f, -0.305f}, {0.63f, 0.022f, 0.025f}, matFrame, 0.0f, false);
        pushBox(out, fPos, yaw, { 0.615f, 0.0f, 0.0f}, {0.025f, 0.022f, 0.28f}, matFrame, 0.0f, false);
        pushBox(out, fPos, yaw, {-0.615f, 0.0f, 0.0f}, {0.025f, 0.022f, 0.28f}, matFrame, 0.0f, false);
    }

    // -------------------------------------------------------------
    // 3. Low-Horror Architectural & Storytelling Props
    // -------------------------------------------------------------
    for (const auto& prop : world.props) {
        buildPropGeometry(out, prop);
    }

    return mesh;
}

MeshData GeometryBuilder::buildTrofferDiffuserUnit() {
    MeshData mesh;
    // Unit diffuser panel lying in XZ plane, facing downward (-Y), size 1.18m x 0.56m
    float hx = 0.59f;
    float hz = 0.28f;
    float y  = -0.008f;
    pushQuad(mesh.vertices,
             {-hx, y, -hz}, { hx, y, -hz}, { hx, y,  hz}, {-hx, y,  hz},
             {0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f},
             0.0f, 0.0f);
    return mesh;
}
