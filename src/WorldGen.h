#pragma once

#include <glm/glm.hpp>
#include <vector>
#include <cstdint>
#include <string>

constexpr int GRID_SIZE = 25;
constexpr float CELL_SIZE = 3.2f;
constexpr float UPPER_FLOOR_Y = 0.0f;
constexpr float UPPER_CEIL_Y  = 3.10f;
constexpr float LOWER_FLOOR_Y = -2.20f;
constexpr float LOWER_CEIL_Y  = 0.70f;
constexpr float PLAYER_EYE_HEIGHT = 1.65f;
constexpr float PLAYER_RADIUS     = 0.38f;

// High-resolution 2D shadow occlusion grid (6x6 sub-texels per cell = 150x150)
constexpr int SHADOW_SUBDIV = 6;
constexpr int SHADOW_GRID_RES = GRID_SIZE * SHADOW_SUBDIV;

enum class CellType : uint8_t {
    SOLID = 0,
    UPPER_CORRIDOR,
    UPPER_LOBBY,
    LOWER_CORRIDOR,
    LOWER_LOBBY,
    RAMP_HIGH, // t: 0.0 -> 0.5 along rampDir (high end to mid)
    RAMP_LOW   // t: 0.5 -> 1.0 along rampDir (mid to low end)
};

// Direction indices: 0 = +X (East), 1 = -X (West), 2 = +Z (South), 3 = -Z (North)
inline int dirDX(int d) { static const int dx[4] = {1, -1, 0, 0}; return dx[d]; }
inline int dirDZ(int d) { static const int dz[4] = {0, 0, 1, -1}; return dz[d]; }
inline int oppDir(int d) { return d ^ 1; }

struct Cell {
    CellType type = CellType::SOLID;
    int rampDir = -1;
    bool visited = false;
    bool hasMissingCeilingTile = false;
    bool hasHangingCables = false;
    float dampness = 0.0f;

    bool isWalkable() const { return type != CellType::SOLID; }
    bool isRamp() const { return type == CellType::RAMP_HIGH || type == CellType::RAMP_LOW; }
    bool isLower() const { return type == CellType::LOWER_CORRIDOR || type == CellType::LOWER_LOBBY; }
    bool isUpper() const { return type == CellType::UPPER_CORRIDOR || type == CellType::UPPER_LOBBY; }
};

enum class LightBehavior : uint8_t {
    STEADY = 0,
    FLICKER,      // Gentle aging ballast dip (strictly bounded, no harsh flash)
    DEAD,         // Burned-out fluorescent troffer creating a dark pool
    EXIT_EMERALD, // Subtle dim green directional sign glow
    SLIT_CYAN     // Distant eerie cold glow from a narrow unreachable door crack
};

struct LightFixture {
    glm::vec3 position;
    glm::vec3 axis;
    glm::vec3 color;
    float intensity;
    float radius;
    float phase;
    LightBehavior behavior;
    int gx, gz;
    float slopeTiltX = 0.0f;
    float slopeTiltZ = 0.0f;
};

enum class PropType : uint8_t {
    PILLAR = 0,
    WET_FLOOR_SIGN,
    METAL_CABINET,
    FALSE_DOOR,
    GLOW_SLIT_DOOR,
    EXIT_ARROW_SIGN,
    VENT_GRILLE,
    CONDUIT_PIPE,
    FOLDING_CHAIR,    // Solitary abandoned office chair facing a corner/wall
    CARDBOARD_BOXES,  // Stacked soggy archive boxes
    WALL_OUTLET,      // Institutional electrical wall socket / switch plate
    ROOM_PLAQUE,      // Impossible room number plaque beside sealed doors (pure SDF)
    RAMP_HANDRAIL,    // Sloped industrial safety rail along ramp walls
    CEILING_BEAM      // Structural drop-ceiling bulkhead beam framing transitions
};

struct PropInstance {
    PropType type;
    glm::vec3 position;
    float yawRad;
    glm::vec3 scale;
    bool collidable;
    glm::vec2 aabbMinXZ;
    glm::vec2 aabbMaxXZ;
    float minY, maxY;
    float customParam = 0.0f; // e.g., ramp slope angle or plaque code
};

struct AABB2D {
    glm::vec2 minXZ;
    glm::vec2 maxXZ;
};

struct WorldStats {
    uint32_t seed = 0;
    int walkableCells = 0;
    int corridorCount = 0;
    int turnCount = 0;
    int branchCount = 0;
    int rampCount = 0;
    int steadyLights = 0;
    int flickerLights = 0;
    int deadLights = 0;
    int propCount = 0;
};

struct CameraShot {
    std::string name;
    std::string description;
    glm::vec3 pos;
    float yaw;
    float pitch;
};

class BackroomsWorld {
public:
    Cell grid[GRID_SIZE][GRID_SIZE];
    std::vector<LightFixture> lights;
    std::vector<PropInstance> props;
    std::vector<AABB2D> propColliders;
    std::vector<uint8_t> shadowGrid; // SHADOW_GRID_RES x SHADOW_GRID_RES (255 = open, 0 = opaque wall/pillar)

    glm::vec3 spawnPos{0.0f};
    float spawnYaw = -90.0f;
    WorldStats stats;

    void generate(uint32_t seed);

    static bool inBounds(int gx, int gz) {
        return gx >= 0 && gx < GRID_SIZE && gz >= 0 && gz < GRID_SIZE;
    }
    static glm::vec2 cellCenterXZ(int gx, int gz) {
        return glm::vec2((gx + 0.5f) * CELL_SIZE, (gz + 0.5f) * CELL_SIZE);
    }
    static void worldToGrid(float x, float z, int& gx, int& gz);

    float getFloorHeight(float x, float z) const;
    float getCeilingHeight(float x, float z) const;
    float getCellCornerFloorY(int gx, int gz, int cx, int cz) const;
    float getCellCornerCeilY(int gx, int gz, int cx, int cz) const;

    bool canTraverseEdge(int gx, int gz, int dir) const;
    glm::vec3 resolveMovement(const glm::vec3& currentPos, const glm::vec3& desiredDelta) const;
    void markVisited(float x, float z);
    std::string getZoneName(float x, float z) const;
    float estimateIllumination(const glm::vec3& pos, float timeSec) const;
    static float evaluateLightMultiplier(const LightFixture& lf, float timeSec);
    std::vector<CameraShot> buildShowcaseShots() const;

private:
    bool tryGenerateOnce(uint32_t attemptSeed);
    bool validateLayout(int spawnGX, int spawnGZ);
    void populateLightsAndProps(uint32_t seed, int spawnGX, int spawnGZ);
    void buildShadowGrid();
};
