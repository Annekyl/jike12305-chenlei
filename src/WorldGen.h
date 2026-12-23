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
    int rampDir = -1; // 0..3 for ramp cells (direction descending from upper to lower)
    bool visited = false;
    bool hasMissingCeilingTile = false;
    float dampness = 0.0f; // 0..1 extra dampness factor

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
    glm::vec3 position;     // World center of the light fixture
    glm::vec3 axis;         // Half-extent vector along the fluorescent tube for area-light shading
    glm::vec3 color;        // Base RGB color
    float intensity;        // Base luminous intensity
    float radius;           // Effective attenuation range hint
    float phase;            // Deterministic random phase for subtle ballast instability
    LightBehavior behavior;
    int gx, gz;
    float slopeTiltX = 0.0f; // Tilt for fixtures mounted on ramp ceilings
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
    CONDUIT_PIPE
};

struct PropInstance {
    PropType type;
    glm::vec3 position;  // Base/anchor world position
    float yawRad;        // Orientation in radians
    glm::vec3 scale;     // Dimensions
    bool collidable;
    glm::vec2 aabbMinXZ; // World XZ collision bounds if collidable
    glm::vec2 aabbMaxXZ;
    float minY, maxY;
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

    glm::vec3 spawnPos{0.0f};
    float spawnYaw = -90.0f;
    WorldStats stats;

    // Generate a brand-new random (or seeded) connected Backrooms layout
    void generate(uint32_t seed);

    // Coordinate helpers
    static bool inBounds(int gx, int gz) {
        return gx >= 0 && gx < GRID_SIZE && gz >= 0 && gz < GRID_SIZE;
    }
    static glm::vec2 cellCenterXZ(int gx, int gz) {
        return glm::vec2((gx + 0.5f) * CELL_SIZE, (gz + 0.5f) * CELL_SIZE);
    }
    static void worldToGrid(float x, float z, int& gx, int& gz);

    // Exact watertight height queries at any world (x, z)
    float getFloorHeight(float x, float z) const;
    float getCeilingHeight(float x, float z) const;

    // Corner height queries for cell (gx, gz): corner (cx, cz) in {0, 1}x{0, 1}
    float getCellCornerFloorY(int gx, int gz, int cx, int cz) const;
    float getCellCornerCeilY(int gx, int gz, int cx, int cz) const;

    // True iff the shared edge between (gx, gz) and (gx+dx, gz+dz) is open and height-matched
    bool canTraverseEdge(int gx, int gz, int dir) const;

    // Resolve player movement with wall + ramp-side + prop sliding collision
    glm::vec3 resolveMovement(const glm::vec3& currentPos, const glm::vec3& desiredDelta) const;

    // Mark player's current cell (and immediate neighbors) as visited for minimap
    void markVisited(float x, float z);

    // Human-readable zone name for HUD/title bar
    std::string getZoneName(float x, float z) const;

    // Compute approximate illumination at a world position (for subtle low-light vignette tension)
    float estimateIllumination(const glm::vec3& pos, float timeSec) const;

    // Evaluate a fixture's dynamic brightness multiplier at timeSec (no sudden full-screen flashes)
    static float evaluateLightMultiplier(const LightFixture& lf, float timeSec);

    // Suggest interesting camera viewpoints in the generated world (for automated showcase / screenshots)
    std::vector<CameraShot> buildShowcaseShots() const;

private:
    bool tryGenerateOnce(uint32_t attemptSeed);
    bool validateLayout(int spawnGX, int spawnGZ);
    void populateLightsAndProps(uint32_t seed, int spawnGX, int spawnGZ);
};
