#include "WorldGen.h"

#include <random>
#include <queue>
#include <cmath>
#include <algorithm>
#include <iostream>

namespace {

inline float clampf(float v, float lo, float hi) {
    return std::max(lo, std::min(hi, v));
}

// Push circle (cx, cz, r) out of 2D AABB [minX, maxX] x [minZ, maxZ]
void pushOutOfAABB(float& cx, float& cz, float r, float minX, float maxX, float minZ, float maxZ) {
    float closestX = clampf(cx, minX, maxX);
    float closestZ = clampf(cz, minZ, maxZ);
    float dx = cx - closestX;
    float dz = cz - closestZ;
    float distSq = dx * dx + dz * dz;
    if (distSq < r * r) {
        if (distSq > 1e-8f) {
            float dist = std::sqrt(distSq);
            float push = r - dist;
            cx += (dx / dist) * push;
            cz += (dz / dist) * push;
        } else {
            // Center is inside box; push along shallowest axis
            float dLeft  = cx - minX;
            float dRight = maxX - cx;
            float dTop   = cz - minZ;
            float dBot   = maxZ - cz;
            float m = std::min({dLeft, dRight, dTop, dBot});
            if (m == dLeft)       cx = minX - r;
            else if (m == dRight) cx = maxX + r;
            else if (m == dTop)   cz = minZ - r;
            else                  cz = maxZ + r;
        }
    }
}

} // namespace

void BackroomsWorld::worldToGrid(float x, float z, int& gx, int& gz) {
    gx = static_cast<int>(std::floor(x / CELL_SIZE));
    gz = static_cast<int>(std::floor(z / CELL_SIZE));
}

float BackroomsWorld::getCellCornerFloorY(int gx, int gz, int cx, int cz) const {
    if (!inBounds(gx, gz)) return UPPER_FLOOR_Y;
    const Cell& c = grid[gx][gz];
    if (c.isUpper()) return UPPER_FLOOR_Y;
    if (c.isLower()) return LOWER_FLOOR_Y;
    if (c.isRamp()) {
        float tLocal = 0.0f;
        switch (c.rampDir) {
            case 0: tLocal = static_cast<float>(cx); break;         // +X
            case 1: tLocal = static_cast<float>(1 - cx); break;     // -X
            case 2: tLocal = static_cast<float>(cz); break;         // +Z
            case 3: tLocal = static_cast<float>(1 - cz); break;     // -Z
            default: tLocal = 0.0f; break;
        }
        float t = (c.type == CellType::RAMP_HIGH) ? (0.5f * tLocal) : (0.5f + 0.5f * tLocal);
        return UPPER_FLOOR_Y + (LOWER_FLOOR_Y - UPPER_FLOOR_Y) * t;
    }
    return UPPER_FLOOR_Y;
}

float BackroomsWorld::getCellCornerCeilY(int gx, int gz, int cx, int cz) const {
    if (!inBounds(gx, gz)) return UPPER_CEIL_Y;
    const Cell& c = grid[gx][gz];
    if (c.isUpper()) return UPPER_CEIL_Y;
    if (c.isLower()) return LOWER_CEIL_Y;
    if (c.isRamp()) {
        float tLocal = 0.0f;
        switch (c.rampDir) {
            case 0: tLocal = static_cast<float>(cx); break;
            case 1: tLocal = static_cast<float>(1 - cx); break;
            case 2: tLocal = static_cast<float>(cz); break;
            case 3: tLocal = static_cast<float>(1 - cz); break;
            default: tLocal = 0.0f; break;
        }
        float t = (c.type == CellType::RAMP_HIGH) ? (0.5f * tLocal) : (0.5f + 0.5f * tLocal);
        return UPPER_CEIL_Y + (LOWER_CEIL_Y - UPPER_CEIL_Y) * t;
    }
    return UPPER_CEIL_Y;
}

float BackroomsWorld::getFloorHeight(float x, float z) const {
    int gx, gz;
    worldToGrid(x, z, gx, gz);
    if (!inBounds(gx, gz)) return UPPER_FLOOR_Y;
    const Cell& c = grid[gx][gz];
    if (c.isUpper()) return UPPER_FLOOR_Y;
    if (c.isLower()) return LOWER_FLOOR_Y;
    if (c.isRamp()) {
        float lx = clampf((x - gx * CELL_SIZE) / CELL_SIZE, 0.0f, 1.0f);
        float lz = clampf((z - gz * CELL_SIZE) / CELL_SIZE, 0.0f, 1.0f);
        float tLocal = 0.0f;
        switch (c.rampDir) {
            case 0: tLocal = lx; break;
            case 1: tLocal = 1.0f - lx; break;
            case 2: tLocal = lz; break;
            case 3: tLocal = 1.0f - lz; break;
            default: break;
        }
        float t = (c.type == CellType::RAMP_HIGH) ? (0.5f * tLocal) : (0.5f + 0.5f * tLocal);
        return UPPER_FLOOR_Y + (LOWER_FLOOR_Y - UPPER_FLOOR_Y) * t;
    }
    return UPPER_FLOOR_Y;
}

float BackroomsWorld::getCeilingHeight(float x, float z) const {
    int gx, gz;
    worldToGrid(x, z, gx, gz);
    if (!inBounds(gx, gz)) return UPPER_CEIL_Y;
    const Cell& c = grid[gx][gz];
    if (c.isUpper()) return UPPER_CEIL_Y;
    if (c.isLower()) return LOWER_CEIL_Y;
    if (c.isRamp()) {
        float lx = clampf((x - gx * CELL_SIZE) / CELL_SIZE, 0.0f, 1.0f);
        float lz = clampf((z - gz * CELL_SIZE) / CELL_SIZE, 0.0f, 1.0f);
        float tLocal = 0.0f;
        switch (c.rampDir) {
            case 0: tLocal = lx; break;
            case 1: tLocal = 1.0f - lx; break;
            case 2: tLocal = lz; break;
            case 3: tLocal = 1.0f - lz; break;
            default: break;
        }
        float t = (c.type == CellType::RAMP_HIGH) ? (0.5f * tLocal) : (0.5f + 0.5f * tLocal);
        return UPPER_CEIL_Y + (LOWER_CEIL_Y - UPPER_CEIL_Y) * t;
    }
    return UPPER_CEIL_Y;
}

bool BackroomsWorld::canTraverseEdge(int gx, int gz, int dir) const {
    if (!inBounds(gx, gz)) return false;
    int nx = gx + dirDX(dir);
    int nz = gz + dirDZ(dir);
    if (!inBounds(nx, nz)) return false;

    const Cell& a = grid[gx][gz];
    const Cell& b = grid[nx][nz];
    if (!a.isWalkable() || !b.isWalkable()) return false;

    // Ramps can ONLY be entered/exited along their ramp axis
    if (a.isRamp() && dir != a.rampDir && dir != oppDir(a.rampDir)) return false;
    if (b.isRamp() && dir != b.rampDir && dir != oppDir(b.rampDir)) return false;

    // Verify exact height match at both corners of the shared edge
    int ac1x, ac1z, ac2x, ac2z;
    int bc1x, bc1z, bc2x, bc2z;
    if (dir == 0) { // +X edge of A meets -X edge of B
        ac1x = 1; ac1z = 0; ac2x = 1; ac2z = 1;
        bc1x = 0; bc1z = 0; bc2x = 0; bc2z = 1;
    } else if (dir == 1) { // -X edge of A meets +X edge of B
        ac1x = 0; ac1z = 0; ac2x = 0; ac2z = 1;
        bc1x = 1; bc1z = 0; bc2x = 1; bc2z = 1;
    } else if (dir == 2) { // +Z edge of A meets -Z edge of B
        ac1x = 0; ac1z = 1; ac2x = 1; ac2z = 1;
        bc1x = 0; bc1z = 0; bc2x = 1; bc2z = 0;
    } else { // -Z edge of A meets +Z edge of B
        ac1x = 0; ac1z = 0; ac2x = 1; ac2z = 0;
        bc1x = 0; bc1z = 1; bc2x = 1; bc2z = 1;
    }

    float af1 = getCellCornerFloorY(gx, gz, ac1x, ac1z);
    float af2 = getCellCornerFloorY(gx, gz, ac2x, ac2z);
    float bf1 = getCellCornerFloorY(nx, nz, bc1x, bc1z);
    float bf2 = getCellCornerFloorY(nx, nz, bc2x, bc2z);
    if (std::fabs(af1 - bf1) > 0.02f || std::fabs(af2 - bf2) > 0.02f) return false;

    float ace1 = getCellCornerCeilY(gx, gz, ac1x, ac1z);
    float ace2 = getCellCornerCeilY(gx, gz, ac2x, ac2z);
    float bce1 = getCellCornerCeilY(nx, nz, bc1x, bc1z);
    float bce2 = getCellCornerCeilY(nx, nz, bc2x, bc2z);
    if (std::fabs(ace1 - bce1) > 0.02f || std::fabs(ace2 - bce2) > 0.02f) return false;

    return true;
}

void BackroomsWorld::generate(uint32_t seed) {
    for (uint32_t attempt = 0; attempt < 64; ++attempt) {
        uint32_t attemptSeed = seed + attempt * 7919u;
        if (tryGenerateOnce(attemptSeed)) {
            stats.seed = attemptSeed;
            return;
        }
    }
    // Fallback deterministic seed guaranteed to succeed
    tryGenerateOnce(421337u);
    stats.seed = 421337u;
}

bool BackroomsWorld::tryGenerateOnce(uint32_t attemptSeed) {
    std::mt19937 rng(attemptSeed);

    for (int x = 0; x < GRID_SIZE; ++x)
        for (int z = 0; z < GRID_SIZE; ++z)
            grid[x][z] = Cell{};

    lights.clear();
    props.clear();
    propColliders.clear();
    stats = WorldStats{};

    // ---------------------------------------------------------
    // 1. Carve Upper Spawn Lobby (3x3 flat room around center-west)
    // ---------------------------------------------------------
    std::uniform_int_distribution<int> lobbyOff(-1, 1);
    int lobbyCX = 8 + lobbyOff(rng);
    int lobbyCZ = 12 + lobbyOff(rng);

    for (int dx = -1; dx <= 1; ++dx) {
        for (int dz = -1; dz <= 1; ++dz) {
            grid[lobbyCX + dx][lobbyCZ + dz].type = CellType::UPPER_LOBBY;
        }
    }

    int spawnGX = lobbyCX;
    int spawnGZ = lobbyCZ;

    // Helper: check if cell is inside safe inner margin [1 .. GRID_SIZE-2]
    auto insideMargin = [](int x, int z) {
        return x >= 1 && x <= GRID_SIZE - 2 && z >= 1 && z <= GRID_SIZE - 2;
    };

    // Helper: count orthogonal walkable neighbors of (x, z)
    auto countWalkableNeighbors = [&](int x, int z) {
        int cnt = 0;
        for (int d = 0; d < 4; ++d) {
            int nx = x + dirDX(d), nz = z + dirDZ(d);
            if (inBounds(nx, nz) && grid[nx][nz].isWalkable()) cnt++;
        }
        return cnt;
    };

    // ---------------------------------------------------------
    // 2. Carve Upper Level Corridor Network (long hallways, turns, branches, loop)
    // ---------------------------------------------------------
    struct BranchTip {
        int x, z;
        int dir;
        int depth;
    };

    std::vector<BranchTip> frontier;
    // Seed 3-4 initial exits out of the lobby
    std::vector<int> dirs = {0, 1, 2, 3};
    std::shuffle(dirs.begin(), dirs.end(), rng);
    for (int d : dirs) {
        int sx = lobbyCX + dirDX(d) * 2;
        int sz = lobbyCZ + dirDZ(d) * 2;
        if (insideMargin(sx, sz) && grid[sx][sz].type == CellType::SOLID) {
            grid[sx][sz].type = CellType::UPPER_CORRIDOR;
            frontier.push_back({sx, sz, d, 0});
        }
    }

    std::uniform_int_distribution<int> lenDist(3, 5);
    std::uniform_int_distribution<int> prob100(0, 99);

    int upperSteps = 0;
    while (!frontier.empty() && upperSteps < 28) {
        std::uniform_int_distribution<size_t> pickDist(0, frontier.size() - 1);
        size_t idx = pickDist(rng);
        BranchTip tip = frontier[idx];
        frontier.erase(frontier.begin() + static_cast<std::ptrdiff_t>(idx));
        upperSteps++;

        int segLen = lenDist(rng);
        int cx = tip.x;
        int cz = tip.z;
        int curDir = tip.dir;
        int carved = 0;

        for (int s = 0; s < segLen; ++s) {
            int nx = cx + dirDX(curDir);
            int nz = cz + dirDZ(curDir);
            if (!insideMargin(nx, nz)) break;
            // Reserve eastern portion slightly for lower level, but allow plenty of room
            if (nx > GRID_SIZE - 4 && tip.depth > 1) break;

            if (grid[nx][nz].type != CellType::SOLID) {
                // Allow occasional intentional loop back into an existing upper corridor
                if (grid[nx][nz].isUpper() && carved >= 2 && prob100(rng) < 35) {
                    // Already adjacent -> loop formed!
                }
                break;
            }
            // Avoid wide accidental 2x2 blobs: allow cell only if it touches <= 1 existing walkable cell
            if (countWalkableNeighbors(nx, nz) > 1) {
                break;
            }
            grid[nx][nz].type = CellType::UPPER_CORRIDOR;
            cx = nx;
            cz = nz;
            carved++;

            // Mid-corridor perpendicular branch chance
            if (carved >= 2 && s < segLen - 1 && prob100(rng) < 38 && tip.depth < 4) {
                int perp1 = (curDir < 2) ? 2 : 0;
                int perp2 = oppDir(perp1);
                int bDir = (prob100(rng) < 50) ? perp1 : perp2;
                int bx = cx + dirDX(bDir);
                int bz = cz + dirDZ(bDir);
                if (insideMargin(bx, bz) && grid[bx][bz].type == CellType::SOLID && countWalkableNeighbors(bx, bz) == 1) {
                    grid[bx][bz].type = CellType::UPPER_CORRIDOR;
                    frontier.push_back({bx, bz, bDir, tip.depth + 1});
                }
            }
        }

        if (carved >= 1 && tip.depth < 4) {
            // Turn left, turn right, or both (T-junction!)
            int perp1 = (curDir < 2) ? 2 : 0;
            int perp2 = oppDir(perp1);
            if (prob100(rng) < 50) std::swap(perp1, perp2);

            int branchesToAdd = (prob100(rng) < 55) ? 2 : 1;
            int added = 0;
            for (int bDir : {perp1, perp2}) {
                if (added >= branchesToAdd) break;
                int bx = cx + dirDX(bDir);
                int bz = cz + dirDZ(bDir);
                if (insideMargin(bx, bz) && grid[bx][bz].type == CellType::SOLID && countWalkableNeighbors(bx, bz) == 1) {
                    grid[bx][bz].type = CellType::UPPER_CORRIDOR;
                    frontier.push_back({bx, bz, bDir, tip.depth + 1});
                    added++;
                }
            }
        }
    }

    // Add a small secondary Upper Side Room (2x2) if space permits
    for (int tries = 0; tries < 30; ++tries) {
        int rx = 2 + static_cast<int>(rng() % (GRID_SIZE - 6));
        int rz = 2 + static_cast<int>(rng() % (GRID_SIZE - 6));
        if (grid[rx][rz].type == CellType::UPPER_CORRIDOR) {
            for (int d = 0; d < 4; ++d) {
                int ax = rx + dirDX(d), az = rz + dirDZ(d);
                int pDir = (d < 2) ? 2 : 0;
                int bx = ax + dirDX(pDir), bz = az + dirDZ(pDir);
                int cx2 = ax + dirDX(d), cz2 = az + dirDZ(d);
                int dx2 = cx2 + dirDX(pDir), dz2 = cz2 + dirDZ(pDir);
                if (insideMargin(ax, az) && insideMargin(bx, bz) && insideMargin(cx2, cz2) && insideMargin(dx2, dz2)) {
                    if (grid[ax][az].type == CellType::SOLID && grid[bx][bz].type == CellType::SOLID &&
                        grid[cx2][cz2].type == CellType::SOLID && grid[dx2][dz2].type == CellType::SOLID) {
                        if (countWalkableNeighbors(bx, bz) == 0 && countWalkableNeighbors(cx2, cz2) == 0 && countWalkableNeighbors(dx2, dz2) == 0) {
                            grid[ax][az].type = CellType::UPPER_LOBBY;
                            grid[bx][bz].type = CellType::UPPER_LOBBY;
                            grid[cx2][cz2].type = CellType::UPPER_LOBBY;
                            grid[dx2][dz2].type = CellType::UPPER_LOBBY;
                            tries = 100;
                            break;
                        }
                    }
                }
            }
        }
    }

    // ---------------------------------------------------------
    // 3. Place Primary Descending Ramp (Upper -> Lower)
    //    2 cells: RAMP_HIGH, RAMP_LOW, then a Lower Landing cell
    //    Enforce strict solid side walls around the ramp!
    // ---------------------------------------------------------
    struct RampCandidate {
        int ux, uz; // Upper entry cell
        int dir;    // Descent direction
    };
    std::vector<RampCandidate> rampCands;

    for (int x = 2; x < GRID_SIZE - 2; ++x) {
        for (int z = 2; z < GRID_SIZE - 2; ++z) {
            if (!grid[x][z].isUpper()) continue;
            for (int d = 0; d < 4; ++d) {
                int r1x = x + dirDX(d),     r1z = z + dirDZ(d);
                int r2x = x + dirDX(d) * 2, r2z = z + dirDZ(d) * 2;
                int lx  = x + dirDX(d) * 3, lz  = z + dirDZ(d) * 3;
                int l2x = x + dirDX(d) * 4, l2z = z + dirDZ(d) * 4;
                if (!insideMargin(r1x, r1z) || !insideMargin(r2x, r2z) ||
                    !insideMargin(lx, lz)   || !insideMargin(l2x, l2z)) continue;

                // All 4 cells ahead must be SOLID
                if (grid[r1x][r1z].isWalkable() || grid[r2x][r2z].isWalkable() ||
                    grid[lx][lz].isWalkable()   || grid[l2x][l2z].isWalkable()) continue;

                // Check perpendicular side buffers of r1, r2, and l1 are SOLID so ramp has clean retaining walls
                int p1 = (d < 2) ? 2 : 0;
                int p2 = oppDir(p1);
                bool sidesClear = true;
                for (int step = 1; step <= 3; ++step) {
                    int sx = x + dirDX(d) * step;
                    int sz = z + dirDZ(d) * step;
                    for (int pd : {p1, p2}) {
                        int tx = sx + dirDX(pd), tz = sz + dirDZ(pd);
                        if (!inBounds(tx, tz) || grid[tx][tz].isWalkable()) {
                            sidesClear = false;
                            break;
                        }
                    }
                    if (!sidesClear) break;
                }
                if (sidesClear) {
                    rampCands.push_back({x, z, d});
                }
            }
        }
    }

    if (rampCands.empty()) return false;

    std::shuffle(rampCands.begin(), rampCands.end(), rng);
    // Prefer a ramp not too far from spawn so the player can find it readily, yet past at least one corridor
    std::sort(rampCands.begin(), rampCands.end(), [&](const RampCandidate& a, const RampCandidate& b) {
        int da = std::abs(a.ux - spawnGX) + std::abs(a.uz - spawnGZ);
        int db = std::abs(b.ux - spawnGX) + std::abs(b.uz - spawnGZ);
        return std::abs(da - 5) < std::abs(db - 5);
    });

    RampCandidate primaryRamp = rampCands[0];
    int rd = primaryRamp.dir;
    int r1x = primaryRamp.ux + dirDX(rd),     r1z = primaryRamp.uz + dirDZ(rd);
    int r2x = primaryRamp.ux + dirDX(rd) * 2, r2z = primaryRamp.uz + dirDZ(rd) * 2;
    int lx  = primaryRamp.ux + dirDX(rd) * 3, lz  = primaryRamp.uz + dirDZ(rd) * 3;
    int l2x = primaryRamp.ux + dirDX(rd) * 4, l2z = primaryRamp.uz + dirDZ(rd) * 4;

    grid[r1x][r1z].type = CellType::RAMP_HIGH;
    grid[r1x][r1z].rampDir = rd;
    grid[r2x][r2z].type = CellType::RAMP_LOW;
    grid[r2x][r2z].rampDir = rd;

    grid[lx][lz].type = CellType::LOWER_CORRIDOR;
    grid[l2x][l2z].type = CellType::LOWER_CORRIDOR;

    // ---------------------------------------------------------
    // 4. Carve Lower Sub-Level Corridors, Branches & Damp Hall
    // ---------------------------------------------------------
    std::vector<BranchTip> lowerFrontier;
    lowerFrontier.push_back({l2x, l2z, rd, 0});
    {
        int p1 = (rd < 2) ? 2 : 0;
        int p2 = oppDir(p1);
        for (int pd : {p1, p2}) {
            int bx = l2x + dirDX(pd), bz = l2z + dirDZ(pd);
            if (insideMargin(bx, bz) && grid[bx][bz].type == CellType::SOLID && countWalkableNeighbors(bx, bz) == 1) {
                grid[bx][bz].type = CellType::LOWER_CORRIDOR;
                lowerFrontier.push_back({bx, bz, pd, 1});
            }
        }
    }

    int lowerSteps = 0;
    while (!lowerFrontier.empty() && lowerSteps < 20) {
        std::uniform_int_distribution<size_t> pickDist(0, lowerFrontier.size() - 1);
        size_t idx = pickDist(rng);
        BranchTip tip = lowerFrontier[idx];
        lowerFrontier.erase(lowerFrontier.begin() + static_cast<std::ptrdiff_t>(idx));
        lowerSteps++;

        int segLen = lenDist(rng);
        int cx = tip.x;
        int cz = tip.z;
        int curDir = tip.dir;
        int carved = 0;

        for (int s = 0; s < segLen; ++s) {
            int nx = cx + dirDX(curDir);
            int nz = cz + dirDZ(curDir);
            if (!insideMargin(nx, nz)) break;
            if (grid[nx][nz].type != CellType::SOLID) break;

            // Keep lower cells cleanly separated from upper/ramp cells to avoid confusing false-adjacent steps
            bool touchesNonLower = false;
            int lowerNeighbors = 0;
            for (int d = 0; d < 4; ++d) {
                int ax = nx + dirDX(d), az = nz + dirDZ(d);
                if (!inBounds(ax, az)) continue;
                if (grid[ax][az].isLower()) lowerNeighbors++;
                else if (grid[ax][az].isWalkable()) touchesNonLower = true;
            }
            if (touchesNonLower || lowerNeighbors > 1) break;

            grid[nx][nz].type = CellType::LOWER_CORRIDOR;
            cx = nx;
            cz = nz;
            carved++;
        }

        if (carved >= 1 && tip.depth < 4) {
            int p1 = (curDir < 2) ? 2 : 0;
            int p2 = oppDir(p1);
            if (prob100(rng) < 50) std::swap(p1, p2);
            for (int bDir : {p1, p2}) {
                int bx = cx + dirDX(bDir), bz = cz + dirDZ(bDir);
                if (!insideMargin(bx, bz) || grid[bx][bz].type != CellType::SOLID) continue;
                bool touchesNonLower = false;
                int lowerNeighbors = 0;
                for (int d = 0; d < 4; ++d) {
                    int ax = bx + dirDX(d), az = bz + dirDZ(d);
                    if (!inBounds(ax, az)) continue;
                    if (grid[ax][az].isLower()) lowerNeighbors++;
                    else if (grid[ax][az].isWalkable()) touchesNonLower = true;
                }
                if (!touchesNonLower && lowerNeighbors == 1) {
                    grid[bx][bz].type = CellType::LOWER_CORRIDOR;
                    lowerFrontier.push_back({bx, bz, bDir, tip.depth + 1});
                }
            }
        }
    }

    // Try to expand one lower corridor cell into a 2x2 Damp Sub-Lobby
    for (int x = 2; x < GRID_SIZE - 3; ++x) {
        bool done = false;
        for (int z = 2; z < GRID_SIZE - 3; ++z) {
            if (grid[x][z].type == CellType::LOWER_CORRIDOR) {
                if (grid[x+1][z].type == CellType::SOLID && grid[x][z+1].type == CellType::SOLID && grid[x+1][z+1].type == CellType::SOLID) {
                    auto safeLower = [&](int tx, int tz) {
                        for (int d = 0; d < 4; ++d) {
                            int ax = tx + dirDX(d), az = tz + dirDZ(d);
                            if (inBounds(ax, az) && grid[ax][az].isWalkable() && !grid[ax][az].isLower())
                                return false;
                        }
                        return true;
                    };
                    if (safeLower(x+1, z) && safeLower(x, z+1) && safeLower(x+1, z+1)) {
                        grid[x][z].type     = CellType::LOWER_LOBBY;
                        grid[x+1][z].type   = CellType::LOWER_LOBBY;
                        grid[x][z+1].type   = CellType::LOWER_LOBBY;
                        grid[x+1][z+1].type = CellType::LOWER_LOBBY;
                        done = true;
                        break;
                    }
                }
            }
        }
        if (done) break;
    }

    // Try to add a SECOND ascending ramp (Lower -> Upper) to create an optional vertical loop or second slope!
    for (int x = 2; x < GRID_SIZE - 2; ++x) {
        bool placedSecond = false;
        for (int z = 2; z < GRID_SIZE - 2; ++z) {
            if (!grid[x][z].isUpper()) continue;
            for (int d = 0; d < 4; ++d) {
                int a1x = x + dirDX(d),     a1z = z + dirDZ(d);
                int a2x = x + dirDX(d) * 2, a2z = z + dirDZ(d) * 2;
                int a3x = x + dirDX(d) * 3, a3z = z + dirDZ(d) * 3;
                if (!insideMargin(a1x, a1z) || !insideMargin(a2x, a2z) || !insideMargin(a3x, a3z)) continue;
                if (grid[a1x][a1z].type != CellType::SOLID || grid[a2x][a2z].type != CellType::SOLID) continue;
                if (!grid[a3x][a3z].isLower()) continue;

                // Ensure sides of a1 and a2 are SOLID
                int p1 = (d < 2) ? 2 : 0;
                int p2 = oppDir(p1);
                bool ok = true;
                for (int step = 1; step <= 2; ++step) {
                    int sx = x + dirDX(d) * step, sz = z + dirDZ(d) * step;
                    for (int pd : {p1, p2}) {
                        int tx = sx + dirDX(pd), tz = sz + dirDZ(pd);
                        if (!inBounds(tx, tz) || grid[tx][tz].isWalkable()) ok = false;
                    }
                }
                if (ok) {
                    grid[a1x][a1z].type = CellType::RAMP_HIGH;
                    grid[a1x][a1z].rampDir = d;
                    grid[a2x][a2z].type = CellType::RAMP_LOW;
                    grid[a2x][a2z].rampDir = d;
                    placedSecond = true;
                    break;
                }
            }
            if (placedSecond) break;
        }
        if (placedSecond) break;
    }

    // ---------------------------------------------------------
    // 5. Validate connectivity & hard assignment constraints
    // ---------------------------------------------------------
    if (!validateLayout(spawnGX, spawnGZ)) {
        return false;
    }

    // Set spawn position at center of lobby facing an open corridor
    glm::vec2 sc = cellCenterXZ(spawnGX, spawnGZ);
    spawnPos = glm::vec3(sc.x, getFloorHeight(sc.x, sc.y) + PLAYER_EYE_HEIGHT, sc.y);
    spawnYaw = -90.0f;
    for (int d = 0; d < 4; ++d) {
        int tx = spawnGX + dirDX(d) * 2;
        int tz = spawnGZ + dirDZ(d) * 2;
        if (inBounds(tx, tz) && grid[tx][tz].type == CellType::UPPER_CORRIDOR) {
            if (d == 0) spawnYaw = 0.0f;
            else if (d == 1) spawnYaw = 180.0f;
            else if (d == 2) spawnYaw = 90.0f;
            else spawnYaw = -90.0f;
            break;
        }
    }

    // ---------------------------------------------------------
    // 6. Populate lighting fixtures, dampness, missing tiles, and low-horror props
    // ---------------------------------------------------------
    populateLightsAndProps(attemptSeed, spawnGX, spawnGZ);
    markVisited(spawnPos.x, spawnPos.z);
    return true;
}

bool BackroomsWorld::validateLayout(int spawnGX, int spawnGZ) {
    // BFS reachability from spawn
    bool reached[GRID_SIZE][GRID_SIZE] = {};
    std::queue<std::pair<int, int>> q;
    q.push({spawnGX, spawnGZ});
    reached[spawnGX][spawnGZ] = true;

    int reachedCount = 0;
    int totalWalkable = 0;
    int rampHighCount = 0;
    int rampLowCount = 0;
    int lowerWalkable = 0;

    for (int x = 0; x < GRID_SIZE; ++x)
        for (int z = 0; z < GRID_SIZE; ++z)
            if (grid[x][z].isWalkable()) totalWalkable++;

    while (!q.empty()) {
        auto [cx, cz] = q.front();
        q.pop();
        reachedCount++;

        if (grid[cx][cz].type == CellType::RAMP_HIGH) rampHighCount++;
        if (grid[cx][cz].type == CellType::RAMP_LOW)  rampLowCount++;
        if (grid[cx][cz].isLower()) lowerWalkable++;

        for (int d = 0; d < 4; ++d) {
            if (!canTraverseEdge(cx, cz, d)) continue;
            int nx = cx + dirDX(d), nz = cz + dirDZ(d);
            if (!reached[nx][nz]) {
                reached[nx][nz] = true;
                q.push({nx, nz});
            }
        }
    }

    // Must be 100% connected!
    if (reachedCount != totalWalkable || totalWalkable < 40) return false;
    if (rampHighCount < 1 || rampLowCount < 1 || lowerWalkable < 8) return false;

    // Count distinct maximal straight corridors (horizontal & vertical runs of length >= 2 of corridor/ramp cells)
    int corridorRuns = 0;
    // Horizontal runs
    for (int z = 0; z < GRID_SIZE; ++z) {
        int run = 0;
        for (int x = 0; x < GRID_SIZE; ++x) {
            bool isCorr = (grid[x][z].type == CellType::UPPER_CORRIDOR ||
                           grid[x][z].type == CellType::LOWER_CORRIDOR ||
                           grid[x][z].isRamp());
            if (isCorr && (run == 0 || canTraverseEdge(x - 1, z, 0))) {
                run++;
            } else {
                if (run >= 2) corridorRuns++;
                run = isCorr ? 1 : 0;
            }
        }
        if (run >= 2) corridorRuns++;
    }
    // Vertical runs
    for (int x = 0; x < GRID_SIZE; ++x) {
        int run = 0;
        for (int z = 0; z < GRID_SIZE; ++z) {
            bool isCorr = (grid[x][z].type == CellType::UPPER_CORRIDOR ||
                           grid[x][z].type == CellType::LOWER_CORRIDOR ||
                           grid[x][z].isRamp());
            if (isCorr && (run == 0 || canTraverseEdge(x, z - 1, 2))) {
                run++;
            } else {
                if (run >= 2) corridorRuns++;
                run = isCorr ? 1 : 0;
            }
        }
        if (run >= 2) corridorRuns++;
    }

    // Count turns and branches
    int turns = 0;
    int branches = 0;
    for (int x = 0; x < GRID_SIZE; ++x) {
        for (int z = 0; z < GRID_SIZE; ++z) {
            if (grid[x][z].type != CellType::UPPER_CORRIDOR &&
                grid[x][z].type != CellType::LOWER_CORRIDOR) continue;
            bool e = canTraverseEdge(x, z, 0);
            bool w = canTraverseEdge(x, z, 1);
            bool s = canTraverseEdge(x, z, 2);
            bool n = canTraverseEdge(x, z, 3);
            int deg = (e ? 1 : 0) + (w ? 1 : 0) + (s ? 1 : 0) + (n ? 1 : 0);
            if (deg >= 3) branches++;
            if ((e || w) && (n || s)) turns++;
        }
    }

    if (corridorRuns < 8) return false;
    if (turns < 5) return false;
    if (branches < 2) return false;

    stats.walkableCells = totalWalkable;
    stats.corridorCount = corridorRuns;
    stats.turnCount     = turns;
    stats.branchCount   = branches;
    stats.rampCount     = rampHighCount;
    return true;
}

void BackroomsWorld::populateLightsAndProps(uint32_t seed, int spawnGX, int spawnGZ) {
    std::mt19937 rng(seed ^ 0x51F2A3B1u);
    std::uniform_real_distribution<float> f01(0.0f, 1.0f);

    // 1. Dampness & occasional missing dark acoustic ceiling tiles
    for (int x = 0; x < GRID_SIZE; ++x) {
        for (int z = 0; z < GRID_SIZE; ++z) {
            if (!grid[x][z].isWalkable()) continue;
            float baseDamp = grid[x][z].isLower() ? 0.65f : 0.22f;
            grid[x][z].dampness = clampf(baseDamp + (f01(rng) - 0.5f) * 0.35f, 0.05f, 1.0f);
            if (!grid[x][z].isRamp() && !(x == spawnGX && z == spawnGZ)) {
                if (f01(rng) < (grid[x][z].isLower() ? 0.14f : 0.08f)) {
                    grid[x][z].hasMissingCeilingTile = true;
                }
            }
        }
    }

    // 2. Place ceiling fluorescent fixtures evenly across corridors, lobbies, and ramps
    int flickerBudget = 4;
    int deadBudget = 3;

    // Guaranteed bright steady light above spawn lobby
    auto addTroffer = [&](int gx, int gz, LightBehavior beh, bool alongX) {
        glm::vec2 c = cellCenterXZ(gx, gz);
        float ceilY = getCeilingHeight(c.x, c.y);
        LightFixture lf;
        lf.position = glm::vec3(c.x, ceilY - 0.04f, c.y);
        lf.axis = alongX ? glm::vec3(0.55f, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 0.55f);
        lf.gx = gx;
        lf.gz = gz;
        lf.phase = f01(rng) * 100.0f;
        lf.behavior = beh;

        // Tilt along ramp ceiling if on ramp
        if (grid[gx][gz].isRamp()) {
            float slopeAngle = std::atan2(LOWER_CEIL_Y - UPPER_CEIL_Y, 2.0f * CELL_SIZE);
            int rd = grid[gx][gz].rampDir;
            if (rd == 0) lf.slopeTiltZ = slopeAngle;
            else if (rd == 1) lf.slopeTiltZ = -slopeAngle;
            else if (rd == 2) lf.slopeTiltX = -slopeAngle;
            else if (rd == 3) lf.slopeTiltX = slopeAngle;
            lf.axis = (rd < 2) ? glm::vec3(0.50f, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 0.50f);
        }

        if (grid[gx][gz].isLower()) {
            // Colder greenish-sickly fluorescent tube in lower damp conduit zone
            lf.color = glm::vec3(0.84f, 0.96f, 0.85f);
            lf.intensity = 1.45f;
        } else {
            // Classic Backrooms Level 0 warm-mustard sickly fluorescent white
            lf.color = glm::vec3(1.00f, 0.96f, 0.78f);
            lf.intensity = 1.65f;
        }
        lf.radius = 12.5f;

        if (beh == LightBehavior::FLICKER) {
            lf.intensity *= 0.92f;
            stats.flickerLights++;
        } else if (beh == LightBehavior::DEAD) {
            lf.intensity = 0.0f;
            stats.deadLights++;
        } else {
            stats.steadyLights++;
        }
        lights.push_back(lf);
    };

    for (int x = 0; x < GRID_SIZE; ++x) {
        for (int z = 0; z < GRID_SIZE; ++z) {
            if (!grid[x][z].isWalkable()) continue;

            bool isSpawn = (x == spawnGX && z == spawnGZ);
            bool isRampHigh = (grid[x][z].type == CellType::RAMP_HIGH);
            bool isRampLow  = (grid[x][z].type == CellType::RAMP_LOW);

            // Check orientation of corridor
            bool horiz = canTraverseEdge(x, z, 0) || canTraverseEdge(x, z, 1);
            bool vert  = canTraverseEdge(x, z, 2) || canTraverseEdge(x, z, 3);
            int deg = (canTraverseEdge(x, z, 0) ? 1 : 0) + (canTraverseEdge(x, z, 1) ? 1 : 0) +
                      (canTraverseEdge(x, z, 2) ? 1 : 0) + (canTraverseEdge(x, z, 3) ? 1 : 0);

            bool shouldPlace = false;
            if (isSpawn) {
                shouldPlace = true;
            } else if (isRampHigh) {
                shouldPlace = true; // Light at top of slope
            } else if (isRampLow) {
                shouldPlace = false; // Leave lower half moodier so light spills down the ramp
            } else if (deg >= 3) {
                shouldPlace = true; // Always light junctions (or make them dramatic!)
            } else if ((x + z) % 2 == 0) {
                shouldPlace = true;
            }

            if (!shouldPlace) continue;

            LightBehavior beh = LightBehavior::STEADY;
            int distFromSpawn = std::abs(x - spawnGX) + std::abs(z - spawnGZ);
            if (!isSpawn && !isRampHigh && distFromSpawn >= 3) {
                float r = f01(rng);
                if (deadBudget > 0 && deg <= 2 && r < 0.13f) {
                    beh = LightBehavior::DEAD;
                    deadBudget--;
                } else if (flickerBudget > 0 && r < 0.30f) {
                    beh = LightBehavior::FLICKER;
                    flickerBudget--;
                }
            }

            bool alongX = horiz && !vert;
            addTroffer(x, z, beh, alongX);
        }
    }

    // Ensure at least 2 flicker lights and 1 dead light exist for atmosphere
    for (auto& lf : lights) {
        if (stats.flickerLights < 2 && lf.behavior == LightBehavior::STEADY &&
            (std::abs(lf.gx - spawnGX) + std::abs(lf.gz - spawnGZ) >= 3)) {
            lf.behavior = LightBehavior::FLICKER;
            stats.steadyLights--;
            stats.flickerLights++;
        }
    }

    // 3. Place architectural & low-horror props
    auto addProp = [&](PropType type, glm::vec3 pos, float yaw, glm::vec3 scale, bool collidable, glm::vec2 halfExtXZ) {
        PropInstance p;
        p.type = type;
        p.position = pos;
        p.yawRad = yaw;
        p.scale = scale;
        p.collidable = collidable;
        p.aabbMinXZ = glm::vec2(pos.x - halfExtXZ.x, pos.z - halfExtXZ.y);
        p.aabbMaxXZ = glm::vec2(pos.x + halfExtXZ.x, pos.z + halfExtXZ.y);
        p.minY = pos.y;
        p.maxY = pos.y + scale.y;
        props.push_back(p);
        if (collidable) {
            propColliders.push_back({p.aabbMinXZ, p.aabbMaxXZ});
        }
        stats.propCount++;
    };

    // 3a. Structural pillars in Upper Lobby corners (off-center liminal feel, keeping spawn center clear)
    for (int dx : {-1, 1}) {
        for (int dz : {-1, 1}) {
            int px = spawnGX + dx;
            int pz = spawnGZ + dz;
            if (inBounds(px, pz) && grid[px][pz].type == CellType::UPPER_LOBBY) {
                if ((dx == -1 && dz == -1) || (dx == 1 && dz == 1)) {
                    glm::vec2 c = cellCenterXZ(px, pz);
                    // Offset slightly toward lobby corner so walking paths remain wide
                    glm::vec3 pos(c.x + dx * 0.55f, UPPER_FLOOR_Y, c.y + dz * 0.55f);
                    addProp(PropType::PILLAR, pos, 0.0f, glm::vec3(0.56f, UPPER_CEIL_Y - UPPER_FLOOR_Y, 0.56f),
                            true, glm::vec2(0.28f, 0.28f));
                }
            }
        }
    }

    // Collect dead-ends and junctions for intentional low-horror storytelling
    struct DeadEnd { int gx, gz, openDir; bool isLower; int dist; };
    std::vector<DeadEnd> deadEnds;
    std::vector<std::pair<int, int>> junctions;

    for (int x = 1; x < GRID_SIZE - 1; ++x) {
        for (int z = 1; z < GRID_SIZE - 1; ++z) {
            if (grid[x][z].type != CellType::UPPER_CORRIDOR && grid[x][z].type != CellType::LOWER_CORRIDOR)
                continue;
            int deg = 0, openD = 0;
            for (int d = 0; d < 4; ++d) {
                if (canTraverseEdge(x, z, d)) { deg++; openD = d; }
            }
            int dist = std::abs(x - spawnGX) + std::abs(z - spawnGZ);
            if (deg == 1) {
                deadEnds.push_back({x, z, openD, grid[x][z].isLower(), dist});
            } else if (deg >= 3) {
                junctions.push_back({x, z});
            }
        }
    }

    // 3b. Uncanny glowing slit door at the deepest lower-level dead end (or deepest overall)
    std::sort(deadEnds.begin(), deadEnds.end(), [](const DeadEnd& a, const DeadEnd& b) {
        if (a.isLower != b.isLower) return a.isLower > b.isLower;
        return a.dist > b.dist;
    });

    bool placedSlitDoor = false;
    int falseDoorCount = 0;
    for (const auto& de : deadEnds) {
        int backWallDir = oppDir(de.openDir);
        glm::vec2 c = cellCenterXZ(de.gx, de.gz);
        float fy = getFloorHeight(c.x, c.y);
        float wallDist = CELL_SIZE * 0.5f - 0.06f;
        glm::vec3 dPos(c.x + dirDX(backWallDir) * wallDist, fy, c.y + dirDZ(backWallDir) * wallDist);

        // Door faces into the corridor (direction de.openDir)
        float yaw = 0.0f;
        if (de.openDir == 0) yaw = 1.5707963f;        // faces +X
        else if (de.openDir == 1) yaw = -1.5707963f;  // faces -X
        else if (de.openDir == 2) yaw = 0.0f;         // faces +Z
        else yaw = 3.14159265f;                       // faces -Z

        if (!placedSlitDoor) {
            addProp(PropType::GLOW_SLIT_DOOR, dPos, yaw, glm::vec3(1.15f, 2.25f, 0.14f), false, glm::vec2(0.0f));
            // Dim/extinguish ceiling troffers right in front of the glowing slit door so its eerie cold light dominates
            int adjX = de.gx + dirDX(de.openDir);
            int adjZ = de.gz + dirDZ(de.openDir);
            for (auto& lf : lights) {
                if ((lf.gx == de.gx && lf.gz == de.gz) || (lf.gx == adjX && lf.gz == adjZ)) {
                    if (lf.behavior != LightBehavior::DEAD) {
                        if (lf.behavior == LightBehavior::STEADY) stats.steadyLights--;
                        else if (lf.behavior == LightBehavior::FLICKER) stats.flickerLights--;
                        lf.behavior = LightBehavior::DEAD;
                        lf.intensity = 0.0f;
                        stats.deadLights++;
                    }
                }
            }
            // Add eerie cold cyan-white glow light right in front of the door crack
            LightFixture slitLight;
            slitLight.position = dPos + glm::vec3(dirDX(de.openDir) * 0.24f, 1.15f, dirDZ(de.openDir) * 0.24f);
            slitLight.axis = glm::vec3(0.0f, 0.85f, 0.0f);
            slitLight.color = glm::vec3(0.45f, 0.88f, 1.00f);
            slitLight.intensity = 1.65f;
            slitLight.radius = 10.0f;
            slitLight.phase = 0.0f;
            slitLight.behavior = LightBehavior::SLIT_CYAN;
            slitLight.gx = de.gx;
            slitLight.gz = de.gz;
            lights.push_back(slitLight);
            placedSlitDoor = true;
        } else if (falseDoorCount < 4) {
            addProp(PropType::FALSE_DOOR, dPos, yaw, glm::vec3(1.10f, 2.20f, 0.12f), false, glm::vec2(0.0f));
            falseDoorCount++;
        }
    }

    // 3c. Procedural Overhead "Exit / Arrow" Signs at key junctions (dim eerie emerald glow)
    int signCount = 0;
    for (const auto& [jx, jz] : junctions) {
        if (signCount >= 3) break;
        glm::vec2 c = cellCenterXZ(jx, jz);
        float ceilY = getCeilingHeight(c.x, c.y);
        // Face broad glowing arrow down a traversable approach axis (North/South if open N/S, else East/West)
        bool openNS = canTraverseEdge(jx, jz, 2) || canTraverseEdge(jx, jz, 3);
        float yaw = openNS ? 0.0f : 1.5707963f;
        glm::vec3 sPos(c.x, ceilY - 0.34f, c.y);
        addProp(PropType::EXIT_ARROW_SIGN, sPos, yaw, glm::vec3(0.74f, 0.28f, 0.08f), false, glm::vec2(0.0f));

        LightFixture signGlow;
        signGlow.position = sPos - glm::vec3(0.0f, 0.16f, 0.0f);
        signGlow.axis = openNS ? glm::vec3(0.24f, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 0.24f);
        signGlow.color = glm::vec3(0.28f, 0.94f, 0.52f);
        signGlow.intensity = 0.55f;
        signGlow.radius = 6.0f;
        signGlow.phase = f01(rng) * 30.0f;
        signGlow.behavior = LightBehavior::EXIT_EMERALD;
        signGlow.gx = jx;
        signGlow.gz = jz;
        lights.push_back(signGlow);
        signCount++;
    }

    // 3d. Solitary Yellow "Wet Floor" A-frame signs at damp junctions / ramp landings
    int wetSigns = 0;
    for (int x = 1; x < GRID_SIZE - 1 && wetSigns < 4; ++x) {
        for (int z = 1; z < GRID_SIZE - 1 && wetSigns < 4; ++z) {
            if (!grid[x][z].isWalkable() || grid[x][z].isRamp()) continue;
            if (x == spawnGX && z == spawnGZ) continue;
            // Place near damp spots or junctions, offset against a closed wall so it never blocks passage
            for (int d = 0; d < 4; ++d) {
                if (!canTraverseEdge(x, z, d) && grid[x][z].dampness > 0.38f && f01(rng) < 0.18f) {
                    glm::vec2 c = cellCenterXZ(x, z);
                    float fy = getFloorHeight(c.x, c.y);
                    float offset = CELL_SIZE * 0.5f - 0.58f;
                    glm::vec3 pos(c.x + dirDX(d) * offset, fy, c.y + dirDZ(d) * offset);
                    addProp(PropType::WET_FLOOR_SIGN, pos, f01(rng) * 6.283f, glm::vec3(0.38f, 0.68f, 0.34f),
                            true, glm::vec2(0.22f, 0.22f));
                    wetSigns++;
                    break;
                }
            }
        }
    }

    // 3e. Abandoned crooked metal utility cabinets against corridor walls
    int cabinets = 0;
    for (int x = 1; x < GRID_SIZE - 1 && cabinets < 4; ++x) {
        for (int z = 1; z < GRID_SIZE - 1 && cabinets < 4; ++z) {
            if (grid[x][z].type != CellType::UPPER_CORRIDOR && grid[x][z].type != CellType::LOWER_CORRIDOR &&
                grid[x][z].type != CellType::LOWER_LOBBY) continue;
            for (int d = 0; d < 4; ++d) {
                if (!canTraverseEdge(x, z, d) && f01(rng) < 0.08f) {
                    glm::vec2 c = cellCenterXZ(x, z);
                    float fy = getFloorHeight(c.x, c.y);
                    float offset = CELL_SIZE * 0.5f - 0.34f;
                    glm::vec3 pos(c.x + dirDX(d) * offset, fy, c.y + dirDZ(d) * offset);
                    float yaw = (d < 2) ? 1.5707963f : 0.0f;
                    glm::vec2 halfExt = (d < 2) ? glm::vec2(0.28f, 0.48f) : glm::vec2(0.48f, 0.28f);
                    addProp(PropType::METAL_CABINET, pos, yaw + (f01(rng) - 0.5f) * 0.08f,
                            glm::vec3(0.88f, 1.55f, 0.48f), true, halfExt);
                    cabinets++;
                    break;
                }
            }
        }
    }

    // 3f. Wall ventilation grilles & exposed overhead conduit pipes in lower sub-level
    for (int x = 1; x < GRID_SIZE - 1; ++x) {
        for (int z = 1; z < GRID_SIZE - 1; ++z) {
            if (!grid[x][z].isWalkable() || grid[x][z].isRamp()) continue;
            glm::vec2 c = cellCenterXZ(x, z);
            float cy = getCeilingHeight(c.x, c.y);

            // Overhead conduit pipes in lower level corridors
            if (grid[x][z].isLower()) {
                bool alongX = canTraverseEdge(x, z, 0) || canTraverseEdge(x, z, 1);
                float yaw = alongX ? 0.0f : 1.5707963f;
                glm::vec3 pipePos(c.x + (alongX ? 0.0f : 0.95f), cy - 0.16f, c.y + (alongX ? 0.95f : 0.0f));
                addProp(PropType::CONDUIT_PIPE, pipePos, yaw, glm::vec3(CELL_SIZE, 0.09f, 0.09f), false, glm::vec2(0.0f));
            }

            // Wall ventilation grilles near ceiling
            if (f01(rng) < 0.16f) {
                for (int d = 0; d < 4; ++d) {
                    if (!canTraverseEdge(x, z, d)) {
                        float wallDist = CELL_SIZE * 0.5f - 0.03f;
                        glm::vec3 vPos(c.x + dirDX(d) * wallDist, cy - 0.52f, c.y + dirDZ(d) * wallDist);
                        float yaw = 0.0f;
                        int openD = oppDir(d);
                        if (openD == 0) yaw = 1.5707963f;
                        else if (openD == 1) yaw = -1.5707963f;
                        else if (openD == 2) yaw = 0.0f;
                        else yaw = 3.14159265f;
                        addProp(PropType::VENT_GRILLE, vPos, yaw, glm::vec3(0.62f, 0.34f, 0.05f), false, glm::vec2(0.0f));
                        break;
                    }
                }
            }
        }
    }
}

glm::vec3 BackroomsWorld::resolveMovement(const glm::vec3& currentPos, const glm::vec3& desiredDelta) const {
    float nx = currentPos.x + desiredDelta.x;
    float nz = currentPos.z + desiredDelta.z;

    // Sub-step large deltas for rock-solid collision
    const int subSteps = 2;
    float curX = currentPos.x;
    float curZ = currentPos.z;
    float stepX = (nx - curX) / subSteps;
    float stepZ = (nz - curZ) / subSteps;

    for (int step = 0; step < subSteps; ++step) {
        curX += stepX;
        curZ += stepZ;

        int gx, gz;
        worldToGrid(curX, curZ, gx, gz);

        // If somehow outside valid cell, clamp back to previous cell
        if (!inBounds(gx, gz) || !grid[gx][gz].isWalkable()) {
            curX -= stepX;
            curZ -= stepZ;
            worldToGrid(curX, curZ, gx, gz);
        }

        // Enforce walls on any non-traversable edge of the current cell (and corner posts!)
        for (int iter = 0; iter < 3; ++iter) {
            worldToGrid(curX, curZ, gx, gz);
            if (!inBounds(gx, gz)) break;

            float x0 = gx * CELL_SIZE;
            float x1 = (gx + 1) * CELL_SIZE;
            float z0 = gz * CELL_SIZE;
            float z1 = (gz + 1) * CELL_SIZE;

            if (!canTraverseEdge(gx, gz, 0)) curX = std::min(curX, x1 - PLAYER_RADIUS);
            if (!canTraverseEdge(gx, gz, 1)) curX = std::max(curX, x0 + PLAYER_RADIUS);
            if (!canTraverseEdge(gx, gz, 2)) curZ = std::min(curZ, z1 - PLAYER_RADIUS);
            if (!canTraverseEdge(gx, gz, 3)) curZ = std::max(curZ, z0 + PLAYER_RADIUS);

            // Push out of diagonal solid corner cells so player cannot clip wall corners
            for (int ox = -1; ox <= 1; ++ox) {
                for (int oz = -1; oz <= 1; ++oz) {
                    if (ox == 0 && oz == 0) continue;
                    int tx = gx + ox;
                    int tz = gz + oz;
                    bool block = !inBounds(tx, tz) || !grid[tx][tz].isWalkable();
                    // Also block diagonal cell if not reachable around the corner
                    if (!block && ox != 0 && oz != 0) {
                        int dX = (ox > 0) ? 0 : 1;
                        int dZ = (oz > 0) ? 2 : 3;
                        bool pathViaX = canTraverseEdge(gx, gz, dX) && canTraverseEdge(gx + ox, gz, dZ);
                        bool pathViaZ = canTraverseEdge(gx, gz, dZ) && canTraverseEdge(gx, gz + oz, dX);
                        if (!pathViaX && !pathViaZ) block = true;
                    }
                    if (block) {
                        pushOutOfAABB(curX, curZ, PLAYER_RADIUS,
                                      tx * CELL_SIZE, (tx + 1) * CELL_SIZE,
                                      tz * CELL_SIZE, (tz + 1) * CELL_SIZE);
                    }
                }
            }

            // Collide with solid props (pillars, cabinets, wet floor signs)
            for (const auto& box : propColliders) {
                pushOutOfAABB(curX, curZ, PLAYER_RADIUS,
                              box.minXZ.x, box.maxXZ.x,
                              box.minXZ.y, box.maxXZ.y);
            }
        }
    }

    float floorY = getFloorHeight(curX, curZ);
    float ceilY  = getCeilingHeight(curX, curZ);
    float eyeY   = clampf(floorY + PLAYER_EYE_HEIGHT, floorY + 0.5f, ceilY - 0.35f);
    return glm::vec3(curX, eyeY, curZ);
}

void BackroomsWorld::markVisited(float x, float z) {
    int gx, gz;
    worldToGrid(x, z, gx, gz);
    if (!inBounds(gx, gz)) return;
    grid[gx][gz].visited = true;
    for (int d = 0; d < 4; ++d) {
        if (canTraverseEdge(gx, gz, d)) {
            int nx = gx + dirDX(d), nz = gz + dirDZ(d);
            if (inBounds(nx, nz)) grid[nx][nz].visited = true;
        }
    }
}

std::string BackroomsWorld::getZoneName(float x, float z) const {
    int gx, gz;
    worldToGrid(x, z, gx, gz);
    if (!inBounds(gx, gz)) return "Void";
    switch (grid[gx][gz].type) {
        case CellType::UPPER_LOBBY:    return "Upper Lobby (Level 0)";
        case CellType::UPPER_CORRIDOR: return "Upper Corridor";
        case CellType::RAMP_HIGH:
        case CellType::RAMP_LOW:       return "Descending Slope";
        case CellType::LOWER_LOBBY:    return "Lower Damp Hall";
        case CellType::LOWER_CORRIDOR: return "Lower Conduit Corridor";
        default:                       return "Unknown";
    }
}

float BackroomsWorld::evaluateLightMultiplier(const LightFixture& lf, float timeSec) {
    if (lf.behavior == LightBehavior::DEAD) return 0.0f;
    if (lf.behavior == LightBehavior::STEADY) {
        // Ultra-subtle 60Hz ballast micro-hum (0.97..1.00)
        return 0.985f + 0.015f * std::sin(timeSec * 12.0f + lf.phase);
    }
    if (lf.behavior == LightBehavior::FLICKER) {
        // Gentle, irregular low-frequency aging ballast dip — strictly bounded in [0.48, 1.0], NO harsh full-screen flash
        float t = timeSec + lf.phase;
        float slowWave = 0.5f + 0.5f * std::sin(t * 2.3f + std::sin(t * 0.9f) * 2.0f);
        float sputter  = 0.5f + 0.5f * std::sin(t * 11.5f) * std::sin(t * 4.7f);
        float dip = (slowWave < 0.28f) ? (0.48f + 0.30f * sputter) : (0.86f + 0.14f * sputter);
        return clampf(dip, 0.45f, 1.0f);
    }
    if (lf.behavior == LightBehavior::EXIT_EMERALD) {
        return 0.88f + 0.12f * std::sin(timeSec * 1.6f + lf.phase);
    }
    if (lf.behavior == LightBehavior::SLIT_CYAN) {
        return 0.90f + 0.10f * std::sin(timeSec * 0.8f);
    }
    return 1.0f;
}

float BackroomsWorld::estimateIllumination(const glm::vec3& pos, float timeSec) const {
    float total = 0.0f;
    for (const auto& lf : lights) {
        if (lf.behavior == LightBehavior::DEAD) continue;
        float dist = glm::length(lf.position - pos);
        if (dist > lf.radius) continue;
        float mul = evaluateLightMultiplier(lf, timeSec);
        float att = 1.0f / (1.0f + 0.18f * dist + 0.06f * dist * dist);
        total += lf.intensity * mul * att;
    }
    return clampf(total, 0.0f, 1.5f);
}

std::vector<CameraShot> BackroomsWorld::buildShowcaseShots() const {
    std::vector<CameraShot> shots;

    auto yawFromDir = [](int d) -> float {
        if (d == 0) return 0.0f;
        if (d == 1) return 180.0f;
        if (d == 2) return 90.0f;
        return -90.0f;
    };

    // Shot 1: Spawn Lobby overview (pillars + classic yellow wallpaper + open corridor entry)
    shots.push_back({"01_upper_lobby", "Upper Lobby & Structural Pillars",
                     spawnPos, spawnYaw + 18.0f, -4.0f});

    // Shot 2: Long Upper Corridor looking down toward turns & fog
    {
        int bestX = -1, bestZ = -1, bestD = 0, bestLen = -1;
        for (int x = 1; x < GRID_SIZE - 1; ++x) {
            for (int z = 1; z < GRID_SIZE - 1; ++z) {
                if (grid[x][z].type != CellType::UPPER_CORRIDOR) continue;
                for (int d = 0; d < 4; ++d) {
                    int len = 0, cx = x, cz = z;
                    while (canTraverseEdge(cx, cz, d)) {
                        cx += dirDX(d); cz += dirDZ(d); len++;
                    }
                    if (len > bestLen) {
                        bestLen = len; bestX = x; bestZ = z; bestD = d;
                    }
                }
            }
        }
        if (bestX >= 0) {
            glm::vec2 c = cellCenterXZ(bestX, bestZ);
            shots.push_back({"02_long_corridor_fog", "Long Upper Corridor & Distance Fog",
                             glm::vec3(c.x, getFloorHeight(c.x, c.y) + PLAYER_EYE_HEIGHT, c.y),
                             yawFromDir(bestD), -2.0f});
        }
    }

    // Shot 3: Top of the Descending Ramp looking down into the colder lower sub-level
    for (int x = 1; x < GRID_SIZE - 1; ++x) {
        bool found = false;
        for (int z = 1; z < GRID_SIZE - 1; ++z) {
            if (grid[x][z].type == CellType::RAMP_HIGH) {
                int rd = grid[x][z].rampDir;
                int ux = x - dirDX(rd), uz = z - dirDZ(rd);
                glm::vec2 c = cellCenterXZ(ux, uz);
                shots.push_back({"03_descending_ramp", "Descending Slope Transition (Upper to Lower)",
                                 glm::vec3(c.x, getFloorHeight(c.x, c.y) + PLAYER_EYE_HEIGHT, c.y),
                                 yawFromDir(rd), -14.0f});
                // Also Shot 4: Looking UP the ramp from the damp lower landing
                int lx = x + dirDX(rd) * 2, lz = z + dirDZ(rd) * 2;
                if (inBounds(lx, lz) && grid[lx][lz].isWalkable()) {
                    glm::vec2 lc = cellCenterXZ(lx, lz);
                    shots.push_back({"04_lower_ramp_ascent", "Looking Up Slope from Lower Sub-Level",
                                     glm::vec3(lc.x, getFloorHeight(lc.x, lc.y) + PLAYER_EYE_HEIGHT, lc.y),
                                     yawFromDir(oppDir(rd)), 10.0f});
                }
                found = true;
                break;
            }
        }
        if (found) break;
    }

    // Shot 5: Branching T-Junction / Crossroads facing the broad face of a glowing emerald Exit Arrow Sign
    for (const auto& p : props) {
        if (p.type == PropType::EXIT_ARROW_SIGN) {
            int jx, jz;
            worldToGrid(p.position.x, p.position.z, jx, jz);
            bool faceNS = (std::fabs(p.yawRad) < 0.5f);
            int preferred[4] = { faceNS ? 2 : 0, faceNS ? 3 : 1, faceNS ? 0 : 2, faceNS ? 1 : 3 };
            for (int d : preferred) {
                if (canTraverseEdge(jx, jz, d)) {
                    int nx = jx + dirDX(d), nz = jz + dirDZ(d);
                    glm::vec2 c = cellCenterXZ(nx, nz);
                    shots.push_back({"05_branch_exit_sign", "Corridor Branch & Glowing Emerald Sign",
                                     glm::vec3(c.x, getFloorHeight(c.x, c.y) + PLAYER_EYE_HEIGHT, c.y),
                                     yawFromDir(oppDir(d)), 5.0f});
                    break;
                }
            }
            break;
        }
    }

    // Shot 6: Lower Damp Conduit Corridor with overhead pipes & cold greenish lighting
    {
        int bestX = -1, bestZ = -1, bestD = 0, bestLen = -1;
        for (int x = 1; x < GRID_SIZE - 1; ++x) {
            for (int z = 1; z < GRID_SIZE - 1; ++z) {
                if (!grid[x][z].isLower()) continue;
                for (int d = 0; d < 4; ++d) {
                    int len = 0, cx = x, cz = z;
                    while (canTraverseEdge(cx, cz, d) && grid[cx + dirDX(d)][cz + dirDZ(d)].isLower()) {
                        cx += dirDX(d); cz += dirDZ(d); len++;
                    }
                    if (len > bestLen) {
                        bestLen = len; bestX = x; bestZ = z; bestD = d;
                    }
                }
            }
        }
        if (bestX >= 0) {
            glm::vec2 c = cellCenterXZ(bestX, bestZ);
            shots.push_back({"06_lower_conduit_hall", "Lower Damp Conduit Corridor (Cold Lighting)",
                             glm::vec3(c.x, getFloorHeight(c.x, c.y) + PLAYER_EYE_HEIGHT, c.y),
                             yawFromDir(bestD), -3.0f});
        }
    }

    // Shot 7: Dead-Light Dark Shadow Pool & Aging Ballast Zone
    for (const auto& lf : lights) {
        if (lf.behavior == LightBehavior::DEAD) {
            for (int d = 0; d < 4; ++d) {
                if (canTraverseEdge(lf.gx, lf.gz, d)) {
                    int nx = lf.gx + dirDX(d), nz = lf.gz + dirDZ(d);
                    glm::vec2 c = cellCenterXZ(nx, nz);
                    shots.push_back({"07_dead_light_shadow", "Burned-Out Fixture & Low-Light Shadow Zone",
                                     glm::vec3(c.x, getFloorHeight(c.x, c.y) + PLAYER_EYE_HEIGHT, c.y),
                                     yawFromDir(oppDir(d)), 4.0f});
                    break;
                }
            }
            break;
        }
    }

    // Shot 8: Uncanny Glowing Slit Door at Deep Dead End
    for (const auto& p : props) {
        if (p.type == PropType::GLOW_SLIT_DOOR) {
            int dx, dz;
            worldToGrid(p.position.x, p.position.z, dx, dz);
            for (int d = 0; d < 4; ++d) {
                if (canTraverseEdge(dx, dz, d)) {
                    int nx = dx + dirDX(d), nz = dz + dirDZ(d);
                    glm::vec2 c = cellCenterXZ(nx, nz);
                    shots.push_back({"08_uncanny_slit_door", "Deep Dead-End Uncanny Glowing Slit Door",
                                     glm::vec3(c.x, getFloorHeight(c.x, c.y) + PLAYER_EYE_HEIGHT, c.y),
                                     yawFromDir(oppDir(d)), -1.0f});
                    break;
                }
            }
            break;
        }
    }

    return shots;
}
