#include "WorldGen.h"

#include <random>
#include <queue>
#include <cmath>
#include <algorithm>
#include <iostream>

namespace {

constexpr float PI = 3.14159265358979323846f;

inline float clampf(float v, float lo, float hi) {
    return std::max(lo, std::min(hi, v));
}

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
            case 0: tLocal = static_cast<float>(cx); break;
            case 1: tLocal = static_cast<float>(1 - cx); break;
            case 2: tLocal = static_cast<float>(cz); break;
            case 3: tLocal = static_cast<float>(1 - cz); break;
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

    if (a.isRamp() && dir != a.rampDir && dir != oppDir(a.rampDir)) return false;
    if (b.isRamp() && dir != b.rampDir && dir != oppDir(b.rampDir)) return false;

    int ac1x, ac1z, ac2x, ac2z;
    int bc1x, bc1z, bc2x, bc2z;
    if (dir == 0) {
        ac1x = 1; ac1z = 0; ac2x = 1; ac2z = 1;
        bc1x = 0; bc1z = 0; bc2x = 0; bc2z = 1;
    } else if (dir == 1) {
        ac1x = 0; ac1z = 0; ac2x = 0; ac2z = 1;
        bc1x = 1; bc1z = 0; bc2x = 1; bc2z = 1;
    } else if (dir == 2) {
        ac1x = 0; ac1z = 1; ac2x = 1; ac2z = 1;
        bc1x = 0; bc1z = 0; bc2x = 1; bc2z = 0;
    } else {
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

    std::uniform_int_distribution<int> lobbyOff(-1, 1);
    int lobbyCX = 8 + lobbyOff(rng);
    int lobbyCZ = 12 + lobbyOff(rng);

    for (int dx = -1; dx <= 1; ++dx)
        for (int dz = -1; dz <= 1; ++dz)
            grid[lobbyCX + dx][lobbyCZ + dz].type = CellType::UPPER_LOBBY;

    int spawnGX = lobbyCX;
    int spawnGZ = lobbyCZ;

    auto insideMargin = [](int x, int z) {
        return x >= 1 && x <= GRID_SIZE - 2 && z >= 1 && z <= GRID_SIZE - 2;
    };

    auto countWalkableNeighbors = [&](int x, int z) {
        int cnt = 0;
        for (int d = 0; d < 4; ++d) {
            int nx = x + dirDX(d), nz = z + dirDZ(d);
            if (inBounds(nx, nz) && grid[nx][nz].isWalkable()) cnt++;
        }
        return cnt;
    };

    struct BranchTip { int x, z, dir, depth; };
    std::vector<BranchTip> frontier;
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
        int cx = tip.x, cz = tip.z, curDir = tip.dir, carved = 0;

        for (int s = 0; s < segLen; ++s) {
            int nx = cx + dirDX(curDir);
            int nz = cz + dirDZ(curDir);
            if (!insideMargin(nx, nz)) break;
            if (nx > GRID_SIZE - 4 && tip.depth > 1) break;
            if (grid[nx][nz].type != CellType::SOLID) break;
            if (countWalkableNeighbors(nx, nz) > 1) break;

            grid[nx][nz].type = CellType::UPPER_CORRIDOR;
            cx = nx; cz = nz; carved++;

            if (carved >= 2 && s < segLen - 1 && prob100(rng) < 38 && tip.depth < 4) {
                int perp1 = (curDir < 2) ? 2 : 0;
                int perp2 = oppDir(perp1);
                int bDir = (prob100(rng) < 50) ? perp1 : perp2;
                int bx = cx + dirDX(bDir), bz = cz + dirDZ(bDir);
                if (insideMargin(bx, bz) && grid[bx][bz].type == CellType::SOLID && countWalkableNeighbors(bx, bz) == 1) {
                    grid[bx][bz].type = CellType::UPPER_CORRIDOR;
                    frontier.push_back({bx, bz, bDir, tip.depth + 1});
                }
            }
        }

        if (carved >= 1 && tip.depth < 4) {
            int perp1 = (curDir < 2) ? 2 : 0;
            int perp2 = oppDir(perp1);
            if (prob100(rng) < 50) std::swap(perp1, perp2);
            int branchesToAdd = (prob100(rng) < 55) ? 2 : 1;
            int added = 0;
            for (int bDir : {perp1, perp2}) {
                if (added >= branchesToAdd) break;
                int bx = cx + dirDX(bDir), bz = cz + dirDZ(bDir);
                if (insideMargin(bx, bz) && grid[bx][bz].type == CellType::SOLID && countWalkableNeighbors(bx, bz) == 1) {
                    grid[bx][bz].type = CellType::UPPER_CORRIDOR;
                    frontier.push_back({bx, bz, bDir, tip.depth + 1});
                    added++;
                }
            }
        }
    }

    // Secondary 2x2 Upper Side Room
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

    // Primary Descending Ramp
    struct RampCandidate { int ux, uz, dir; };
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
                if (grid[r1x][r1z].isWalkable() || grid[r2x][r2z].isWalkable() ||
                    grid[lx][lz].isWalkable()   || grid[l2x][l2z].isWalkable()) continue;

                int p1 = (d < 2) ? 2 : 0;
                int p2 = oppDir(p1);
                bool sidesClear = true;
                for (int step = 1; step <= 3; ++step) {
                    int sx = x + dirDX(d) * step, sz = z + dirDZ(d) * step;
                    for (int pd : {p1, p2}) {
                        int tx = sx + dirDX(pd), tz = sz + dirDZ(pd);
                        if (!inBounds(tx, tz) || grid[tx][tz].isWalkable()) {
                            sidesClear = false;
                            break;
                        }
                    }
                    if (!sidesClear) break;
                }
                if (sidesClear) rampCands.push_back({x, z, d});
            }
        }
    }
    if (rampCands.empty()) return false;

    std::shuffle(rampCands.begin(), rampCands.end(), rng);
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
    grid[lx][lz].type   = CellType::LOWER_CORRIDOR;
    grid[l2x][l2z].type = CellType::LOWER_CORRIDOR;

    // Lower Sub-Level Corridors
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
        int cx = tip.x, cz = tip.z, curDir = tip.dir, carved = 0;
        for (int s = 0; s < segLen; ++s) {
            int nx = cx + dirDX(curDir), nz = cz + dirDZ(curDir);
            if (!insideMargin(nx, nz) || grid[nx][nz].type != CellType::SOLID) break;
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
            cx = nx; cz = nz; carved++;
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

    // Expand one lower area into 2x2 Damp Sub-Lobby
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
                        grid[x][z].type = grid[x+1][z].type = grid[x][z+1].type = grid[x+1][z+1].type = CellType::LOWER_LOBBY;
                        done = true;
                        break;
                    }
                }
            }
        }
        if (done) break;
    }

    // Optional second connecting ramp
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

    if (!validateLayout(spawnGX, spawnGZ)) return false;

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

    populateLightsAndProps(attemptSeed, spawnGX, spawnGZ);
    buildShadowGrid();
    markVisited(spawnPos.x, spawnPos.z);
    return true;
}

bool BackroomsWorld::validateLayout(int spawnGX, int spawnGZ) {
    bool reached[GRID_SIZE][GRID_SIZE] = {};
    std::queue<std::pair<int, int>> q;
    q.push({spawnGX, spawnGZ});
    reached[spawnGX][spawnGZ] = true;

    int reachedCount = 0, totalWalkable = 0, rampHighCount = 0, rampLowCount = 0, lowerWalkable = 0;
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

    if (reachedCount != totalWalkable || totalWalkable < 40) return false;
    if (rampHighCount < 1 || rampLowCount < 1 || lowerWalkable < 8) return false;

    int corridorRuns = 0;
    for (int z = 0; z < GRID_SIZE; ++z) {
        int run = 0;
        for (int x = 0; x < GRID_SIZE; ++x) {
            bool isCorr = (grid[x][z].type == CellType::UPPER_CORRIDOR ||
                           grid[x][z].type == CellType::LOWER_CORRIDOR ||
                           grid[x][z].isRamp());
            if (isCorr && (run == 0 || canTraverseEdge(x - 1, z, 0))) run++;
            else { if (run >= 2) corridorRuns++; run = isCorr ? 1 : 0; }
        }
        if (run >= 2) corridorRuns++;
    }
    for (int x = 0; x < GRID_SIZE; ++x) {
        int run = 0;
        for (int z = 0; z < GRID_SIZE; ++z) {
            bool isCorr = (grid[x][z].type == CellType::UPPER_CORRIDOR ||
                           grid[x][z].type == CellType::LOWER_CORRIDOR ||
                           grid[x][z].isRamp());
            if (isCorr && (run == 0 || canTraverseEdge(x, z - 1, 2))) run++;
            else { if (run >= 2) corridorRuns++; run = isCorr ? 1 : 0; }
        }
        if (run >= 2) corridorRuns++;
    }

    int turns = 0, branches = 0;
    for (int x = 0; x < GRID_SIZE; ++x) {
        for (int z = 0; z < GRID_SIZE; ++z) {
            if (grid[x][z].type != CellType::UPPER_CORRIDOR &&
                grid[x][z].type != CellType::LOWER_CORRIDOR) continue;
            bool e = canTraverseEdge(x, z, 0), w = canTraverseEdge(x, z, 1);
            bool s = canTraverseEdge(x, z, 2), n = canTraverseEdge(x, z, 3);
            int deg = (e ? 1 : 0) + (w ? 1 : 0) + (s ? 1 : 0) + (n ? 1 : 0);
            if (deg >= 3) branches++;
            if ((e || w) && (n || s)) turns++;
        }
    }

    if (corridorRuns < 8 || turns < 5 || branches < 2) return false;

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

    // 1. Dampness, missing ceiling tiles, and dangling plenum cables
    for (int x = 0; x < GRID_SIZE; ++x) {
        for (int z = 0; z < GRID_SIZE; ++z) {
            if (!grid[x][z].isWalkable()) continue;
            float baseDamp = grid[x][z].isLower() ? 0.68f : 0.24f;
            grid[x][z].dampness = clampf(baseDamp + (f01(rng) - 0.5f) * 0.36f, 0.05f, 1.0f);
            if (!grid[x][z].isRamp() && !(x == spawnGX && z == spawnGZ)) {
                if (f01(rng) < (grid[x][z].isLower() ? 0.16f : 0.09f)) {
                    grid[x][z].hasMissingCeilingTile = true;
                    if (grid[x][z].isLower() || f01(rng) < 0.45f) {
                        grid[x][z].hasHangingCables = true;
                    }
                }
            }
        }
    }

    // 2. Ceiling fluorescent troffers
    int flickerBudget = 5;
    int deadBudget = 4;

    auto addTroffer = [&](int gx, int gz, LightBehavior beh, bool alongX) {
        glm::vec2 c = cellCenterXZ(gx, gz);
        float ceilY = getCeilingHeight(c.x, c.y);
        LightFixture lf;
        lf.position = glm::vec3(c.x, ceilY - 0.04f, c.y);
        lf.axis = alongX ? glm::vec3(0.55f, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 0.55f);
        lf.gx = gx; lf.gz = gz;
        lf.phase = f01(rng) * 100.0f;
        lf.behavior = beh;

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
            lf.color = glm::vec3(0.76f, 0.96f, 0.84f);
            lf.intensity = 1.55f;
        } else {
            lf.color = glm::vec3(1.00f, 0.94f, 0.72f);
            lf.intensity = 1.85f;
        }
        lf.radius = 14.0f;

        if (beh == LightBehavior::FLICKER) {
            lf.intensity *= 0.90f;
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

            bool horiz = canTraverseEdge(x, z, 0) || canTraverseEdge(x, z, 1);
            bool vert  = canTraverseEdge(x, z, 2) || canTraverseEdge(x, z, 3);
            int deg = (canTraverseEdge(x, z, 0) ? 1 : 0) + (canTraverseEdge(x, z, 1) ? 1 : 0) +
                      (canTraverseEdge(x, z, 2) ? 1 : 0) + (canTraverseEdge(x, z, 3) ? 1 : 0);

            bool shouldPlace = isSpawn || isRampHigh || (!isRampLow && (deg >= 3 || (x + z) % 2 == 0));
            if (!shouldPlace) continue;

            LightBehavior beh = LightBehavior::STEADY;
            int distFromSpawn = std::abs(x - spawnGX) + std::abs(z - spawnGZ);
            if (!isSpawn && !isRampHigh && distFromSpawn >= 3) {
                float r = f01(rng);
                if (deadBudget > 0 && deg <= 2 && r < 0.14f) {
                    beh = LightBehavior::DEAD;
                    deadBudget--;
                } else if (flickerBudget > 0 && r < 0.32f) {
                    beh = LightBehavior::FLICKER;
                    flickerBudget--;
                }
            }
            bool alongX = horiz && !vert;
            addTroffer(x, z, beh, alongX);
        }
    }

    // 3. Architectural & storytelling props
    auto addProp = [&](PropType type, glm::vec3 pos, float yaw, glm::vec3 scale,
                       bool collidable, glm::vec2 halfExtXZ, float customParam = 0.0f) {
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
        p.customParam = customParam;
        props.push_back(p);
        if (collidable) {
            propColliders.push_back({p.aabbMinXZ, p.aabbMaxXZ});
        }
        stats.propCount++;
    };

    auto yawFacingDir = [](int d) -> float {
        if (d == 0) return PI * 0.5f;   // +X
        if (d == 1) return -PI * 0.5f;  // -X
        if (d == 2) return 0.0f;        // +Z
        return PI;                      // -Z
    };

    // 3a. Structural pillars in Upper Lobby corners (cast crisp shadows!)
    for (int dx : {-1, 1}) {
        for (int dz : {-1, 1}) {
            int px = spawnGX + dx;
            int pz = spawnGZ + dz;
            if (inBounds(px, pz) && grid[px][pz].type == CellType::UPPER_LOBBY) {
                if ((dx == -1 && dz == -1) || (dx == 1 && dz == 1)) {
                    glm::vec2 c = cellCenterXZ(px, pz);
                    glm::vec3 pos(c.x + dx * 0.52f, UPPER_FLOOR_Y, c.y + dz * 0.52f);
                    addProp(PropType::PILLAR, pos, 0.0f, glm::vec3(0.58f, UPPER_CEIL_Y - UPPER_FLOOR_Y, 0.58f),
                            true, glm::vec2(0.29f, 0.29f));
                }
            }
        }
    }

    // 3b. Drop-ceiling bulkhead beams framing lobby-to-corridor doorways
    for (int x = 1; x < GRID_SIZE - 1; ++x) {
        for (int z = 1; z < GRID_SIZE - 1; ++z) {
            if (grid[x][z].type != CellType::UPPER_LOBBY && grid[x][z].type != CellType::LOWER_LOBBY)
                continue;
            glm::vec2 c = cellCenterXZ(x, z);
            float cy = getCeilingHeight(c.x, c.y);
            for (int d = 0; d < 4; ++d) {
                if (!canTraverseEdge(x, z, d)) continue;
                int nx = x + dirDX(d), nz = z + dirDZ(d);
                if (grid[nx][nz].type == CellType::UPPER_CORRIDOR || grid[nx][nz].type == CellType::LOWER_CORRIDOR) {
                    glm::vec3 bPos(c.x + dirDX(d) * (CELL_SIZE * 0.5f), cy - 0.14f, c.y + dirDZ(d) * (CELL_SIZE * 0.5f));
                    float yaw = (d < 2) ? (PI * 0.5f) : 0.0f;
                    addProp(PropType::CEILING_BEAM, bPos, yaw, glm::vec3(CELL_SIZE, 0.28f, 0.22f), false, glm::vec2(0.0f));
                }
            }
        }
    }

    // 3c. Sloped metallic safety handrails along both side walls of every ramp
    for (int x = 1; x < GRID_SIZE - 1; ++x) {
        for (int z = 1; z < GRID_SIZE - 1; ++z) {
            if (grid[x][z].type != CellType::RAMP_HIGH) continue;
            int rd = grid[x][z].rampDir;
            int rx2 = x + dirDX(rd), rz2 = z + dirDZ(rd);
            if (!inBounds(rx2, rz2) || grid[rx2][rz2].type != CellType::RAMP_LOW) continue;

            glm::vec2 c1 = cellCenterXZ(x, z);
            glm::vec2 c2 = cellCenterXZ(rx2, rz2);
            glm::vec2 mid = (c1 + c2) * 0.5f;
            float midFloorY = (UPPER_FLOOR_Y + LOWER_FLOOR_Y) * 0.5f;
            float slopeAngle = std::atan2(LOWER_FLOOR_Y - UPPER_FLOOR_Y, 2.0f * CELL_SIZE); // negative ~ -0.33 rad

            // Local +X runs along descent direction rd
            float yaw = 0.0f;
            if (rd == 0) yaw = 0.0f;
            else if (rd == 1) yaw = PI;
            else if (rd == 2) yaw = -PI * 0.5f;
            else yaw = PI * 0.5f;

            // Left & right side offsets perpendicular to descent direction
            int p1 = (rd < 2) ? 2 : 0;
            float sideDist = CELL_SIZE * 0.5f - 0.10f;
            for (float sign : {-1.0f, 1.0f}) {
                glm::vec3 hPos(mid.x + dirDX(p1) * sideDist * sign,
                               midFloorY + 0.92f,
                               mid.y + dirDZ(p1) * sideDist * sign);
                addProp(PropType::RAMP_HANDRAIL, hPos, yaw, glm::vec3(2.0f * CELL_SIZE - 0.35f, 0.045f, 0.045f),
                        false, glm::vec2(0.0f), slopeAngle);
            }
        }
    }

    // Collect dead ends and junctions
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
            if (deg == 1) deadEnds.push_back({x, z, openD, grid[x][z].isLower(), dist});
            else if (deg >= 3) junctions.push_back({x, z});
        }
    }

    // 3d. Glowing Slit Door at deepest lower dead end + False Doors with Room Plaques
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
        float yaw = yawFacingDir(de.openDir);

        if (!placedSlitDoor) {
            addProp(PropType::GLOW_SLIT_DOOR, dPos, yaw, glm::vec3(1.15f, 2.25f, 0.14f), false, glm::vec2(0.0f));
            // Extinguish ceiling troffers in the slit door's blind alley so the cold cyan crack dominates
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
            LightFixture slitLight;
            slitLight.position = dPos + glm::vec3(dirDX(de.openDir) * 0.28f, 1.15f, dirDZ(de.openDir) * 0.28f);
            slitLight.axis = glm::vec3(0.0f, 0.85f, 0.0f);
            slitLight.color = glm::vec3(0.42f, 0.88f, 1.00f);
            slitLight.intensity = 1.95f;
            slitLight.radius = 11.0f;
            slitLight.phase = 0.0f;
            slitLight.behavior = LightBehavior::SLIT_CYAN;
            slitLight.gx = de.gx;
            slitLight.gz = de.gz;
            lights.push_back(slitLight);
            placedSlitDoor = true;
        } else if (falseDoorCount < 5) {
            addProp(PropType::FALSE_DOOR, dPos, yaw, glm::vec3(1.10f, 2.20f, 0.12f), false, glm::vec2(0.0f));
            // Eerie room number plaque mounted beside the sealed door
            int sideDir = (de.openDir < 2) ? 2 : 0;
            glm::vec3 pPos = dPos + glm::vec3(dirDX(sideDir) * 0.78f, 1.56f, dirDZ(sideDir) * 0.78f)
                                  + glm::vec3(dirDX(de.openDir) * 0.04f, 0.0f, dirDZ(de.openDir) * 0.04f);
            addProp(PropType::ROOM_PLAQUE, pPos, yaw, glm::vec3(0.24f, 0.12f, 0.02f), false, glm::vec2(0.0f),
                    static_cast<float>(falseDoorCount));
            falseDoorCount++;
        }
    }

    // 3e. Overhead Glowing Emerald Exit Arrow Signs at branches
    int signCount = 0;
    for (const auto& [jx, jz] : junctions) {
        if (signCount >= 3) break;
        glm::vec2 c = cellCenterXZ(jx, jz);
        float ceilY = getCeilingHeight(c.x, c.y);
        bool openNS = canTraverseEdge(jx, jz, 2) || canTraverseEdge(jx, jz, 3);
        float yaw = openNS ? 0.0f : (PI * 0.5f);
        glm::vec3 sPos(c.x, ceilY - 0.34f, c.y);
        addProp(PropType::EXIT_ARROW_SIGN, sPos, yaw, glm::vec3(0.76f, 0.28f, 0.08f), false, glm::vec2(0.0f));

        LightFixture signGlow;
        signGlow.position = sPos - glm::vec3(0.0f, 0.16f, 0.0f);
        signGlow.axis = openNS ? glm::vec3(0.26f, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 0.26f);
        signGlow.color = glm::vec3(0.26f, 0.96f, 0.54f);
        signGlow.intensity = 0.65f;
        signGlow.radius = 6.5f;
        signGlow.phase = f01(rng) * 30.0f;
        signGlow.behavior = LightBehavior::EXIT_EMERALD;
        signGlow.gx = jx;
        signGlow.gz = jz;
        lights.push_back(signGlow);
        signCount++;
    }

    // 3f. Solitary abandoned metal folding chairs (classic uncanny liminal motif!)
    int chairs = 0;
    // Always place one crooked folding chair in an Upper Lobby corner facing the wall!
    for (int dx : {-1, 1}) {
        for (int dz : {-1, 1}) {
            if (chairs >= 1) break;
            if (dx == -1 && dz == 1) {
                int cx = spawnGX + dx, cz = spawnGZ + dz;
                if (inBounds(cx, cz) && grid[cx][cz].type == CellType::UPPER_LOBBY) {
                    glm::vec2 c = cellCenterXZ(cx, cz);
                    glm::vec3 pos(c.x - 0.72f, UPPER_FLOOR_Y, c.y + 0.72f);
                    addProp(PropType::FOLDING_CHAIR, pos, 2.35f, glm::vec3(0.48f, 0.88f, 0.48f),
                            true, glm::vec2(0.26f, 0.26f));
                    chairs++;
                }
            }
        }
    }
    for (int x = 1; x < GRID_SIZE - 1 && chairs < 4; ++x) {
        for (int z = 1; z < GRID_SIZE - 1 && chairs < 4; ++z) {
            if (grid[x][z].type != CellType::LOWER_LOBBY && grid[x][z].type != CellType::UPPER_CORRIDOR) continue;
            if (x == spawnGX && z == spawnGZ) continue;
            for (int d = 0; d < 4; ++d) {
                if (!canTraverseEdge(x, z, d) && f01(rng) < 0.07f) {
                    glm::vec2 c = cellCenterXZ(x, z);
                    float fy = getFloorHeight(c.x, c.y);
                    float offset = CELL_SIZE * 0.5f - 0.52f;
                    glm::vec3 pos(c.x + dirDX(d) * offset, fy, c.y + dirDZ(d) * offset);
                    addProp(PropType::FOLDING_CHAIR, pos, yawFacingDir(d) + (f01(rng) - 0.5f) * 0.35f,
                            glm::vec3(0.48f, 0.88f, 0.48f), true, glm::vec2(0.26f, 0.26f));
                    chairs++;
                    break;
                }
            }
        }
    }

    // 3g. Yellow Wet Floor caution stands
    int wetSigns = 0;
    for (int x = 1; x < GRID_SIZE - 1 && wetSigns < 4; ++x) {
        for (int z = 1; z < GRID_SIZE - 1 && wetSigns < 4; ++z) {
            if (!grid[x][z].isWalkable() || grid[x][z].isRamp()) continue;
            if (x == spawnGX && z == spawnGZ) continue;
            for (int d = 0; d < 4; ++d) {
                if (!canTraverseEdge(x, z, d) && grid[x][z].dampness > 0.36f && f01(rng) < 0.18f) {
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

    // 3h. Weathered metal filing cabinets + stacked damp archive boxes
    int cabinets = 0;
    int boxes = 0;
    for (int x = 1; x < GRID_SIZE - 1; ++x) {
        for (int z = 1; z < GRID_SIZE - 1; ++z) {
            if (grid[x][z].type != CellType::UPPER_CORRIDOR &&
                grid[x][z].type != CellType::LOWER_CORRIDOR &&
                grid[x][z].type != CellType::LOWER_LOBBY) continue;
            for (int d = 0; d < 4; ++d) {
                if (!canTraverseEdge(x, z, d)) {
                    glm::vec2 c = cellCenterXZ(x, z);
                    float fy = getFloorHeight(c.x, c.y);
                    if (cabinets < 4 && f01(rng) < 0.06f) {
                        float offset = CELL_SIZE * 0.5f - 0.34f;
                        glm::vec3 pos(c.x + dirDX(d) * offset, fy, c.y + dirDZ(d) * offset);
                        float yaw = yawFacingDir(oppDir(d));
                        glm::vec2 halfExt = (d < 2) ? glm::vec2(0.28f, 0.48f) : glm::vec2(0.48f, 0.28f);
                        addProp(PropType::METAL_CABINET, pos, yaw + (f01(rng) - 0.5f) * 0.08f,
                                glm::vec3(0.88f, 1.55f, 0.48f), true, halfExt);
                        cabinets++;
                        break;
                    } else if (boxes < 5 && f01(rng) < 0.08f) {
                        float offset = CELL_SIZE * 0.5f - 0.42f;
                        glm::vec3 pos(c.x + dirDX(d) * offset, fy, c.y + dirDZ(d) * offset);
                        addProp(PropType::CARDBOARD_BOXES, pos, f01(rng) * 6.283f,
                                glm::vec3(0.54f, 0.72f, 0.48f), true, glm::vec2(0.30f, 0.30f));
                        boxes++;
                        break;
                    }
                }
            }
        }
    }

    // 3i. Wall electrical outlets, ventilation grilles & lower-level overhead conduit pipes
    for (int x = 1; x < GRID_SIZE - 1; ++x) {
        for (int z = 1; z < GRID_SIZE - 1; ++z) {
            if (!grid[x][z].isWalkable() || grid[x][z].isRamp()) continue;
            glm::vec2 c = cellCenterXZ(x, z);
            float fy = getFloorHeight(c.x, c.y);
            float cy = getCeilingHeight(c.x, c.y);

            if (grid[x][z].isLower()) {
                bool alongX = canTraverseEdge(x, z, 0) || canTraverseEdge(x, z, 1);
                float yaw = alongX ? 0.0f : (PI * 0.5f);
                glm::vec3 pipePos(c.x + (alongX ? 0.0f : 0.95f), cy - 0.16f, c.y + (alongX ? 0.95f : 0.0f));
                addProp(PropType::CONDUIT_PIPE, pipePos, yaw, glm::vec3(CELL_SIZE, 0.09f, 0.09f), false, glm::vec2(0.0f));
            }

            if (f01(rng) < 0.18f) {
                for (int d = 0; d < 4; ++d) {
                    if (!canTraverseEdge(x, z, d)) {
                        float wallDist = CELL_SIZE * 0.5f - 0.025f;
                        glm::vec3 vPos(c.x + dirDX(d) * wallDist, cy - 0.52f, c.y + dirDZ(d) * wallDist);
                        addProp(PropType::VENT_GRILLE, vPos, yawFacingDir(oppDir(d)),
                                glm::vec3(0.62f, 0.34f, 0.05f), false, glm::vec2(0.0f));
                        break;
                    }
                }
            }

            // Electrical wall outlets near baseboard (subtle realistic detail!)
            if (f01(rng) < 0.24f) {
                for (int d = 0; d < 4; ++d) {
                    if (!canTraverseEdge(x, z, d)) {
                        float wallDist = CELL_SIZE * 0.5f - 0.015f;
                        glm::vec3 oPos(c.x + dirDX(d) * wallDist, fy + 0.36f, c.y + dirDZ(d) * wallDist);
                        addProp(PropType::WALL_OUTLET, oPos, yawFacingDir(oppDir(d)),
                                glm::vec3(0.09f, 0.13f, 0.02f), false, glm::vec2(0.0f));
                        break;
                    }
                }
            }
        }
    }
}

void BackroomsWorld::buildShadowGrid() {
    shadowGrid.assign(SHADOW_GRID_RES * SHADOW_GRID_RES, 0);

    // Fill walkable cells with 255 (open air)
    for (int gx = 0; gx < GRID_SIZE; ++gx) {
        for (int gz = 0; gz < GRID_SIZE; ++gz) {
            if (!grid[gx][gz].isWalkable()) continue;
            for (int sx = 0; sx < SHADOW_SUBDIV; ++sx) {
                for (int sz = 0; sz < SHADOW_SUBDIV; ++sz) {
                    int px = gx * SHADOW_SUBDIV + sx;
                    int pz = gz * SHADOW_SUBDIV + sz;
                    shadowGrid[pz * SHADOW_GRID_RES + px] = 255;
                }
            }
        }
    }

    // Stamp thin opaque barrier along any closed edge between two walkable cells (e.g., ramp retaining walls)
    for (int gx = 0; gx < GRID_SIZE; ++gx) {
        for (int gz = 0; gz < GRID_SIZE; ++gz) {
            if (!grid[gx][gz].isWalkable()) continue;
            for (int d = 0; d < 4; ++d) {
                int nx = gx + dirDX(d), nz = gz + dirDZ(d);
                if (inBounds(nx, nz) && grid[nx][nz].isWalkable() && !canTraverseEdge(gx, gz, d)) {
                    if (d == 0) {
                        int px = (gx + 1) * SHADOW_SUBDIV - 1;
                        for (int sz = 0; sz < SHADOW_SUBDIV; ++sz)
                            shadowGrid[(gz * SHADOW_SUBDIV + sz) * SHADOW_GRID_RES + px] = 0;
                    } else if (d == 1) {
                        int px = gx * SHADOW_SUBDIV;
                        for (int sz = 0; sz < SHADOW_SUBDIV; ++sz)
                            shadowGrid[(gz * SHADOW_SUBDIV + sz) * SHADOW_GRID_RES + px] = 0;
                    } else if (d == 2) {
                        int pz = (gz + 1) * SHADOW_SUBDIV - 1;
                        for (int sx = 0; sx < SHADOW_SUBDIV; ++sx)
                            shadowGrid[pz * SHADOW_GRID_RES + (gx * SHADOW_SUBDIV + sx)] = 0;
                    } else {
                        int pz = gz * SHADOW_SUBDIV;
                        for (int sx = 0; sx < SHADOW_SUBDIV; ++sx)
                            shadowGrid[pz * SHADOW_GRID_RES + (gx * SHADOW_SUBDIV + sx)] = 0;
                    }
                }
            }
        }
    }

    // Stamp structural pillars & metal cabinets as shadow casters!
    float texelWorld = CELL_SIZE / static_cast<float>(SHADOW_SUBDIV);
    for (const auto& p : props) {
        if (p.type != PropType::PILLAR && p.type != PropType::METAL_CABINET) continue;
        int minX = std::max(0, static_cast<int>(std::floor(p.aabbMinXZ.x / texelWorld)));
        int maxX = std::min(SHADOW_GRID_RES - 1, static_cast<int>(std::floor(p.aabbMaxXZ.x / texelWorld)));
        int minZ = std::max(0, static_cast<int>(std::floor(p.aabbMinXZ.y / texelWorld)));
        int maxZ = std::min(SHADOW_GRID_RES - 1, static_cast<int>(std::floor(p.aabbMaxXZ.y / texelWorld)));
        for (int pz = minZ; pz <= maxZ; ++pz) {
            for (int px = minX; px <= maxX; ++px) {
                shadowGrid[pz * SHADOW_GRID_RES + px] = 0;
            }
        }
    }
}

glm::vec3 BackroomsWorld::resolveMovement(const glm::vec3& currentPos, const glm::vec3& desiredDelta) const {
    float nx = currentPos.x + desiredDelta.x;
    float nz = currentPos.z + desiredDelta.z;

    const int subSteps = 2;
    float curX = currentPos.x, curZ = currentPos.z;
    float stepX = (nx - curX) / subSteps;
    float stepZ = (nz - curZ) / subSteps;

    for (int step = 0; step < subSteps; ++step) {
        curX += stepX;
        curZ += stepZ;

        int gx, gz;
        worldToGrid(curX, curZ, gx, gz);
        if (!inBounds(gx, gz) || !grid[gx][gz].isWalkable()) {
            curX -= stepX;
            curZ -= stepZ;
            worldToGrid(curX, curZ, gx, gz);
        }

        for (int iter = 0; iter < 3; ++iter) {
            worldToGrid(curX, curZ, gx, gz);
            if (!inBounds(gx, gz)) break;

            float x0 = gx * CELL_SIZE, x1 = (gx + 1) * CELL_SIZE;
            float z0 = gz * CELL_SIZE, z1 = (gz + 1) * CELL_SIZE;

            if (!canTraverseEdge(gx, gz, 0)) curX = std::min(curX, x1 - PLAYER_RADIUS);
            if (!canTraverseEdge(gx, gz, 1)) curX = std::max(curX, x0 + PLAYER_RADIUS);
            if (!canTraverseEdge(gx, gz, 2)) curZ = std::min(curZ, z1 - PLAYER_RADIUS);
            if (!canTraverseEdge(gx, gz, 3)) curZ = std::max(curZ, z0 + PLAYER_RADIUS);

            for (int ox = -1; ox <= 1; ++ox) {
                for (int oz = -1; oz <= 1; ++oz) {
                    if (ox == 0 && oz == 0) continue;
                    int tx = gx + ox, tz = gz + oz;
                    bool block = !inBounds(tx, tz) || !grid[tx][tz].isWalkable();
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
        return 0.985f + 0.015f * std::sin(timeSec * 12.0f + lf.phase);
    }
    if (lf.behavior == LightBehavior::FLICKER) {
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
        float att = 1.0f / (1.0f + 0.18f * dist + 0.08f * dist * dist);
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

    // Shot 1: Spawn Lobby with structural pillars, bulkhead beam & corridor opening
    shots.push_back({"01_upper_lobby", "Upper Lobby, Pillars & Bulkhead Beam",
                     spawnPos, spawnYaw + 18.0f, -4.0f});

    // Shot 2: Long Upper Corridor vanishing into exponential fog
    {
        int bestX = -1, bestZ = -1, bestD = 0, bestLen = -1;
        for (int x = 1; x < GRID_SIZE - 1; ++x) {
            for (int z = 1; z < GRID_SIZE - 1; ++z) {
                if (grid[x][z].type != CellType::UPPER_CORRIDOR) continue;
                for (int d = 0; d < 4; ++d) {
                    int len = 0, cx = x, cz = z;
                    while (canTraverseEdge(cx, cz, d)) { cx += dirDX(d); cz += dirDZ(d); len++; }
                    if (len > bestLen) { bestLen = len; bestX = x; bestZ = z; bestD = d; }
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

    // Shot 3 & 4: Descending & Ascending Ramp with industrial safety handrails
    for (int x = 1; x < GRID_SIZE - 1; ++x) {
        bool found = false;
        for (int z = 1; z < GRID_SIZE - 1; ++z) {
            if (grid[x][z].type == CellType::RAMP_HIGH) {
                int rd = grid[x][z].rampDir;
                int ux = x - dirDX(rd), uz = z - dirDZ(rd);
                glm::vec2 c = cellCenterXZ(ux, uz);
                shots.push_back({"03_descending_ramp", "Descending Slope with Safety Handrails",
                                 glm::vec3(c.x, getFloorHeight(c.x, c.y) + PLAYER_EYE_HEIGHT, c.y),
                                 yawFromDir(rd), -14.0f});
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

    // Shot 5: Branching T-Junction with glowing emerald Exit Arrow Sign & props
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
                                     yawFromDir(oppDir(d)), 4.0f});
                    break;
                }
            }
            break;
        }
    }

    // Shot 6: Lower Damp Conduit Hall with dangling ceiling cables, wet floor sign & cold fog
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
                    if (len > bestLen) { bestLen = len; bestX = x; bestZ = z; bestD = d; }
                }
            }
        }
        if (bestX >= 0) {
            glm::vec2 c = cellCenterXZ(bestX, bestZ);
            shots.push_back({"06_lower_conduit_hall", "Lower Damp Conduit Hall & Dangling Cables",
                             glm::vec3(c.x, getFloorHeight(c.x, c.y) + PLAYER_EYE_HEIGHT, c.y),
                             yawFromDir(bestD), -3.0f});
        }
    }

    // Shot 7: Dead-Light Dark Shadow Zone (now with REAL wall shadow occlusion!)
    for (const auto& lf : lights) {
        if (lf.behavior == LightBehavior::DEAD) {
            // Skip slit door cell (covered by Shot 8)
            bool nearSlit = false;
            for (const auto& p : props) {
                if (p.type == PropType::GLOW_SLIT_DOOR) {
                    int sx, sz; worldToGrid(p.position.x, p.position.z, sx, sz);
                    if (std::abs(sx - lf.gx) + std::abs(sz - lf.gz) <= 1) nearSlit = true;
                }
            }
            if (nearSlit) continue;
            for (int d = 0; d < 4; ++d) {
                if (canTraverseEdge(lf.gx, lf.gz, d)) {
                    int nx = lf.gx + dirDX(d), nz = lf.gz + dirDZ(d);
                    glm::vec2 c = cellCenterXZ(nx, nz);
                    shots.push_back({"07_dead_light_shadow", "Burned-Out Fixture & Deep Wall-Occluded Shadow",
                                     glm::vec3(c.x, getFloorHeight(c.x, c.y) + PLAYER_EYE_HEIGHT, c.y),
                                     yawFromDir(oppDir(d)), 3.0f});
                    break;
                }
            }
            break;
        }
    }

    // Shot 8: Deep Dead-End Uncanny Glowing Slit Door with HDR Bloom & Volumetric Light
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
