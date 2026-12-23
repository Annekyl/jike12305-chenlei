#pragma once

#include "WorldGen.h"
#include <glm/glm.hpp>
#include <vector>

// Procedural material IDs consumed by shaders/scene.frag
enum MaterialID : int {
    MAT_WALLPAPER        = 0,
    MAT_CARPET           = 1,
    MAT_CEILING_TILE     = 2,
    MAT_METAL_FRAME      = 3,
    MAT_WOOD_TRIM        = 5,
    MAT_FALSE_DOOR       = 6,
    MAT_WET_FLOOR_SIGN   = 7,
    MAT_INDUSTRIAL_METAL = 8,
    MAT_GLOW_SLIT        = 9,
    MAT_EXIT_SIGN_FACE   = 10,
    MAT_PLENUM_VOID      = 11,
    MAT_CARDBOARD        = 12,
    MAT_WALL_OUTLET      = 13,
    MAT_ROOM_PLAQUE      = 14,
    MAT_DARK_CABLE       = 15,
    MAT_HAZARD_STRIP     = 16
};

struct Vertex {
    glm::vec3 pos;
    glm::vec3 normal;
    glm::vec2 uv;
    float materialId;
    float extra; // dampness / material variant
    float ao;    // Per-vertex geometric crevice ambient occlusion [0.35 .. 1.0]
};

struct MeshData {
    std::vector<Vertex> vertices;
};

struct DustParticle {
    glm::vec3 basePos;
    float phase;
    float size;
    float elevTag;
};

class GeometryBuilder {
public:
    static MeshData buildStaticWorld(const BackroomsWorld& world);
    static MeshData buildTrofferDiffuserUnit();
    static std::vector<DustParticle> buildDustMotes(const BackroomsWorld& world);
};
