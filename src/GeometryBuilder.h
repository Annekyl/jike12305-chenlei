#pragma once

#include "WorldGen.h"
#include <glm/glm.hpp>
#include <vector>

// Procedural material IDs consumed by shaders/scene.frag
enum MaterialID : int {
    MAT_WALLPAPER       = 0,
    MAT_CARPET          = 1,
    MAT_CEILING_TILE    = 2,
    MAT_METAL_FRAME     = 3,
    MAT_WOOD_TRIM       = 5,
    MAT_FALSE_DOOR      = 6,
    MAT_WET_FLOOR_SIGN  = 7,
    MAT_INDUSTRIAL_METAL= 8,
    MAT_GLOW_SLIT       = 9,
    MAT_EXIT_SIGN_FACE  = 10,
    MAT_PLENUM_VOID     = 11
};

struct Vertex {
    glm::vec3 pos;
    glm::vec3 normal;
    glm::vec2 uv;
    float materialId;
    float extra; // dampness / local tag
};

struct MeshData {
    std::vector<Vertex> vertices;
};

class GeometryBuilder {
public:
    // Generate 100% procedural 3D geometry for the entire Backrooms world
    static MeshData buildStaticWorld(const BackroomsWorld& world);

    // Generate a unit recessed fluorescent diffuser mesh for per-fixture emissive rendering
    static MeshData buildTrofferDiffuserUnit();
};
