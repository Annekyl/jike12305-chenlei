#version 330 core

in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vUV;
in float vMatId;
in float vExtra;
in float vAO;

out vec4 FragColor;

struct TubeLight {
    vec3 pos;
    vec3 axis;
    vec3 color;
    float intensity;
    int type; // 0=steady, 1=flicker, 2=dead, 3=exit_emerald, 4=slit_cyan
};

#define MAX_LIGHTS 16
uniform int uLightCount;
uniform TubeLight uLights[MAX_LIGHTS];

uniform sampler2D uShadowGridTex; // 100x100 procedural 2D wall+pillar shadow occupancy grid
uniform float uWorldSize;         // GRID_SIZE * CELL_SIZE

uniform vec3 uViewPos;
uniform vec3 uViewFront;
uniform float uTime;
uniform vec3 uFogColorUpper;
uniform vec3 uFogColorLower;
uniform float uFogDensity;
uniform bool uFlashlightOn;

// ------------------------------------------------------------------
// Procedural Hash, Value Noise, FBM & 2D SDF Primitives
// ------------------------------------------------------------------
float hash21(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

float valueNoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

float fbm(vec2 p) {
    float v = 0.0;
    float amp = 0.5;
    mat2 rot = mat2(0.80, 0.60, -0.60, 0.80);
    for (int i = 0; i < 4; ++i) {
        v += amp * valueNoise(p);
        p = rot * p * 2.03 + vec2(17.1, 31.7);
        amp *= 0.5;
    }
    return v;
}

float sdSegment(vec2 p, vec2 a, vec2 b) {
    vec2 pa = p - a, ba = b - a;
    float h = clamp(dot(pa, ba) / dot(ba, ba), 0.0, 1.0);
    return length(pa - ba * h);
}

float sdTriangle(vec2 p, vec2 p0, vec2 p1, vec2 p2) {
    vec2 e0 = p1 - p0, e1 = p2 - p1, e2 = p0 - p2;
    vec2 v0 = p - p0, v1 = p - p1, v2 = p - p2;
    vec2 pq0 = v0 - e0 * clamp(dot(v0, e0) / dot(e0, e0), 0.0, 1.0);
    vec2 pq1 = v1 - e1 * clamp(dot(v1, e1) / dot(e1, e1), 0.0, 1.0);
    vec2 pq2 = v2 - e2 * clamp(dot(v2, e2) / dot(e2, e2), 0.0, 1.0);
    float s = sign(e0.x * e2.y - e0.y * e2.x);
    vec2 d = min(min(vec2(dot(pq0, pq0), s * (v0.x * e0.y - v0.y * e0.x)),
                     vec2(dot(pq1, pq1), s * (v1.x * e1.y - v1.y * e1.x))),
                     vec2(dot(pq2, pq2), s * (v2.x * e2.y - v2.y * e2.x)));
    return -sqrt(d.x) * sign(d.y);
}

// 7-segment procedural digit (0..9, 10=dash) in local cell [-0.5..0.5]
float sdDigit7(vec2 p, int d) {
    // Segments: top(0), topL(1), topR(2), mid(3), botL(4), botR(5), bot(6)
    const int mask[11] = int[11](
        0x77, // 0
        0x24, // 1
        0x5D, // 2
        0x6D, // 3
        0x2E, // 4
        0x6B, // 5
        0x7B, // 6
        0x25, // 7
        0x7F, // 8
        0x6F, // 9
        0x08  // -
    );
    int m = mask[clamp(d, 0, 10)];
    float dist = 1e5;
    if ((m & 0x01) != 0) dist = min(dist, sdSegment(p, vec2(-0.22,  0.38), vec2( 0.22,  0.38)));
    if ((m & 0x02) != 0) dist = min(dist, sdSegment(p, vec2(-0.24,  0.34), vec2(-0.24,  0.03)));
    if ((m & 0x04) != 0) dist = min(dist, sdSegment(p, vec2( 0.24,  0.34), vec2( 0.24,  0.03)));
    if ((m & 0x08) != 0) dist = min(dist, sdSegment(p, vec2(-0.20,  0.00), vec2( 0.20,  0.00)));
    if ((m & 0x10) != 0) dist = min(dist, sdSegment(p, vec2(-0.24, -0.03), vec2(-0.24, -0.34)));
    if ((m & 0x20) != 0) dist = min(dist, sdSegment(p, vec2( 0.24, -0.03), vec2( 0.24, -0.34)));
    if ((m & 0x40) != 0) dist = min(dist, sdSegment(p, vec2(-0.22, -0.38), vec2( 0.22, -0.38)));
    return dist;
}

// ------------------------------------------------------------------
// Real-Time 2D Grid Shadow Visibility Raymarch (Walls & Pillars!)
// ------------------------------------------------------------------
float computeShadowVisibility(vec3 fragPos, vec3 geomN, vec3 lightPos) {
    // Slightly push origin into walkable room along wall normal so walls never self-shadow
    vec2 startXZ = fragPos.xz + geomN.xz * 0.24;
    vec2 endXZ   = lightPos.xz;
    vec2 delta   = endXZ - startXZ;
    float distXZ = length(delta);

    // Light directly overhead in the same cell is always unoccluded
    if (distXZ < 0.75) return 1.0;

    // Also block light between dramatically separated elevation floors when far away
    const int STEPS = 24;
    float vis = 1.0;
    for (int i = 1; i < STEPS; ++i) {
        float t = float(i) / float(STEPS);
        float st = mix(0.05, 0.95, t);
        vec2 sampleXZ = startXZ + delta * st;
        vec2 uv = sampleXZ / uWorldSize;
        float openVal = texture(uShadowGridTex, uv).r;
        // Smooth architectural penumbra via linear shadow-grid filtering
        float stepOcc = smoothstep(0.18, 0.78, openVal);
        vis *= mix(0.32, 1.0, stepOcc);
        if (vis < 0.04) return 0.04;
    }
    return vis;
}

// Screen-space procedural bump mapping (strictly fed smooth band-limited height fields!)
vec3 perturbNormalFromHeight(vec3 N, vec3 worldPos, float h, float strength) {
    vec3 dPosX = dFdx(worldPos);
    vec3 dPosY = dFdy(worldPos);
    float dHX = dFdx(h);
    float dHY = dFdy(h);

    vec3 r1 = cross(dPosY, N);
    vec3 r2 = cross(N, dPosX);
    float det = dot(dPosX, r1);
    if (abs(det) < 1e-7) return N;

    vec3 surfGrad = sign(det) * (dHX * r1 + dHY * r2);
    // Clamp max gradient to guarantee zero grazing-angle artifacts
    float gLen = length(surfGrad);
    if (gLen > 4.0) surfGrad *= (4.0 / gLen);
    return normalize(abs(det) * N - surfGrad * strength);
}

// ------------------------------------------------------------------
// Procedural Material Evaluators (Band-limited for silky anti-aliased realism!)
// ------------------------------------------------------------------
void evalWallpaper(out vec3 albedo, out float specStrength, out float shininess, out float matAO, out float bumpH) {
    vec2 wp = vec2(vWorldPos.x + vWorldPos.z, vWorldPos.y);
    float damp = clamp(vExtra, 0.0, 1.0);

    // Classic iconic Backrooms Level 0 warm mustard-ochre palette
    vec3 baseYellow = vec3(0.75, 0.64, 0.30);
    vec3 stripeDark = vec3(0.62, 0.52, 0.22);
    vec3 motifColor = vec3(0.51, 0.42, 0.17);

    // Vertical stripes (every 0.22m) with anti-aliased transition
    float stripeAA = clamp(fwidth(vUV.x * 4.545) * 2.5, 0.08, 0.45);
    float stripeWave = 0.5 + 0.5 * sin(vUV.x * 28.56);
    float stripe = smoothstep(0.5 - stripeAA, 0.5 + stripeAA, stripeWave);
    albedo = mix(stripeDark, baseYellow, stripe);

    // Vintage staggered damask/chevron wallpaper motif (band-limited fade at far distance)
    float motifFade = smoothstep(0.28, 0.04, fwidth(vUV.x * 4.545));
    float colIdx = floor(vUV.x * 4.545);
    float stagger = mod(colIdx, 2.0) * 0.5;
    vec2 cell = vec2(fract(vUV.x * 4.545) - 0.5, fract(vUV.y * 2.5 + stagger) - 0.5);
    float diamond = abs(cell.x * 1.45) + abs(cell.y * 0.92);
    float ring1 = smoothstep(0.036, 0.012, abs(diamond - 0.25));
    float arrow = smoothstep(0.026, 0.008, sdSegment(vec2(abs(cell.x), cell.y), vec2(0.0, 0.14), vec2(0.14, -0.02)));
    float stem  = smoothstep(0.022, 0.008, sdSegment(cell, vec2(0.0, -0.15), vec2(0.0, 0.12)));
    float motif = clamp(max(ring1 * 0.78, max(arrow, stem)), 0.0, 1.0) * motifFade;
    albedo = mix(albedo, motifColor, motif * 0.50);

    // Vertical paper strip seams every 0.80m
    float seam = smoothstep(0.012, 0.0, abs(fract(vUV.x * 1.25) - 0.5)) * smoothstep(0.18, 0.02, fwidth(vUV.x * 1.25));
    albedo *= (1.0 - seam * 0.14);

    // Smooth linen texture & macro aging blotches (zero high-freq aliasing!)
    float finePaper = valueNoise(vUV * 18.0);
    float ageNoise  = fbm(wp * 0.52);
    albedo *= (0.89 + 0.18 * ageNoise + (finePaper - 0.5) * 0.045);

    // Rising damp moisture stains along baseboard & subtle leaks near ceiling
    float stainNoise = fbm(wp * 1.25 + vec2(4.2, 1.7));
    float riseHeight = 0.34 + damp * 0.72 + (stainNoise - 0.5) * 0.48;
    float risingDamp = smoothstep(riseHeight, 0.07, vUV.y) * (0.38 + 0.58 * damp);
    float dripMask = smoothstep(2.55, 3.08, vUV.y) * smoothstep(0.54, 0.74, fbm(vec2(wp.x * 1.6, wp.y * 0.45)));
    float totalDamp = clamp(max(risingDamp * 0.75, dripMask * 0.55), 0.0, 0.72);
    vec3 rotTint = vec3(0.24, 0.21, 0.11);
    albedo = mix(albedo, rotTint, totalDamp);

    float lowerMask = smoothstep(-0.5, -1.7, vWorldPos.y);
    albedo = mix(albedo, albedo * vec3(0.82, 0.93, 0.87), lowerMask * 0.58);

    float floorAO = smoothstep(0.0, 0.30, vUV.y);
    float ceilAO  = smoothstep(3.12, 2.74, vUV.y);
    matAO = mix(0.58, 1.0, floorAO) * mix(0.68, 1.0, ceilAO);

    specStrength = 0.07 + totalDamp * 0.22;
    shininess = 20.0 + totalDamp * 38.0;
    // Smooth, band-limited embossed height (NO high-freq sin/hash!)
    bumpH = motif * 0.38 + stripeWave * 0.12 - seam * 0.45 + ageNoise * 0.25 + finePaper * 0.10;
}

void evalCarpet(out vec3 albedo, out float specStrength, out float shininess, out float matAO, out float bumpH) {
    bool isRamp = (vExtra > 1.5);
    float damp = isRamp ? (vExtra - 2.0) : vExtra;
    vec2 p = vWorldPos.xz;

    vec3 dryCarpet = vec3(0.53, 0.44, 0.21);
    vec3 wetCarpet = vec3(0.21, 0.19, 0.09);

    // Band-limited carpet weave (fades smoothly before Nyquist -> ZERO moire rings!)
    float fwWeave = max(fwidth(p.x * 14.0), fwidth(p.y * 14.0));
    float weaveVis = smoothstep(0.42, 0.08, fwWeave);
    float weaveX = 0.5 + 0.5 * sin(p.x * 84.0);
    float weaveZ = 0.5 + 0.5 * sin(p.y * 84.0);
    float weave  = mix(0.5, weaveX * 0.5 + weaveZ * 0.5, weaveVis);

    float tuft   = fbm(p * 4.2);
    float micro  = valueNoise(p * 24.0);

    albedo = dryCarpet * (0.86 + 0.10 * weave + (tuft - 0.5) * 0.14 + (micro - 0.5) * 0.06 * weaveVis);

    // Multi-scale soggy damp puddles (wet reflective sheen!)
    float puddleField = fbm(p * 0.46 + vec2(9.3, -3.1));
    float puddle = smoothstep(0.45 - damp * 0.18, 0.66 - damp * 0.12, puddleField);
    albedo = mix(albedo, wetCarpet, puddle * (0.58 + 0.32 * damp));

    // Commercial carpet tile seams (1.6m squares, anti-aliased)
    vec2 tileF = abs(fract(p / 1.6) - 0.5);
    float seamAA = clamp(max(fwidth(p.x / 1.6), fwidth(p.y / 1.6)) * 1.8, 0.004, 0.03);
    float seam = smoothstep(0.5 - seamAA * 2.0, 0.5 - seamAA * 0.4, max(tileF.x, tileF.y));
    albedo *= (1.0 - seam * 0.18);

    float ribH = 0.0;
    if (isRamp) {
        float ribAxis = (abs(vNormal.x) > abs(vNormal.z)) ? p.x : p.y;
        float rib = smoothstep(0.72, 0.92, abs(sin(ribAxis * 12.5)));
        albedo = mix(albedo, vec3(0.16, 0.15, 0.12), rib * 0.58);
        ribH = rib * 0.45;
    }

    float lowerMask = smoothstep(-0.5, -1.7, vWorldPos.y);
    albedo = mix(albedo, albedo * vec3(0.76, 0.90, 0.85), lowerMask * 0.52);

    specStrength = 0.06 + puddle * (0.46 + 0.22 * damp);
    shininess = mix(14.0, 84.0, puddle);
    matAO = 1.0 - seam * 0.12;
    // Smooth organic fiber + flat glossy puddles (ZERO speckled aliasing!)
    bumpH = mix(tuft * 0.55 + micro * 0.18 * weaveVis, 0.02, puddle * 0.90) - seam * 0.25 + ribH;
}

void evalCeiling(out vec3 albedo, out float specStrength, out float shininess, out float matAO, out float bumpH) {
    vec2 p = vWorldPos.xz;
    float damp = clamp(vExtra, 0.0, 1.0);

    // 0.64m x 0.64m suspended acoustic tile grid (anti-aliased)
    vec2 g = fract(p / 0.64);
    float edgeDist = min(min(g.x, 1.0 - g.x), min(g.y, 1.0 - g.y));
    float fwTile = clamp(max(fwidth(p.x / 0.64), fwidth(p.y / 0.64)) * 1.5, 0.006, 0.04);
    float tBar = smoothstep(0.028 + fwTile, 0.022 - fwTile * 0.5, edgeDist);
    float bevel = smoothstep(0.056 + fwTile, 0.032, edgeDist) * (1.0 - tBar);

    // Band-limited acoustic tile texture (smooth mineral pores -> ZERO salt-and-pepper shimmer!)
    float poreVis = smoothstep(0.28, 0.04, max(fwidth(p.x * 12.0), fwidth(p.y * 12.0)));
    float pores = smoothstep(0.68, 0.86, valueNoise(p * 34.0)) * poreVis;
    float grain = fbm(p * 6.5);
    vec3 tileCol = vec3(0.76, 0.74, 0.64) * (0.91 + 0.12 * grain - 0.16 * pores);

    // Organic brownish water-leak stain rings
    float leak = fbm(p * 0.50 + vec2(3.7, 8.1));
    float ring = smoothstep(0.055, 0.0, abs(leak - 0.62)) * 0.50 + smoothstep(0.57, 0.76, leak) * 0.36;
    tileCol = mix(tileCol, vec3(0.38, 0.31, 0.18), clamp(ring * (0.55 + damp), 0.0, 0.68));

    vec3 railCol = vec3(0.62, 0.61, 0.55);
    albedo = mix(tileCol * (1.0 - bevel * 0.14), railCol, tBar);

    specStrength = mix(0.05, 0.26, tBar);
    shininess = mix(12.0, 38.0, tBar);
    matAO = mix(1.0 - bevel * 0.18, 0.88, tBar);
    // Smooth T-bar bevel + subtle mineral grain bump (NO noisy step() spikes!)
    bumpH = tBar * 0.45 - bevel * 0.22 + grain * 0.18 - pores * 0.16;
}

void evalWoodTrim(out vec3 albedo, out float specStrength, out float shininess, out float matAO, out float bumpH) {
    float gNoise = fbm(vUV * vec2(2.5, 16.0));
    float grain = 0.5 + 0.5 * sin(vUV.x * 10.0 + gNoise * 5.5);
    albedo = mix(vec3(0.21, 0.14, 0.07), vec3(0.33, 0.23, 0.12), grain);
    specStrength = 0.20;
    shininess = 32.0;
    matAO = 0.90;
    bumpH = grain * 0.30;
}

void evalFalseDoor(out vec3 albedo, out float specStrength, out float shininess, out float matAO, out float bumpH) {
    vec3 baseCol = (vExtra > 0.35) ? vec3(0.18, 0.21, 0.20) : vec3(0.44, 0.43, 0.35);
    vec2 uv = vUV;
    float upperPanel = step(0.16, uv.x) * step(uv.x, 0.84) * step(0.54, uv.y) * step(uv.y, 0.88);
    float lowerPanel = step(0.16, uv.x) * step(uv.x, 0.84) * step(0.10, uv.y) * step(uv.y, 0.44);
    float bevelU = abs(max(abs(uv.x - 0.5) - 0.34, abs(uv.y - 0.71) - 0.17));
    float bevelL = abs(max(abs(uv.x - 0.5) - 0.34, abs(uv.y - 0.27) - 0.17));
    float groove = smoothstep(0.026, 0.005, min(bevelU, bevelL));
    float grime = fbm(uv * 8.0);
    albedo = baseCol * (0.88 + 0.16 * grime);
    albedo *= (1.0 - (upperPanel + lowerPanel) * 0.07 - groove * 0.30);
    specStrength = 0.22;
    shininess = 36.0;
    matAO = 1.0 - groove * 0.25;
    bumpH = -groove * 0.80 - (upperPanel + lowerPanel) * 0.25 + grime * 0.08;
}

void evalWetFloorSign(out vec3 albedo, out float specStrength, out float shininess, out float matAO, out float bumpH) {
    vec3 hazardYellow = vec3(0.88, 0.70, 0.07);
    vec3 darkInk      = vec3(0.07, 0.07, 0.06);
    float scuff = fbm(vUV * 14.0);
    albedo = hazardYellow * (0.88 + 0.16 * scuff);
    if (vExtra < 0.5) {
        vec2 p = vUV - vec2(0.5, 0.52);
        float dTri = sdTriangle(p, vec2(0.0, 0.23), vec2(-0.22, -0.15), vec2(0.22, -0.15));
        float triBorder = smoothstep(0.024, 0.012, abs(dTri));
        float exclBar = smoothstep(0.024, 0.014, sdSegment(p, vec2(0.0, 0.10), vec2(0.0, -0.04)));
        float exclDot = smoothstep(0.026, 0.016, length(p - vec2(0.0, -0.10)));
        float bar1 = smoothstep(0.016, 0.008, abs(p.y + 0.25)) * step(abs(p.x), 0.24);
        float bar2 = smoothstep(0.014, 0.006, abs(p.y + 0.31)) * step(abs(p.x), 0.18);
        float inkMask = clamp(max(max(triBorder, max(exclBar, exclDot)), max(bar1, bar2)), 0.0, 1.0);
        albedo = mix(albedo, darkInk, inkMask);
    }
    specStrength = 0.38;
    shininess = 52.0;
    matAO = 1.0;
    bumpH = scuff * 0.10;
}

void evalIndustrialMetal(out vec3 albedo, out float specStrength, out float shininess, out float matAO, out float bumpH) {
    float brush = fbm(vUV * vec2(24.0, 4.5));
    albedo = vec3(0.32, 0.35, 0.32) * (0.80 + 0.30 * brush);
    if (vExtra > 0.7) {
        float border = step(0.08, vUV.x) * step(vUV.x, 0.92) * step(0.10, vUV.y) * step(vUV.y, 0.90);
        float slat = smoothstep(0.32, 0.68, fract(vUV.y * 9.0));
        albedo = mix(albedo * 1.15, vec3(0.035, 0.04, 0.04), border * slat);
        matAO = mix(1.0, 0.40, border * slat);
        bumpH = -border * slat * 0.85;
    } else {
        matAO = 1.0;
        bumpH = brush * 0.18;
    }
    specStrength = 0.45;
    shininess = 56.0;
}

void evalCardboard(out vec3 albedo, out float specStrength, out float shininess, out float matAO, out float bumpH) {
    float fiber = fbm(vUV * 18.0);
    float corr  = 0.5 + 0.5 * sin(vUV.y * 65.0);
    vec3 kraft = vec3(0.46, 0.35, 0.20) * (0.86 + 0.22 * fiber + 0.04 * corr);
    // Horizontal brown packing tape seam across middle
    float tape = smoothstep(0.08, 0.06, abs(vUV.y - 0.50));
    vec3 tapeCol = vec3(0.34, 0.25, 0.14);
    // Soggy dark base
    float dampBot = smoothstep(0.32, 0.0, vUV.y) * 0.35;
    albedo = mix(kraft, tapeCol, tape * 0.72) * (1.0 - dampBot);
    specStrength = mix(0.06, 0.34, tape);
    shininess = mix(10.0, 42.0, tape);
    matAO = 0.95;
    bumpH = fiber * 0.25 + tape * 0.22;
}

void evalWallOutlet(out vec3 albedo, out float specStrength, out float shininess, out float matAO, out float bumpH) {
    vec2 p = vUV - vec2(0.5);
    albedo = vec3(0.76, 0.72, 0.58);
    // Beveled plate rim
    float rim = smoothstep(0.45, 0.49, max(abs(p.x), abs(p.y)));
    // Upper & lower duplex electrical socket slots
    float slots = 0.0;
    float sockY[2] = float[2](0.20, -0.20);
    for (int j = 0; j < 2; ++j) {
        float sy = sockY[j];
        float leftSlot  = step(abs(p.x + 0.11), 0.032) * step(abs(p.y - sy), 0.075);
        float rightSlot = step(abs(p.x - 0.11), 0.032) * step(abs(p.y - sy), 0.075);
        float groundPin = step(length(p - vec2(0.0, sy - 0.11)), 0.038);
        slots = max(slots, max(max(leftSlot, rightSlot), groundPin));
    }
    float screw = smoothstep(0.045, 0.025, length(p));
    albedo = mix(albedo * (1.0 - rim * 0.22), vec3(0.05, 0.05, 0.05), slots);
    albedo = mix(albedo, vec3(0.45, 0.44, 0.38), screw * 0.6);
    specStrength = 0.32;
    shininess = 48.0;
    matAO = 1.0 - slots * 0.5;
    bumpH = -slots * 0.7 - rim * 0.3;
}

void evalRoomPlaque(out vec3 albedo, out float specStrength, out float shininess, out float matAO, out float bumpH) {
    vec2 uv = vUV;
    vec3 bg = vec3(0.11, 0.12, 0.11);
    vec3 fg = vec3(0.78, 0.74, 0.58);
    float border = smoothstep(0.06, 0.03, min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y)));
    int code = int(floor(vExtra + 0.5));
    // Display uncanny institutional numbers like "0-00", "0-04", "0-12", "4-04"
    int d0 = (code == 3) ? 4 : 0;
    int d1 = 10; // dash
    int d2 = (code == 2) ? 1 : 0;
    int d3 = (code == 0) ? 0 : ((code == 1 || code == 3) ? 4 : 2);
    float g = 1e5;
    g = min(g, sdDigit7((uv - vec2(0.20, 0.5)) * vec2(5.2, 1.5), d0));
    g = min(g, sdDigit7((uv - vec2(0.40, 0.5)) * vec2(5.2, 1.5), d1));
    g = min(g, sdDigit7((uv - vec2(0.60, 0.5)) * vec2(5.2, 1.5), d2));
    g = min(g, sdDigit7((uv - vec2(0.80, 0.5)) * vec2(5.2, 1.5), d3));
    float textMask = smoothstep(0.075, 0.04, g);
    albedo = mix(bg, fg, max(border * 0.5, textMask));
    specStrength = 0.35;
    shininess = 48.0;
    matAO = 1.0;
    bumpH = textMask * 0.35;
}

void evalHazardStrip(out vec3 albedo, out float specStrength, out float shininess, out float matAO, out float bumpH) {
    float diag = fract((vUV.x + vUV.y * 1.4) * 3.8);
    float stripe = smoothstep(0.46, 0.52, diag);
    float wear = fbm(vUV * 12.0);
    vec3 yellow = vec3(0.84, 0.65, 0.08) * (0.82 + 0.24 * wear);
    vec3 black  = vec3(0.11, 0.11, 0.10) * (0.85 + 0.20 * wear);
    albedo = mix(black, yellow, stripe);
    specStrength = 0.25;
    shininess = 32.0;
    matAO = 0.94;
    bumpH = wear * 0.20;
}

void main() {
    int mat = int(floor(vMatId + 0.5));
    vec3 geomN = normalize(vNormal);
    vec3 V = normalize(uViewPos - vWorldPos);
    float viewDist = length(uViewPos - vWorldPos);

    float elevT = clamp((vWorldPos.y - (-1.4)) / 1.8, 0.0, 1.0);
    vec3 fogColor = mix(uFogColorLower, uFogColorUpper, elevT);
    float fogFactor = clamp(1.0 - exp(-pow(uFogDensity * viewDist, 2.0)), 0.0, 1.0);

    // High-HDR emissive special materials (will trigger real Gaussian Bloom!)
    if (mat == 9) {
        float core = 1.0 - abs(vUV.x - 0.5) * 1.3;
        float pulse = 0.92 + 0.08 * sin(uTime * 0.9);
        vec3 slitCol = vec3(1.10, 2.75, 3.20) * (0.75 + 0.85 * clamp(core, 0.0, 1.0)) * pulse;
        FragColor = vec4(mix(slitCol, fogColor, fogFactor * 0.55), 1.0);
        return;
    }

    if (mat == 10) {
        vec2 p = vUV - vec2(0.5);
        float frame = smoothstep(0.025, 0.010, abs(max(abs(p.x) - 0.43, abs(p.y) - 0.38)));
        float shaft = smoothstep(0.048, 0.032, sdSegment(p, vec2(-0.28, 0.0), vec2(0.22, 0.0)));
        float head1 = smoothstep(0.042, 0.026, sdSegment(p, vec2(0.06,  0.18), vec2(0.26, 0.0)));
        float head2 = smoothstep(0.042, 0.026, sdSegment(p, vec2(0.06, -0.18), vec2(0.26, 0.0)));
        float glyph = clamp(max(frame * 0.72, max(shaft, max(head1, head2))), 0.0, 1.0);

        float hum = 0.90 + 0.10 * sin(uTime * 1.8 + vWorldPos.x);
        vec3 bgCol = vec3(0.03, 0.16, 0.08);
        vec3 emCol = vec3(0.42, 2.45, 1.08) * hum;
        vec3 col = mix(bgCol, emCol, glyph);
        FragColor = vec4(mix(col, fogColor, fogFactor * 0.62), 1.0);
        return;
    }

    vec3 albedo = vec3(0.6);
    float specStrength = 0.10;
    float shininess = 18.0;
    float matAO = 1.0;
    float bumpH = 0.0;
    float bumpStrength = 0.065;

    if (mat == 0)      { evalWallpaper(albedo, specStrength, shininess, matAO, bumpH); bumpStrength = 0.016; }
    else if (mat == 1) { evalCarpet(albedo, specStrength, shininess, matAO, bumpH);    bumpStrength = 0.020; }
    else if (mat == 2) { evalCeiling(albedo, specStrength, shininess, matAO, bumpH);   bumpStrength = 0.018; }
    else if (mat == 3) { albedo = vec3(0.56, 0.58, 0.55); specStrength = 0.48; shininess = 64.0; matAO = 0.95; bumpH = 0.0; }
    else if (mat == 5) { evalWoodTrim(albedo, specStrength, shininess, matAO, bumpH);  bumpStrength = 0.018; }
    else if (mat == 6) { evalFalseDoor(albedo, specStrength, shininess, matAO, bumpH); bumpStrength = 0.028; }
    else if (mat == 7) { evalWetFloorSign(albedo, specStrength, shininess, matAO, bumpH); bumpStrength = 0.010; }
    else if (mat == 8) { evalIndustrialMetal(albedo, specStrength, shininess, matAO, bumpH); bumpStrength = 0.022; }
    else if (mat == 11){ albedo = vec3(0.025, 0.026, 0.023); specStrength = 0.02; shininess = 8.0; matAO = 0.45; }
    else if (mat == 12){ evalCardboard(albedo, specStrength, shininess, matAO, bumpH); bumpStrength = 0.018; }
    else if (mat == 13){ evalWallOutlet(albedo, specStrength, shininess, matAO, bumpH); bumpStrength = 0.015; }
    else if (mat == 14){ evalRoomPlaque(albedo, specStrength, shininess, matAO, bumpH); bumpStrength = 0.012; }
    else if (mat == 15){ albedo = vec3(0.055, 0.060, 0.055); specStrength = 0.24; shininess = 32.0; matAO = 0.85; }
    else if (mat == 16){ evalHazardStrip(albedo, specStrength, shininess, matAO, bumpH); bumpStrength = 0.014; }

    // Apply procedural bump normal perturbation (faded slightly at far distances to prevent shimmer)
    float bumpFade = smoothstep(18.0, 2.0, viewDist);
    vec3 N = (bumpH != 0.0 && bumpFade > 0.01)
             ? perturbNormalFromHeight(geomN, vWorldPos, bumpH, bumpStrength * bumpFade)
             : geomN;

    // Combine geometric concave corner AO (vAO) with material crevice AO (matAO)
    float totalAO = clamp(vAO * matAO, 0.25, 1.0);

    // Subtle elevation-shifted ambient bounce (low enough for genuine moody dead-light corridors)
    vec3 ambientColor = mix(vec3(0.024, 0.036, 0.032), vec3(0.044, 0.040, 0.026), elevT);
    vec3 litColor = albedo * ambientColor * totalAO;

    float NdotV = max(dot(N, V), 0.001);
    float fresnel = specStrength + (1.0 - specStrength) * pow(1.0 - NdotV, 4.0) * specStrength;

    // Accumulate multi-light fluorescent tube lights with REAL 2D grid shadow raymarching!
    for (int i = 0; i < uLightCount; ++i) {
        TubeLight L = uLights[i];
        if (L.intensity <= 0.001) continue;

        vec3 a = L.pos - L.axis;
        vec3 b = L.pos + L.axis;
        vec3 ab = b - a;
        float abLenSq = dot(ab, ab);
        float t = (abLenSq > 1e-5) ? clamp(dot(vWorldPos - a, ab) / abLenSq, 0.0, 1.0) : 0.5;
        vec3 lightPt = a + ab * t;

        vec3 toLight = lightPt - vWorldPos;
        float dist = length(toLight);
        if (dist > 14.5) continue;
        vec3 Ldir = toLight / max(dist, 0.0001);

        // Real wall & pillar shadow occlusion test!
        float shadowVis = computeShadowVisibility(vWorldPos, geomN, lightPt);
        if (shadowVis <= 0.01) continue;

        float att = 1.0 / (1.0 + 0.16 * dist + 0.095 * dist * dist);
        att *= smoothstep(14.5, 5.2, dist);

        float cone = 1.0;
        if (L.type == 0 || L.type == 1) {
            float downCos = -Ldir.y;
            cone = 0.26 + 0.74 * smoothstep(-0.18, 0.54, downCos);
        }

        float NdotL = dot(N, Ldir);
        float diff = max(NdotL, 0.0) * 0.88 + clamp(NdotL * 0.5 + 0.5, 0.0, 1.0) * 0.12;

        vec3 H = normalize(Ldir + V);
        float spec = pow(max(dot(N, H), 0.0), shininess) * fresnel * step(0.0, NdotL);

        vec3 radiance = L.color * (L.intensity * att * cone * shadowVis);
        litColor += (albedo * diff + vec3(spec) * 1.15) * radiance * totalAO;
    }

    // Optional handheld utility torch (F key)
    if (uFlashlightOn) {
        vec3 toCam = uViewPos - vWorldPos;
        float dCam = length(toCam);
        vec3 Ldir = toCam / max(dCam, 0.0001);
        float theta = dot(-Ldir, normalize(uViewFront));
        float spot = smoothstep(0.86, 0.96, theta);
        float att = 1.0 / (1.0 + 0.14 * dCam + 0.055 * dCam * dCam);
        float diff = max(dot(N, Ldir), 0.0);
        vec3 H = normalize(Ldir + V);
        float spec = pow(max(dot(N, H), 0.0), shininess) * fresnel;
        litColor += (albedo * diff + vec3(spec)) * vec3(1.0, 0.93, 0.76) * (1.45 * spot * att);
    }

    vec3 finalCol = mix(litColor, fogColor, fogFactor);
    FragColor = vec4(finalCol, 1.0);
}
