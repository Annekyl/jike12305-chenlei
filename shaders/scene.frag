#version 330 core

in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vUV;
in float vMatId;
in float vExtra;

out vec4 FragColor;

struct TubeLight {
    vec3 pos;
    vec3 axis;      // Half-extent of the fluorescent tube
    vec3 color;
    float intensity;
    int type;       // 0=steady, 1=flicker, 2=dead, 3=exit_emerald, 4=slit_cyan
};

#define MAX_LIGHTS 16
uniform int uLightCount;
uniform TubeLight uLights[MAX_LIGHTS];

uniform vec3 uViewPos;
uniform vec3 uViewFront;
uniform float uTime;
uniform vec3 uFogColorUpper;
uniform vec3 uFogColorLower;
uniform float uFogDensity;
uniform bool uFlashlightOn;

// ------------------------------------------------------------------
// Procedural Hash & Value Noise / FBM (Zero external image textures)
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

// Signed distance to a line segment in 2D
float sdSegment(vec2 p, vec2 a, vec2 b) {
    vec2 pa = p - a, ba = b - a;
    float h = clamp(dot(pa, ba) / dot(ba, ba), 0.0, 1.0);
    return length(pa - ba * h);
}

// Signed distance to a triangle (for procedural Wet Floor sign icon)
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

// ------------------------------------------------------------------
// Procedural Material Evaluators
// ------------------------------------------------------------------
void evalWallpaper(out vec3 albedo, out float specStrength, out float shininess, out float ao) {
    vec2 wp = vec2(vWorldPos.x + vWorldPos.z, vWorldPos.y);
    float damp = clamp(vExtra, 0.0, 1.0);

    // Classic Level 0 mono-yellow wallpaper base
    vec3 baseYellow = vec3(0.75, 0.65, 0.31);
    vec3 stripeDark = vec3(0.64, 0.54, 0.24);
    vec3 motifColor = vec3(0.56, 0.47, 0.20);

    // Vertical stripes (every 0.22m)
    float stripe = smoothstep(0.35, 0.65, 0.5 + 0.5 * sin(vUV.x * 28.56));
    albedo = mix(stripeDark, baseYellow, stripe);

    // Classic Backrooms repeating chevron/diamond damask motif
    vec2 cell = vec2(fract(vUV.x * 4.545) - 0.5, fract(vUV.y * 2.8) - 0.5);
    float diamond = abs(cell.x * 1.45) + abs(cell.y * 0.95);
    float ring1 = smoothstep(0.036, 0.012, abs(diamond - 0.26));
    float arrow = smoothstep(0.028, 0.008, sdSegment(vec2(abs(cell.x), cell.y), vec2(0.0, 0.14), vec2(0.14, -0.02)));
    float stem  = smoothstep(0.024, 0.008, sdSegment(cell, vec2(0.0, -0.16), vec2(0.0, 0.12)));
    float motif = clamp(max(ring1 * 0.78, max(arrow, stem)), 0.0, 1.0);
    albedo = mix(albedo, motifColor, motif * 0.56);

    // Subtle vertical wallpaper seam every 0.80m
    float seam = smoothstep(0.009, 0.0, abs(fract(vUV.x * 1.25) - 0.5));
    albedo *= (1.0 - seam * 0.12);

    // Paper fiber micro-grain + large aging stain blotches
    float grain = (hash21(floor(vUV * 120.0)) - 0.5) * 0.04;
    float ageNoise = fbm(wp * 0.55);
    albedo *= (0.90 + 0.18 * ageNoise + grain);

    // Rising damp moisture stains along lower wall & damp zones
    float stainNoise = fbm(wp * 1.15 + vec2(4.2, 1.7));
    float riseHeight = 0.35 + damp * 0.65 + (stainNoise - 0.5) * 0.45;
    float risingDamp = smoothstep(riseHeight, 0.08, vUV.y) * (0.35 + 0.55 * damp);
    vec3 rotTint = vec3(0.28, 0.25, 0.14);
    albedo = mix(albedo, rotTint, clamp(risingDamp * 0.72, 0.0, 0.68));

    // Cooler aged pallor on lower sub-level walls
    float lowerMask = smoothstep(-0.6, -1.7, vWorldPos.y);
    albedo = mix(albedo, albedo * vec3(0.84, 0.94, 0.88), lowerMask * 0.55);

    // Subtle floor & ceiling crevice AO
    float floorAO = smoothstep(0.0, 0.28, vUV.y);
    float ceilAO  = smoothstep(3.12, 2.72, vUV.y);
    ao = mix(0.62, 1.0, floorAO) * mix(0.70, 1.0, ceilAO);

    specStrength = 0.06 + risingDamp * 0.16;
    shininess = 18.0 + risingDamp * 28.0;
}

void evalCarpet(out vec3 albedo, out float specStrength, out float shininess, out float ao) {
    bool isRamp = (vExtra > 1.5);
    float damp = isRamp ? (vExtra - 2.0) : vExtra;
    vec2 p = vWorldPos.xz;

    // Soggy woven loop-pile mustard carpet
    vec3 dryCarpet = vec3(0.54, 0.45, 0.22);
    vec3 wetCarpet = vec3(0.25, 0.22, 0.11);

    float weaveX = 0.5 + 0.5 * sin(p.x * 72.0);
    float weaveZ = 0.5 + 0.5 * sin(p.y * 72.0);
    float weave  = mix(weaveX, weaveZ, 0.5);
    float speck  = hash21(floor(p * 85.0));

    albedo = dryCarpet * (0.86 + 0.16 * weave + (speck - 0.5) * 0.12);

    // Multi-scale soggy damp puddles (FBM)
    float puddleField = fbm(p * 0.48 + vec2(9.3, -3.1));
    float puddle = smoothstep(0.46 - damp * 0.18, 0.68 - damp * 0.12, puddleField);
    albedo = mix(albedo, wetCarpet, puddle * (0.55 + 0.35 * damp));

    // Subtle carpet tile seam grid (1.6m squares)
    vec2 tileF = abs(fract(p / 1.6) - 0.5);
    float seam = smoothstep(0.492, 0.50, max(tileF.x, tileF.y));
    albedo *= (1.0 - seam * 0.18);

    // Anti-slip rubber traction ribs on sloped ramps
    if (isRamp) {
        float ribAxis = (abs(vNormal.x) > abs(vNormal.z)) ? p.x : p.y;
        float rib = smoothstep(0.75, 0.92, abs(sin(ribAxis * 12.0)));
        albedo = mix(albedo, vec3(0.18, 0.17, 0.13), rib * 0.55);
    }

    // Lower sub-level carpet is colder and wetter
    float lowerMask = smoothstep(-0.6, -1.7, vWorldPos.y);
    albedo = mix(albedo, albedo * vec3(0.78, 0.90, 0.86), lowerMask * 0.5);

    specStrength = 0.05 + puddle * (0.34 + 0.20 * damp);
    shininess = mix(12.0, 56.0, puddle);
    ao = 1.0;
}

void evalCeiling(out vec3 albedo, out float specStrength, out float shininess, out float ao) {
    vec2 p = vWorldPos.xz;
    float damp = clamp(vExtra, 0.0, 1.0);

    // 0.64m x 0.64m acoustic suspended drop-ceiling grid
    vec2 g = fract(p / 0.64);
    float edgeDist = min(min(g.x, 1.0 - g.x), min(g.y, 1.0 - g.y));
    float tBar = smoothstep(0.036, 0.022, edgeDist);

    // Mineral fiber acoustic tile micro-pitting
    float pits = step(0.84, hash21(floor(p * 65.0)));
    float fine = hash21(floor(p * 110.0));
    vec3 tileCol = vec3(0.76, 0.74, 0.64) * (0.94 + 0.08 * fine - 0.14 * pits);

    // Eerie water-leak stain rings on aged tiles
    float leak = fbm(p * 0.52 + vec2(3.7, 8.1));
    float ring = smoothstep(0.06, 0.0, abs(leak - 0.62)) * 0.45 + smoothstep(0.58, 0.76, leak) * 0.35;
    tileCol = mix(tileCol, vec3(0.42, 0.35, 0.21), clamp(ring * (0.5 + damp), 0.0, 0.65));

    // Metallic T-bar rail
    vec3 railCol = vec3(0.62, 0.61, 0.55);
    albedo = mix(tileCol, railCol, tBar);

    specStrength = mix(0.04, 0.22, tBar);
    shininess = mix(10.0, 32.0, tBar);
    ao = mix(1.0, 0.85, tBar);
}

void evalWoodTrim(out vec3 albedo, out float specStrength, out float shininess, out float ao) {
    float grain = 0.5 + 0.5 * sin(vUV.x * 9.0 + fbm(vUV * vec2(2.0, 14.0)) * 5.0);
    albedo = mix(vec3(0.24, 0.17, 0.09), vec3(0.35, 0.25, 0.13), grain);
    specStrength = 0.14;
    shininess = 24.0;
    ao = 0.92;
}

void evalFalseDoor(out vec3 albedo, out float specStrength, out float shininess, out float ao) {
    // Institutional pale olive-grey painted office door with recessed panels
    vec3 baseCol = (vExtra > 0.3) ? vec3(0.20, 0.22, 0.21) : vec3(0.46, 0.45, 0.37);
    vec2 uv = vUV;
    // Upper and lower recessed decorative rectangles
    float upperPanel = step(0.16, uv.x) * step(uv.x, 0.84) * step(0.54, uv.y) * step(uv.y, 0.88);
    float lowerPanel = step(0.16, uv.x) * step(uv.x, 0.84) * step(0.10, uv.y) * step(uv.y, 0.44);
    float bevelU = abs(max(abs(uv.x - 0.5) - 0.34, abs(uv.y - 0.71) - 0.17));
    float bevelL = abs(max(abs(uv.x - 0.5) - 0.34, abs(uv.y - 0.27) - 0.17));
    float groove = smoothstep(0.022, 0.005, min(bevelU, bevelL));

    float grime = fbm(uv * 7.0);
    albedo = baseCol * (0.90 + 0.14 * grime);
    albedo *= (1.0 - (upperPanel + lowerPanel) * 0.06 - groove * 0.26);
    specStrength = 0.16;
    shininess = 28.0;
    ao = 1.0 - groove * 0.2;
}

void evalWetFloorSign(out vec3 albedo, out float specStrength, out float shininess, out float ao) {
    vec3 hazardYellow = vec3(0.86, 0.69, 0.08);
    vec3 darkInk      = vec3(0.08, 0.08, 0.07);
    float scuff = fbm(vUV * 12.0);
    albedo = hazardYellow * (0.88 + 0.16 * scuff);

    if (vExtra < 0.5) {
        // Procedural SDF warning triangle + exclamation mark in center of A-frame
        vec2 p = vUV - vec2(0.5, 0.52);
        float dTri = sdTriangle(p, vec2(0.0, 0.23), vec2(-0.22, -0.15), vec2(0.22, -0.15));
        float triBorder = smoothstep(0.024, 0.012, abs(dTri));
        float exclBar = smoothstep(0.024, 0.014, sdSegment(p, vec2(0.0, 0.10), vec2(0.0, -0.04)));
        float exclDot = smoothstep(0.026, 0.016, length(p - vec2(0.0, -0.10)));
        // Horizontal caution bars below triangle
        float bar1 = smoothstep(0.016, 0.008, abs(p.y + 0.25)) * step(abs(p.x), 0.24);
        float bar2 = smoothstep(0.014, 0.006, abs(p.y + 0.31)) * step(abs(p.x), 0.18);
        float inkMask = clamp(max(max(triBorder, max(exclBar, exclDot)), max(bar1, bar2)), 0.0, 1.0);
        albedo = mix(albedo, darkInk, inkMask);
    }

    specStrength = 0.32;
    shininess = 42.0;
    ao = 1.0;
}

void evalIndustrialMetal(out vec3 albedo, out float specStrength, out float shininess, out float ao) {
    float brush = fbm(vUV * vec2(22.0, 4.0));
    albedo = vec3(0.32, 0.35, 0.32) * (0.82 + 0.28 * brush);

    if (vExtra > 0.7) {
        // Ventilation grille: dark metal border + horizontal louver slots
        float border = step(0.08, vUV.x) * step(vUV.x, 0.92) * step(0.10, vUV.y) * step(vUV.y, 0.90);
        float slat = smoothstep(0.35, 0.65, fract(vUV.y * 9.0));
        albedo = mix(albedo * 1.15, vec3(0.04, 0.05, 0.05), border * slat);
        ao = mix(1.0, 0.45, border * slat);
    } else {
        ao = 1.0;
    }
    specStrength = 0.36;
    shininess = 44.0;
}

void main() {
    int mat = int(floor(vMatId + 0.5));
    vec3 N = normalize(vNormal);
    vec3 V = normalize(uViewPos - vWorldPos);
    float viewDist = length(uViewPos - vWorldPos);

    // Elevation-driven fog color shift (warm sickly ochre upper -> cold damp slate lower)
    float elevT = clamp((vWorldPos.y - (-1.4)) / 1.8, 0.0, 1.0);
    vec3 fogColor = mix(uFogColorLower, uFogColorUpper, elevT);
    float fogFactor = 1.0 - exp(-pow(uFogDensity * viewDist, 2.0));
    fogFactor = clamp(fogFactor, 0.0, 1.0);

    // Emissive special materials (Uncanny Slit Door & Procedural Exit Sign)
    if (mat == 9) {
        // Razor-thin glowing cold cyan-white crack
        float core = 1.0 - abs(vUV.x - 0.5) * 1.4;
        float pulse = 0.92 + 0.08 * sin(uTime * 0.9);
        vec3 slitCol = vec3(0.75, 1.85, 2.15) * (0.7 + 0.8 * clamp(core, 0.0, 1.0)) * pulse;
        FragColor = vec4(mix(slitCol, fogColor, fogFactor * 0.65), 1.0);
        return;
    }

    if (mat == 10) {
        // Procedural glowing emerald directional arrow sign (zero external textures)
        vec2 p = vUV - vec2(0.5);
        // Outer luminous frame
        float frame = smoothstep(0.025, 0.010, abs(max(abs(p.x) - 0.43, abs(p.y) - 0.38)));
        // Crisp right-pointing arrow shaft + head
        float shaft = smoothstep(0.048, 0.032, sdSegment(p, vec2(-0.28, 0.0), vec2(0.22, 0.0)));
        float head1 = smoothstep(0.042, 0.026, sdSegment(p, vec2(0.06,  0.18), vec2(0.26, 0.0)));
        float head2 = smoothstep(0.042, 0.026, sdSegment(p, vec2(0.06, -0.18), vec2(0.26, 0.0)));
        float glyph = clamp(max(frame * 0.7, max(shaft, max(head1, head2))), 0.0, 1.0);

        float hum = 0.90 + 0.10 * sin(uTime * 1.8 + vWorldPos.x);
        vec3 bgCol = vec3(0.03, 0.14, 0.07);
        vec3 emCol = vec3(0.32, 1.65, 0.78) * hum;
        vec3 col = mix(bgCol, emCol, glyph);
        FragColor = vec4(mix(col, fogColor, fogFactor * 0.72), 1.0);
        return;
    }

    vec3 albedo = vec3(0.6);
    float specStrength = 0.1;
    float shininess = 16.0;
    float ao = 1.0;

    if (mat == 0)      evalWallpaper(albedo, specStrength, shininess, ao);
    else if (mat == 1) evalCarpet(albedo, specStrength, shininess, ao);
    else if (mat == 2) evalCeiling(albedo, specStrength, shininess, ao);
    else if (mat == 3) { albedo = vec3(0.50, 0.51, 0.48); specStrength = 0.35; shininess = 40.0; ao = 0.95; }
    else if (mat == 5) evalWoodTrim(albedo, specStrength, shininess, ao);
    else if (mat == 6) evalFalseDoor(albedo, specStrength, shininess, ao);
    else if (mat == 7) evalWetFloorSign(albedo, specStrength, shininess, ao);
    else if (mat == 8) evalIndustrialMetal(albedo, specStrength, shininess, ao);
    else if (mat == 11){ albedo = vec3(0.035, 0.036, 0.032); specStrength = 0.02; shininess = 8.0; ao = 0.5; }

    // Very low ambient bounce so dead-light corridors genuinely sink into eerie darkness
    vec3 ambientColor = mix(vec3(0.022, 0.032, 0.028), vec3(0.040, 0.038, 0.025), elevT);
    vec3 litColor = albedo * ambientColor * ao;

    // Accumulate multi-light fluorescent tube / area lights with distance attenuation
    for (int i = 0; i < uLightCount; ++i) {
        TubeLight L = uLights[i];
        if (L.intensity <= 0.001) continue;

        // Closest point on fluorescent tube segment [L.pos - L.axis, L.pos + L.axis]
        vec3 a = L.pos - L.axis;
        vec3 b = L.pos + L.axis;
        vec3 ab = b - a;
        float abLenSq = dot(ab, ab);
        float t = (abLenSq > 1e-5) ? clamp(dot(vWorldPos - a, ab) / abLenSq, 0.0, 1.0) : 0.5;
        vec3 lightPt = a + ab * t;

        vec3 toLight = lightPt - vWorldPos;
        float dist = length(toLight);
        vec3 Ldir = toLight / max(dist, 0.0001);

        // Physically motivated inverse-quadratic distance attenuation with soft cutoff
        float att = 1.0 / (1.0 + 0.18 * dist + 0.115 * dist * dist);
        att *= smoothstep(13.5, 5.0, dist);

        // Recessed ceiling troffers cast light primarily downward (soft ceiling bounce)
        float cone = 1.0;
        if (L.type == 0 || L.type == 1) {
            float downCos = -Ldir.y; // >0 when fragment is below fixture
            cone = 0.28 + 0.72 * smoothstep(-0.18, 0.52, downCos);
        }

        // Wrapped half-Lambert diffuse + Blinn-Phong specular
        float NdotL = dot(N, Ldir);
        float diff = max(NdotL, 0.0) * 0.86 + clamp(NdotL * 0.5 + 0.5, 0.0, 1.0) * 0.14;

        vec3 H = normalize(Ldir + V);
        float spec = pow(max(dot(N, H), 0.0), shininess) * specStrength * step(0.0, NdotL);

        vec3 radiance = L.color * (L.intensity * att * cone);
        litColor += (albedo * diff + vec3(spec)) * radiance * ao;
    }

    // Optional dim handheld utility torch (toggled via F key)
    if (uFlashlightOn) {
        vec3 toCam = uViewPos - vWorldPos;
        float dCam = length(toCam);
        vec3 Ldir = toCam / max(dCam, 0.0001);
        float theta = dot(-Ldir, normalize(uViewFront));
        float spot = smoothstep(0.86, 0.96, theta);
        float att = 1.0 / (1.0 + 0.14 * dCam + 0.055 * dCam * dCam);
        float diff = max(dot(N, Ldir), 0.0);
        vec3 H = normalize(Ldir + V);
        float spec = pow(max(dot(N, H), 0.0), shininess) * specStrength;
        litColor += (albedo * diff + vec3(spec)) * vec3(1.0, 0.93, 0.76) * (1.35 * spot * att);
    }

    vec3 finalCol = mix(litColor, fogColor, fogFactor);
    FragColor = vec4(finalCol, 1.0);
}
