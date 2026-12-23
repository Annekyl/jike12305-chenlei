#version 330 core

in vec3 vWorldPos;
in vec2 vUV;

out vec4 FragColor;

uniform vec3 uColor;
uniform float uBrightness;
uniform float uSeed;
uniform vec3 uViewPos;
uniform vec3 uFogColorUpper;
uniform vec3 uFogColorLower;
uniform float uFogDensity;
uniform float uTime;

float hash21(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

void main() {
    // Procedural dual fluorescent tube brightness bands behind prismatic acrylic diffuser
    float tube1 = exp(-pow((vUV.y - 0.30) * 6.5, 2.0));
    float tube2 = exp(-pow((vUV.y - 0.70) * 6.5, 2.0));
    float tubeGlow = 0.55 + 0.65 * clamp(tube1 + tube2, 0.0, 1.2);

    // Prismatic acrylic diffuser micro-diamond grid
    vec2 prism = fract(vUV * vec2(36.0, 18.0)) - 0.5;
    float grid = 0.90 + 0.12 * smoothstep(0.45, 0.1, abs(prism.x) + abs(prism.y));

    // Aged dust & ballast dark end-smudge near edges of fixture
    float endDark = smoothstep(0.0, 0.14, vUV.x) * smoothstep(1.0, 0.86, vUV.x);
    float edgeDark = smoothstep(0.0, 0.10, vUV.y) * smoothstep(1.0, 0.90, vUV.y);
    float dust = 0.88 + 0.12 * hash21(floor(vUV * vec2(24.0, 12.0)) + uSeed);

    vec3 col;
    if (uBrightness <= 0.01) {
        // Burned-out dead fluorescent panel: dusty dark olive-grey unlit acrylic
        col = vec3(0.11, 0.12, 0.10) * (0.75 + 0.25 * grid) * dust;
    } else {
        // Active or gently flickering ballast emissive glow
        float intensity = uBrightness * tubeGlow * grid * (0.72 + 0.28 * endDark * edgeDark) * dust;
        col = uColor * intensity * 2.15;
    }

    // Distance fog integration
    float dist = length(uViewPos - vWorldPos);
    float elevT = clamp((vWorldPos.y - (-1.4)) / 1.8, 0.0, 1.0);
    vec3 fogColor = mix(uFogColorLower, uFogColorUpper, elevT);
    float fogFactor = clamp(1.0 - exp(-pow(uFogDensity * dist, 2.0)), 0.0, 1.0);
    // Glowing bulbs pierce slightly deeper through haze than matte walls
    float fogStrength = (uBrightness > 0.01) ? (fogFactor * 0.78) : fogFactor;

    FragColor = vec4(mix(col, fogColor, fogStrength), 1.0);
}
