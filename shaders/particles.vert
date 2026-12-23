#version 330 core

layout (location = 0) in vec3 aBasePos;
layout (location = 1) in float aPhase;
layout (location = 2) in float aSize;
layout (location = 3) in float aElevTag;

uniform mat4 uView;
uniform mat4 uProjection;
uniform vec3 uViewPos;
uniform float uTime;

out float vAlpha;
out float vElevTag;

void main() {
    // Gentle lazy humid air drift
    vec3 pos = aBasePos + vec3(
        sin(uTime * 0.35 + aPhase) * 0.22,
        cos(uTime * 0.28 + aPhase * 1.3) * 0.14,
        sin(uTime * 0.31 + aPhase * 0.7) * 0.22
    );
    float dist = length(uViewPos - pos);
    vec4 viewPos = uView * vec4(pos, 1.0);
    gl_Position = uProjection * viewPos;

    // Perspective-scaled particle point size
    gl_PointSize = clamp(aSize * (5.5 / max(dist, 0.6)), 1.5, 7.5);
    // Fade near camera and far in fog
    float nearFade = smoothstep(0.6, 2.0, dist);
    float farFade  = smoothstep(16.0, 5.0, dist);
    float twinkle  = 0.55 + 0.45 * sin(uTime * 1.1 + aPhase * 2.0);
    vAlpha = nearFade * farFade * twinkle * 0.28;
    vElevTag = aElevTag;
}
