#version 330 core

in vec2 vUV;
out vec4 FragColor;

uniform sampler2D uMapTex;
uniform vec2 uPlayerUV;
uniform vec2 uPlayerDir; // Normalized XZ forward direction
uniform float uGridSize;
uniform float uTime;

void main() {
    // Flip Y so North (-Z) is UP on the top-down minimap
    vec2 mapUV = vec2(vUV.x, 1.0 - vUV.y);

    // Outer frame border check
    float borderDist = min(min(vUV.x, 1.0 - vUV.x), min(vUV.y, 1.0 - vUV.y));
    if (borderDist < 0.016) {
        FragColor = vec4(0.82, 0.74, 0.45, 0.88);
        return;
    }

    // Inner padded map area
    vec2 innerUV = (mapUV - 0.025) / 0.95;
    if (innerUV.x < 0.0 || innerUV.x > 1.0 || innerUV.y < 0.0 || innerUV.y > 1.0) {
        FragColor = vec4(0.06, 0.07, 0.08, 0.86);
        return;
    }

    vec4 cellCol = texture(uMapTex, innerUV);

    // Subtle crisp cell grid overlay
    vec2 cellFrac = fract(innerUV * uGridSize);
    float gridLine = smoothstep(0.06, 0.0, min(min(cellFrac.x, 1.0 - cellFrac.x),
                                               min(cellFrac.y, 1.0 - cellFrac.y)));
    vec3 col = mix(cellCol.rgb, cellCol.rgb * 0.72, gridLine * 0.45);
    float alpha = cellCol.a;

    // Player FOV directional cone & live position marker
    vec2 toFrag = innerUV - uPlayerUV;
    float dist = length(toFrag);
    vec2 fwd = normalize(uPlayerDir);

    // Directional FOV cone (radius ~ 0.13 in normalized map space)
    if (dist > 0.006 && dist < 0.14) {
        float cosAng = dot(toFrag / dist, fwd);
        float cone = smoothstep(0.76, 0.88, cosAng) * (1.0 - dist / 0.14);
        col = mix(col, vec3(1.0, 0.95, 0.62), cone * 0.55);
    }

    // Crisp player indicator dot + outer halo ring
    float pulse = 0.017 + 0.002 * sin(uTime * 4.0);
    if (dist < 0.024) {
        float ring = smoothstep(0.024, 0.018, dist);
        col = mix(col, vec3(0.08, 0.08, 0.07), ring * 0.85);
    }
    if (dist < pulse) {
        col = vec3(1.0, 0.34, 0.24);
        alpha = 0.98;
    }

    // Small directional tip chevron right in front of player dot
    vec2 tipPos = uPlayerUV + fwd * 0.028;
    if (length(innerUV - tipPos) < 0.009) {
        col = vec3(1.0, 0.95, 0.78);
        alpha = 0.98;
    }

    FragColor = vec4(col, alpha);
}
