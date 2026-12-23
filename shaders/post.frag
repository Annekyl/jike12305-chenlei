#version 330 core

in vec2 vUV;
out vec4 FragColor;

uniform sampler2D uSceneTex;
uniform float uTime;
uniform float uDarkTension;
uniform vec2 uResolution;

float hash12(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

vec3 acesToneMap(vec3 x) {
    const float a = 2.51;
    const float b = 0.03;
    const float c = 2.43;
    const float d = 0.59;
    const float e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

void main() {
    vec2 centered = vUV - 0.5;
    float r2 = dot(centered, centered);

    // Subtle radial lens chromatic aberration near edges (90s camcorder liminal feel)
    vec2 caOffset = centered * r2 * 0.0045;
    float cr = texture(uSceneTex, vUV + caOffset).r;
    float cg = texture(uSceneTex, vUV).g;
    float cb = texture(uSceneTex, vUV - caOffset).b;
    vec3 color = vec3(cr, cg, cb);

    // Slight exposure lift + ACES filmic tone mapping
    color *= 1.18;
    color = acesToneMap(color);

    // Subtle sickly greenish-amber liminal color grade (very restrained)
    color = pow(color, vec3(1.0 / 2.2));
    color *= vec3(1.01, 1.00, 0.96);

    // Dynamic low-light peripheral vignette (tightens gently when entering dark dead-light zones)
    float vigStrength = 0.55 + uDarkTension * 0.38;
    float vignette = 1.0 - smoothstep(0.20, 0.92, length(centered * vec2(1.22, 1.05))) * vigStrength;
    color *= vignette;

    // Fine analog film grain
    float grain = (hash12(floor(gl_FragCoord.xy) + fract(uTime * 17.3) * 100.0) - 0.5);
    color += grain * (0.016 + uDarkTension * 0.012);

    // Minimalist subtle viewfinder corner brackets (clean, non-intrusive found-footage framing)
    vec2 px = gl_FragCoord.xy;
    vec2 margin = vec2(22.0, 22.0);
    float armLen = 20.0;
    float thick = 1.4;

    bool leftEdge   = (px.x >= margin.x && px.x <= margin.x + armLen);
    bool bottomEdge = (px.y >= margin.y && px.y <= margin.y + armLen);
    bool topEdge    = (px.y <= uResolution.y - margin.y && px.y >= uResolution.y - margin.y - armLen);

    bool blCorner = (leftEdge && abs(px.y - margin.y) < thick) ||
                    (bottomEdge && abs(px.x - margin.x) < thick);
    bool tlCorner = (leftEdge && abs(px.y - (uResolution.y - margin.y)) < thick) ||
                    (topEdge && abs(px.x - margin.x) < thick);
    bool brCorner = ((px.x <= uResolution.x - margin.x && px.x >= uResolution.x - margin.x - armLen) && abs(px.y - margin.y) < thick) ||
                    (bottomEdge && abs(px.x - (uResolution.x - margin.x)) < thick);

    if (blCorner || tlCorner || brCorner) {
        color = mix(color, vec3(0.85, 0.82, 0.68), 0.22);
    }

    FragColor = vec4(clamp(color, 0.0, 1.0), 1.0);
}
