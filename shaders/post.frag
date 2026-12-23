#version 330 core

in vec2 vUV;
out vec4 FragColor;

uniform sampler2D uSceneTex;
uniform sampler2D uBloomTex;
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

    // Subtle radial camcorder lens chromatic aberration near corners
    vec2 caOffset = centered * r2 * 0.0042;
    float cr = texture(uSceneTex, vUV + caOffset).r;
    float cg = texture(uSceneTex, vUV).g;
    float cb = texture(uSceneTex, vUV - caOffset).b;
    vec3 sceneCol = vec3(cr, cg, cb);

    // Add multi-pass Gaussian HDR Bloom for realistic humid fluorescent & slit-door halation!
    vec3 bloomCol = texture(uBloomTex, vUV).rgb;
    vec3 color = sceneCol + bloomCol * 0.48;

    // Cinematic ACES tone mapping + slight contrast polish
    color *= 1.24;
    color = acesToneMap(color);
    color = pow(color, vec3(1.0 / 2.2));
    color *= vec3(1.01, 1.00, 0.965);

    // Dynamic low-light peripheral vignette (tightens organically in dark dead-light zones)
    float vigStrength = 0.54 + uDarkTension * 0.40;
    float vignette = 1.0 - smoothstep(0.18, 0.94, length(centered * vec2(1.20, 1.06))) * vigStrength;
    color *= vignette;

    // Fine 90s analog tape grain
    float grain = (hash12(floor(gl_FragCoord.xy) + fract(uTime * 17.3) * 100.0) - 0.5);
    color += grain * (0.015 + uDarkTension * 0.012);

    // Minimalist subtle camcorder corner brackets (bottom-left, top-left, bottom-right)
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
        color = mix(color, vec3(0.88, 0.84, 0.68), 0.26);
    }

    // Subtle blinking red REC indicator dot in top-left corner (pure procedural SDF)
    vec2 recCenter = vec2(margin.x + 16.0, uResolution.y - margin.y - 16.0);
    float recDist = length(px - recCenter);
    float recPulse = 0.55 + 0.45 * sin(uTime * 3.2);
    if (recDist < 5.2) {
        float dotAlpha = smoothstep(5.2, 3.6, recDist) * (0.55 + 0.35 * recPulse);
        color = mix(color, vec3(0.95, 0.16, 0.12), dotAlpha);
    }

    FragColor = vec4(clamp(color, 0.0, 1.0), 1.0);
}
