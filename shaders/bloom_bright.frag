#version 330 core

in vec2 vUV;
out vec4 FragColor;

uniform sampler2D uSceneTex;

void main() {
    vec3 col = texture(uSceneTex, vUV).rgb;
    float luma = dot(col, vec3(0.2126, 0.7152, 0.0722));
    // Soft knee HDR bright-pass extraction for humid fluorescent & slit-door bloom
    float knee = smoothstep(0.92, 1.65, luma);
    FragColor = vec4(col * knee, 1.0);
}
