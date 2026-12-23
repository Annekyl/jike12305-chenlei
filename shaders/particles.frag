#version 330 core

in float vAlpha;
in float vElevTag;

out vec4 FragColor;

void main() {
    vec2 c = gl_PointCoord - vec2(0.5);
    float r = length(c);
    if (r > 0.5) discard;
    float soft = smoothstep(0.5, 0.05, r);
    vec3 col = mix(vec3(0.72, 0.88, 0.82), vec3(0.98, 0.93, 0.76), vElevTag);
    FragColor = vec4(col, soft * vAlpha);
}
