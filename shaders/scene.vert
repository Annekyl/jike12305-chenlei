#version 330 core

layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
layout (location = 2) in vec2 aUV;
layout (location = 3) in float aMatId;
layout (location = 4) in float aExtra;
layout (location = 5) in float aAO;

uniform mat4 uModel;
uniform mat4 uView;
uniform mat4 uProjection;

out vec3 vWorldPos;
out vec3 vNormal;
out vec2 vUV;
out float vMatId;
out float vExtra;
out float vAO;

void main() {
    vec4 worldPos = uModel * vec4(aPos, 1.0);
    vWorldPos = worldPos.xyz;
    vNormal = normalize(mat3(transpose(inverse(uModel))) * aNormal);
    vUV = aUV;
    vMatId = aMatId;
    vExtra = aExtra;
    vAO = aAO;
    gl_Position = uProjection * uView * worldPos;
}
