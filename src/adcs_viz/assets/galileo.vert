#version 330 core

layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
layout (location = 2) in vec3 aColor;

out vec3 vColor;
out vec3 vNormal;
out vec3 vPos;
uniform mat4 aMVP;
uniform mat4 aModel;

void main() {
    vColor = aColor;
    vNormal = mat3(aModel) * aNormal;
    vPos = mat3(aModel) * aPos;
    gl_Position = aMVP * vec4(aPos, 1.0);
}
