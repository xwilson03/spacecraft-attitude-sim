#version 330 core

layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
layout (location = 2) in vec2 aUV;

out vec2 vUV;
out vec3 vNormal;
uniform mat4 aMVP;
uniform mat4 aModel;

void main() {
    vUV = aUV;
    vNormal = mat3(aModel) * aNormal;
    gl_Position = aMVP * vec4(aPos, 1.0);
}
