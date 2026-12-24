#version 330 core

layout (location = 0) in vec3 aPos;

uniform mat4 aMVP;
uniform vec3 aCameraPosAtmo;
out float vFresnelTerm;
out float vDayTerm;
uniform mat4 aModel;
uniform vec3 aSunDir;

void main() {
    gl_Position = aMVP * vec4(aPos, 1.0);

    vec3 posToCamera = aCameraPosAtmo - aPos;
    vDayTerm = smoothstep(-0.05, 0.25, dot(normalize(mat3(aModel) * aPos), aSunDir));
    vFresnelTerm = dot(normalize(aPos), normalize(posToCamera));
}
