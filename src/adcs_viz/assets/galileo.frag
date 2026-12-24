#version 330 core

in vec3 vColor;
in vec3 vNormal;
in vec3 vPos;
out vec4 fColor;

uniform vec3  aSunDir;
uniform float aSunlit;

const float kAmbient            = 0.50;
const float kShadowAmbientScale = 0.75; // ambient light in planet's shadow

void main() {
    // screen-space normal points to viewer; use that to flip inverted mesh normals for lighting
    vec3 faceNormal = normalize(cross(dFdx(vPos), dFdy(vPos)));
    vec3 normal     = normalize(vNormal);
    if (dot(normal, faceNormal) < 0.0) normal = -normal;

    float diffuse = pow(dot(normal, aSunDir) * 0.5 + 0.5, 2.0) * smoothstep(0.0, 1.0, aSunlit);
    float ambient = kAmbient * mix(kShadowAmbientScale, 1.0, smoothstep(0.0, 1.0, aSunlit));
    fColor        = vec4(vColor * (ambient + (1.0 - kAmbient) * diffuse), 1.0);
}
