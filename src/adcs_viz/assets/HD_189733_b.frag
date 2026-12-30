#version 330 core

uniform sampler2D aTexture;
in vec2 vUV;
in vec3 vNormal;
out vec4 fColor;

uniform vec3 aSunDir;

const float kAmbient = 0.2;

void main() {
    vec3  texColor = texture(aTexture, vec2(vUV.x, vUV.y)).rgb;
    float diffuse  = smoothstep(-0.05, 0.25, dot(normalize(vNormal), aSunDir));
    fColor         = vec4(texColor * (kAmbient + (1.0 - kAmbient) * diffuse), 1.0);
}
