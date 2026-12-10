#version 330 core

in vec3 vColor;
in float vBrightness;
out vec4 fColor;

void main() {
    float distToPointCenter = length(gl_PointCoord - vec2(0.5)) * 2.0;
    float glow = clamp(1.0 - distToPointCenter, 0.0, 1.0);
    fColor = vec4(vColor * vBrightness * pow(glow, 2), 1.0);
}
