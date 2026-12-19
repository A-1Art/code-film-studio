#version 300 es
precision highp float;
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNorm;
layout(location = 2) in vec2 aUv;
layout(location = 3) in vec4 aMat; // x=matId, y=thickness, z=blush/eyeFront, w=ao

uniform mat4 uViewProj;
uniform mat4 uLightVP;

out vec3 vWorldPos;
out vec3 vNorm;
out vec2 vUv;
out vec4 vMat;
out vec4 vLightPos;

void main() {
    vWorldPos = aPos;
    vNorm = normalize(aNorm);
    vUv = aUv;
    vMat = aMat;
    // Normal-offset bias prevents shadow acne on curved faces
    vLightPos = uLightVP * vec4(aPos + vNorm * 0.014, 1.0);
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
