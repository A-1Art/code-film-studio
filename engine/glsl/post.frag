#version 300 es
precision highp float;
in vec2 vUv;
uniform sampler2D uSceneTex;
out vec4 fragColor;

void main() {
    vec3 col = texture(uSceneTex, vUv).rgb;
    // Gentle cinema lens vignette
    vec2 d = vUv - 0.5;
    float vig = 1.0 - dot(d, d) * 0.42;
    col *= clamp(vig, 0.65, 1.0);
    fragColor = vec4(col, 1.0);
}
