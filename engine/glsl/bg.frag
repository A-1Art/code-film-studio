#version 300 es
precision highp float;
in vec2 vUv;
out vec4 fragColor;

vec3 agxTone(vec3 x) {
    x = max(x, 0.0);
    return (x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14);
}

void main() {
    // Soft Pixar warm-to-cool studio backdrop
    vec2 centered = vUv - vec2(0.5, 0.52);
    float rad = length(centered * vec2(1.4, 1.0));
    vec3 coolTop = vec3(0.08, 0.11, 0.17);
    vec3 warmGlow = vec3(0.24, 0.18, 0.16);
    vec3 col = mix(warmGlow, coolTop, smoothstep(0.10, 0.95, rad));
    col = mix(col, vec3(0.05, 0.06, 0.09), smoothstep(0.45, 0.0, vUv.y) * 0.55);
    col = pow(agxTone(col), vec3(1.0 / 2.2));
    fragColor = vec4(col, 1.0);
}
