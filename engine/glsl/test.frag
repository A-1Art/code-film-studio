#version 300 es
precision highp float;
in vec2 vUv;
uniform vec2 u_resolution;
uniform float u_time;
out vec4 fragColor;

// Stylized Pixar-inspired wrapped diffuse + SSS terminator skin test sphere
void main() {
    vec2 p = (vUv * 2.0 - 1.0) * vec2(u_resolution.x / u_resolution.y, 1.0);
    vec3 ro = vec3(0.0, 0.0, 2.7);
    vec3 rd = normalize(vec3(p, -1.8));

    // Soft studio backdrop gradient
    vec3 col = mix(vec3(0.09, 0.11, 0.16), vec3(0.22, 0.25, 0.34), vUv.y);

    // Analytic sphere intersection (radius 0.85, gentle breathing motion)
    vec3 center = vec3(sin(u_time * 1.4) * 0.25, cos(u_time * 1.0) * 0.08, 0.0);
    vec3 oc = ro - center;
    float b = dot(oc, rd);
    float c = dot(oc, oc) - 0.85 * 0.85;
    float h = b * b - c;

    if (h > 0.0) {
        float t = -b - sqrt(h);
        vec3 pos = ro + rd * t;
        vec3 N = normalize(pos - center);
        vec3 V = -rd;

        // Orbiting warm key light + cool sky fill
        float ang = u_time * 1.8 - 0.7;
        vec3 L = normalize(vec3(cos(ang) * 1.4, 0.75, sin(ang) * 1.2 + 0.8));

        float ndl = dot(N, L);
        float wrapDiff = clamp((ndl + 0.35) / 1.35, 0.0, 1.0);
        float scatterBand = exp(-pow((ndl - 0.05) / 0.32, 2.0));

        vec3 baseSkin = vec3(0.84, 0.61, 0.48);
        vec3 warmShadow = vec3(0.26, 0.16, 0.19);
        vec3 sssTint = vec3(0.88, 0.24, 0.12) * scatterBand * 0.42;

        // Subtle peach-fuzz grazing rim + matte skin specular (roughness ~0.58)
        float fresnel = pow(1.0 - max(dot(N, V), 0.0), 3.8);
        vec3 H = normalize(L + V);
        float spec = pow(max(dot(N, H), 0.0), 18.0) * 0.08;

        col = mix(warmShadow, baseSkin, wrapDiff) + sssTint + vec3(0.95, 0.82, 0.74) * (fresnel * 0.28 + spec);
    }

    // Simple filmic curve + gamma
    col = col / (col + vec3(0.85));
    col = pow(max(col, 0.0), vec3(1.0 / 2.2));
    fragColor = vec4(col, 1.0);
}
