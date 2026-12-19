#version 300 es
precision highp float;

in vec3 vWorldPos;
in vec3 vNorm;
in vec2 vUv;
in vec4 vMat;
in vec4 vLightPos;

uniform sampler2D uShadowMap;
uniform vec3 uCamPos;
uniform vec3 uLightDir;

out vec4 fragColor;

vec3 agxTone(vec3 x) {
    x = max(x, 0.0);
    return (x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14);
}

float calcShadow(vec4 lp, vec3 N, vec3 L) {
    vec3 p = lp.xyz / lp.w;
    p = p * 0.5 + 0.5;
    if (p.x < 0.0 || p.x > 1.0 || p.y < 0.0 || p.y > 1.0 || p.z > 1.0) return 1.0;
    float bias = max(0.0045 * (1.0 - max(dot(N, L), 0.0)), 0.0018);
    vec2 texel = vec2(1.0 / 1024.0);
    float vis = 0.0;
    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            float d = texture(uShadowMap, p.xy + vec2(float(x), float(y)) * texel).r;
            vis += (p.z - bias <= d) ? 1.0 : 0.0;
        }
    }
    return vis / 9.0;
}

void main() {
    vec3 N = normalize(vNorm);
    vec3 V = normalize(uCamPos - vWorldPos);
    vec3 L = normalize(uLightDir);
    vec3 H = normalize(L + V);

    float matId = vMat.x;
    float thickness = vMat.y;
    float blush = vMat.z;
    float ao = vMat.w;

    float ndl = dot(N, L);
    float ndv = max(dot(N, V), 0.0);
    float shadow = calcShadow(vLightPos, N, L);

    vec3 keyCol = vec3(1.18, 1.04, 0.90);
    vec3 skyFill = vec3(0.26, 0.34, 0.48);
    vec3 warmBounce = vec3(0.32, 0.20, 0.16);
    float hemi = N.y * 0.5 + 0.5;
    vec3 ambient = mix(warmBounce, skyFill, hemi) * ao;

    // MAT 2: Transparent Glossy Cornea Dome (sharp Pixar catchlight)
    if (matId > 1.5 && matId < 2.5) {
        vec3 L2 = normalize(vec3(-0.7, 0.5, 0.8));
        vec3 H2 = normalize(L2 + V);
        float catch1 = pow(max(dot(N, H), 0.0), 160.0) * 1.55;
        float catch2 = pow(max(dot(N, H2), 0.0), 90.0) * 0.45;
        float fres = pow(1.0 - ndv, 4.0) * 0.22;
        vec3 col = vec3(1.0, 0.98, 0.95) * (catch1 + catch2) + vec3(0.7, 0.8, 0.95) * fres;
        float alpha = clamp(catch1 * 0.95 + catch2 * 0.65 + fres, 0.0, 0.92);
        fragColor = vec4(pow(agxTone(col), vec3(1.0 / 2.2)), alpha);
        return;
    }

    vec3 col = vec3(0.0);

    // MAT 0: Pixar Stylized Human Skin (Wrapped Diffuse + Terminator SSS + Backlit Ears)
    if (matId < 0.5) {
        vec3 baseSkin = mix(vec3(0.82, 0.57, 0.43), vec3(0.86, 0.34, 0.28), blush * 0.34);
        float wrap = clamp((ndl + 0.36) / 1.36, 0.0, 1.0);
        float lit = mix(0.28, 1.0, shadow);

        // Warm blood-scatter band peaking right along shadow terminator
        float scatter = exp(-pow((ndl - 0.04) / 0.34, 2.0));
        vec3 sss = vec3(0.92, 0.22, 0.10) * scatter * (0.26 + 0.38 * thickness) * (0.35 + 0.65 * shadow);

        // Backlit translucent glow on ears and nose tip
        float back = pow(clamp(dot(V, -L), 0.0, 1.0), 3.0);
        vec3 trans = vec3(0.96, 0.25, 0.09) * back * thickness * 0.72;

        // Matte skin specular (zero CGI plastic glare) + peach-fuzz rim
        float spec = pow(max(dot(N, H), 0.0), 20.0) * 0.075 * shadow;
        float fuzz = pow(1.0 - ndv, 3.6) * 0.22 * (0.4 + 0.6 * wrap);

        vec3 shadowTint = baseSkin * vec3(0.55, 0.42, 0.44);
        col = mix(shadowTint * ambient * 1.9, baseSkin * keyCol * lit, wrap)
            + sss + trans + vec3(1.0, 0.88, 0.78) * (spec + fuzz);
    }
    // MAT 1: Stylized Pixar Eye (Sclera + Concave Amber Iris + Limbal Ring + Pupil)
    else if (matId < 1.5) {
        vec2 e = vUv;
        float r = length(e);
        float isFront = blush; // packed front-hemisphere flag
        vec3 albedo = vec3(0.95, 0.93, 0.90);
        if (isFront > 0.5 && r < 0.48) {
            float ang = atan(e.y, e.x);
            float fibers = 0.5 + 0.5 * sin(ang * 24.0 + r * 14.0);
            vec3 irisOuter = vec3(0.24, 0.12, 0.05);
            vec3 irisInner = vec3(0.68, 0.36, 0.12);
            albedo = mix(irisInner, irisOuter, smoothstep(0.18, 0.45, r));
            albedo *= (0.85 + 0.25 * fibers);
            // Dark outer limbal ring
            albedo = mix(albedo, vec3(0.06, 0.04, 0.03), smoothstep(0.40, 0.47, r));
            // Crisp dark pupil
            albedo = mix(vec3(0.015, 0.012, 0.015), albedo, smoothstep(0.17, 0.21, r));
            // Concave iris bounce glow on lower-opposite side of light
            float bounce = clamp(dot(vec3(-e.x, -e.y, 0.5), L), 0.0, 1.0) * smoothstep(0.19, 0.36, r);
            albedo += vec3(0.55, 0.28, 0.08) * bounce * 0.65;
        }
        // Soft upper-eyelid ambient shadow across top of eyeball
        float lidAO = mix(0.62, 1.0, smoothstep(0.52, -0.05, e.y));
        float diff = clamp((ndl + 0.4) / 1.4, 0.0, 1.0) * mix(0.45, 1.0, shadow);
        col = albedo * (ambient * 1.1 + keyCol * diff) * lidAO;
    }
    // MAT 3: Stylized Sculpted Hair Clumps (Anisotropic Ribbon Highlight)
    else if (matId < 3.5) {
        float strand = 0.90 + 0.10 * sin(vUv.x * 38.0);
        vec3 baseHair = vec3(0.15, 0.09, 0.065) * strand;
        float wrap = clamp((ndl + 0.25) / 1.25, 0.0, 1.0) * mix(0.35, 1.0, shadow);
        // Shifted dual-band Pixar hair sheen
        vec3 shiftedH = normalize(H + vec3(0.0, 0.22, 0.0));
        float band1 = pow(max(dot(N, shiftedH), 0.0), 34.0) * 0.42 * shadow;
        float rim = pow(1.0 - ndv, 3.2) * 0.30;
        col = baseHair * (ambient * 1.4 + keyCol * wrap * 1.15)
            + vec3(0.75, 0.52, 0.36) * band1
            + vec3(0.65, 0.52, 0.45) * rim;
    }
    // MAT 4: Matte Woven Tunic / Collar
    else {
        float weave = 0.94 + 0.06 * sin(vUv.x * 130.0) * sin(vUv.y * 130.0);
        vec3 baseCloth = vec3(0.14, 0.28, 0.35) * weave;
        float wrap = clamp((ndl + 0.25) / 1.25, 0.0, 1.0) * mix(0.30, 1.0, shadow);
        float velvet = pow(1.0 - ndv, 3.0) * 0.18;
        col = baseCloth * (ambient * 1.35 + keyCol * wrap * 1.1) + vec3(0.32, 0.46, 0.54) * velvet;
    }

    col = pow(agxTone(col), vec3(1.0 / 2.2));
    fragColor = vec4(col, 1.0);
}
