#include <stdint.h>

// Zero-dependency freestanding math (no WASI/libc imports needed in browser)
struct V3 { float x, y, z; };
static inline V3 v3(float x, float y, float z) { return {x, y, z}; }
static inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline V3 operator*(V3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
static inline float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V3 cross(V3 a, V3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static inline float m_sqrt(float x) { return x > 0.0f ? __builtin_sqrtf(x) : 0.0f; }
static inline float m_abs(float x) { return x < 0.0f ? -x : x; }
static inline float m_clamp(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }
static inline float m_smooth(float e0, float e1, float x) {
    float t = m_clamp((x - e0) / (e1 - e0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}
static inline float m_exp_neg(float neg_x) {
    if (neg_x < -12.0f) return 0.0f;
    if (neg_x > 0.0f) neg_x = 0.0f;
    float y = 1.0f + neg_x * (1.0f / 256.0f);
    y *= y; y *= y; y *= y; y *= y;
    y *= y; y *= y; y *= y; y *= y;
    return y;
}
static inline float m_sin(float x) {
    const float PI = 3.1415926535f;
    const float TWO_PI = 6.2831853071f;
    int k = (int)(x / TWO_PI);
    x -= (float)k * TWO_PI;
    if (x > PI) x -= TWO_PI;
    if (x < -PI) x += TWO_PI;
    if (x > 1.5707963268f) x = PI - x;
    else if (x < -1.5707963268f) x = -PI - x;
    float x2 = x * x;
    return x * (1.0f - x2 * (0.16666667f - x2 * (0.00833333f - x2 * (0.00019841f - x2 * 0.0000027557f))));
}
static inline float m_cos(float x) { return m_sin(x + 1.5707963268f); }
static inline V3 norm(V3 a) {
    float l = m_sqrt(dot(a, a));
    return l > 1e-6f ? a * (1.0f / l) : v3(0.0f, 1.0f, 0.0f);
}

// Rigid head transform (yaw, pitch, roll around pivot)
struct HeadXform {
    V3 pivot;
    float cy, sy, cp, sp, cr, sr;
};
static HeadXform make_head_xform(V3 pivot, float yaw, float pitch, float roll) {
    return {pivot, m_cos(yaw), m_sin(yaw), m_cos(pitch), m_sin(pitch), m_cos(roll), m_sin(roll)};
}
static V3 apply_xform(const HeadXform& xf, V3 p) {
    V3 q = p - xf.pivot;
    // Roll (Z) -> Pitch (X) -> Yaw (Y)
    V3 r1 = v3(q.x * xf.cr - q.y * xf.sr, q.x * xf.sr + q.y * xf.cr, q.z);
    V3 r2 = v3(r1.x, r1.y * xf.cp - r1.z * xf.sp, r1.y * xf.sp + r1.z * xf.cp);
    V3 r3 = v3(r2.x * xf.cy + r2.z * xf.sy, r2.y, -r2.x * xf.sy + r2.z * xf.cy);
    return r3 + xf.pivot;
}

// Column-major 4x4 matrices
static void mat4_mul(float* out, const float* A, const float* B) {
    for (int c = 0; c < 4; ++c) {
        for (int r = 0; r < 4; ++r) {
            out[c * 4 + r] =
                A[0 * 4 + r] * B[c * 4 + 0] +
                A[1 * 4 + r] * B[c * 4 + 1] +
                A[2 * 4 + r] * B[c * 4 + 2] +
                A[3 * 4 + r] * B[c * 4 + 3];
        }
    }
}
static void mat4_lookat(float* m, V3 eye, V3 target, V3 up) {
    V3 f = norm(target - eye);
    V3 s = norm(cross(f, up));
    V3 u = cross(s, f);
    m[0]=s.x; m[4]=s.y; m[8]=s.z;   m[12]=-dot(s, eye);
    m[1]=u.x; m[5]=u.y; m[9]=u.z;   m[13]=-dot(u, eye);
    m[2]=-f.x; m[6]=-f.y; m[10]=-f.z; m[14]=dot(f, eye);
    m[3]=0;   m[7]=0;   m[11]=0;    m[15]=1;
}
static void mat4_persp(float* m, float fovRad, float aspect, float zn, float zf) {
    float f = m_cos(fovRad * 0.5f) / m_sin(fovRad * 0.5f);
    for (int i = 0; i < 16; ++i) m[i] = 0.0f;
    m[0] = f / aspect;
    m[5] = f;
    m[10] = (zf + zn) / (zn - zf);
    m[11] = -1.0f;
    m[14] = (2.0f * zf * zn) / (zn - zf);
}
static void mat4_ortho(float* m, float l, float r, float b, float t, float zn, float zf) {
    for (int i = 0; i < 16; ++i) m[i] = 0.0f;
    m[0] = 2.0f / (r - l);
    m[5] = 2.0f / (t - b);
    m[10] = -2.0f / (zf - zn);
    m[12] = -(r + l) / (r - l);
    m[13] = -(t + b) / (t - b);
    m[14] = -(zf + zn) / (zf - zn);
    m[15] = 1.0f;
}

// Unified GPU Vertex (12 floats = 48 bytes)
struct GpuVert {
    float px, py, pz;
    float nx, ny, nz;
    float u, v;
    float matId, thickness, blush, ao;
};

static const int MAX_VERTS = 32768;
static const int MAX_INDICES = 98304;
static GpuVert gVerts[MAX_VERTS];
static uint32_t gIndices[MAX_INDICES];
static int gVertCount = 0;
static int gIndexCount = 0;
static int gOpaqueIndexCount = 0;
static int gTransIndexOffset = 0;
static int gTransIndexCount = 0;
static float gCameraBuf[40]; // 0..15 ViewProj, 16..31 LightVP, 32..34 CamPos, 35 Time, 36..38 LightDir

// Catmull-Clark Subdivision Scratch Buffers
struct SubVert {
    V3 p;
    float u, v, thickness, blush, ao;
};
struct Quad { uint32_t i[4]; };

static const int MAX_SV = 4096;
static const int MAX_SQ = 4096;
static const int EDGE_CAP = 16384; // power of 2

static SubVert sV0[MAX_SV], sV1[MAX_SV];
static Quad sQ0[MAX_SQ], sQ1[MAX_SQ];
static int sNV = 0, sNQ = 0;

static uint64_t eKey[EDGE_CAP];
static int eIdx[EDGE_CAP];
static uint32_t eU[MAX_SQ * 2], eV[MAX_SQ * 2];
static int eF0[MAX_SQ * 2], eF1[MAX_SQ * 2];
static int vFCount[MAX_SV], vECount[MAX_SV], vBCount[MAX_SV];
static SubVert vFSum[MAX_SV], vESum[MAX_SV], vBSum[MAX_SV];

static inline SubVert sv_zero() { return {v3(0,0,0), 0,0,0,0,0}; }
static inline SubVert sv_add(const SubVert& a, const SubVert& b) {
    return {a.p + b.p, a.u+b.u, a.v+b.v, a.thickness+b.thickness, a.blush+b.blush, a.ao+b.ao};
}
static inline SubVert sv_scale(const SubVert& a, float s) {
    return {a.p * s, a.u*s, a.v*s, a.thickness*s, a.blush*s, a.ao*s};
}

static int find_or_add_edge(uint32_t a, uint32_t b, int faceIdx, int& edgeCount) {
    uint32_t lo = a < b ? a : b;
    uint32_t hi = a < b ? b : a;
    uint64_t key = ((uint64_t)lo << 32) | (uint64_t)hi;
    uint32_t h = (uint32_t)((key * 11400714819323198485ULL) >> 50) & (EDGE_CAP - 1);
    while (eKey[h] != 0xFFFFFFFFFFFFFFFFULL) {
        if (eKey[h] == key) {
            int id = eIdx[h];
            eF1[id] = faceIdx;
            return id;
        }
        h = (h + 1) & (EDGE_CAP - 1);
    }
    int id = edgeCount++;
    eKey[h] = key;
    eIdx[h] = id;
    eU[id] = lo; eV[id] = hi;
    eF0[id] = faceIdx; eF1[id] = -1;
    return id;
}

static void catmull_clark_step() {
    for (int i = 0; i < EDGE_CAP; ++i) eKey[i] = 0xFFFFFFFFFFFFFFFFULL;
    for (int i = 0; i < sNV; ++i) {
        vFCount[i] = vECount[i] = vBCount[i] = 0;
        vFSum[i] = vESum[i] = vBSum[i] = sv_zero();
    }
    int nE = 0;
    // 1. Face points stored at [sNV .. sNV + sNQ - 1]
    for (int f = 0; f < sNQ; ++f) {
        SubVert fp = sv_zero();
        for (int k = 0; k < 4; ++k) {
            uint32_t vi = sQ0[f].i[k];
            fp = sv_add(fp, sV0[vi]);
        }
        fp = sv_scale(fp, 0.25f);
        sV1[sNV + f] = fp;
        for (int k = 0; k < 4; ++k) {
            uint32_t a = sQ0[f].i[k];
            uint32_t b = sQ0[f].i[(k + 1) & 3];
            vFSum[a] = sv_add(vFSum[a], fp);
            vFCount[a]++;
            find_or_add_edge(a, b, f, nE);
        }
    }
    // 2. Edge points stored at [sNV + sNQ .. sNV + sNQ + nE - 1]
    for (int e = 0; e < nE; ++e) {
        uint32_t a = eU[e], b = eV[e];
        SubVert mid = sv_scale(sv_add(sV0[a], sV0[b]), 0.5f);
        if (eF1[e] >= 0) {
            SubVert fAvg = sv_scale(sv_add(sV1[sNV + eF0[e]], sV1[sNV + eF1[e]]), 0.5f);
            sV1[sNV + sNQ + e] = sv_scale(sv_add(mid, fAvg), 0.5f);
        } else {
            sV1[sNV + sNQ + e] = mid;
            vBSum[a] = sv_add(vBSum[a], sV0[b]); vBCount[a]++;
            vBSum[b] = sv_add(vBSum[b], sV0[a]); vBCount[b]++;
        }
        vESum[a] = sv_add(vESum[a], mid); vECount[a]++;
        vESum[b] = sv_add(vESum[b], mid); vECount[b]++;
    }
    // 3. Updated original vertices at [0 .. sNV - 1]
    for (int v = 0; v < sNV; ++v) {
        if (vBCount[v] >= 2) {
            SubVert bAvg = sv_scale(vBSum[v], 1.0f / (float)vBCount[v]);
            sV1[v] = sv_add(sv_scale(sV0[v], 0.75f), sv_scale(bAvg, 0.25f));
        } else if (vFCount[v] > 0 && vECount[v] > 0) {
            float n = (float)vECount[v];
            SubVert Q = sv_scale(vFSum[v], 1.0f / (float)vFCount[v]);
            SubVert R = sv_scale(vESum[v], 1.0f / n);
            SubVert num = sv_add(sv_add(Q, sv_scale(R, 2.0f)), sv_scale(sV0[v], n - 3.0f));
            sV1[v] = sv_scale(num, 1.0f / n);
        } else {
            sV1[v] = sV0[v];
        }
    }
    // 4. Split each quad into 4 CCW child quads
    int newQ = 0;
    for (int f = 0; f < sNQ; ++f) {
        uint32_t v0 = sQ0[f].i[0], v1 = sQ0[f].i[1], v2 = sQ0[f].i[2], v3i = sQ0[f].i[3];
        uint32_t fp = (uint32_t)(sNV + f);
        int tmp = nE;
        uint32_t e01 = (uint32_t)(sNV + sNQ + find_or_add_edge(v0, v1, f, tmp));
        uint32_t e12 = (uint32_t)(sNV + sNQ + find_or_add_edge(v1, v2, f, tmp));
        uint32_t e23 = (uint32_t)(sNV + sNQ + find_or_add_edge(v2, v3i, f, tmp));
        uint32_t e30 = (uint32_t)(sNV + sNQ + find_or_add_edge(v3i, v0, f, tmp));
        sQ1[newQ++] = {{v0, e01, fp, e30}};
        sQ1[newQ++] = {{e01, v1, e12, fp}};
        sQ1[newQ++] = {{fp, e12, v2, e23}};
        sQ1[newQ++] = {{e30, fp, e23, v3i}};
    }
    sNV = sNV + sNQ + nE;
    sNQ = newQ;
    for (int i = 0; i < sNV; ++i) sV0[i] = sV1[i];
    for (int i = 0; i < sNQ; ++i) sQ0[i] = sQ1[i];
}

// Flush current SubdivMesh into unified GPU buffer with smooth area-weighted normals
static void flush_subdiv_to_gpu(float matId, const HeadXform* xf) {
    if (gVertCount + sNV > MAX_VERTS || gIndexCount + sNQ * 6 > MAX_INDICES) return;
    int baseV = gVertCount;
    for (int i = 0; i < sNV; ++i) {
        V3 p = xf ? apply_xform(*xf, sV0[i].p) : sV0[i].p;
        gVerts[baseV + i] = {
            p.x, p.y, p.z, 0.0f, 0.0f, 0.0f,
            sV0[i].u, sV0[i].v,
            matId, sV0[i].thickness, sV0[i].blush, sV0[i].ao
        };
    }
    for (int q = 0; q < sNQ; ++q) {
        uint32_t i0 = (uint32_t)(baseV + sQ0[q].i[0]);
        uint32_t i1 = (uint32_t)(baseV + sQ0[q].i[1]);
        uint32_t i2 = (uint32_t)(baseV + sQ0[q].i[2]);
        uint32_t i3 = (uint32_t)(baseV + sQ0[q].i[3]);
        V3 p0 = v3(gVerts[i0].px, gVerts[i0].py, gVerts[i0].pz);
        V3 p1 = v3(gVerts[i1].px, gVerts[i1].py, gVerts[i1].pz);
        V3 p2 = v3(gVerts[i2].px, gVerts[i2].py, gVerts[i2].pz);
        V3 p3 = v3(gVerts[i3].px, gVerts[i3].py, gVerts[i3].pz);
        V3 fn = cross(p1 - p0, p2 - p0) + cross(p2 - p0, p3 - p0);
        uint32_t idxs[4] = {i0, i1, i2, i3};
        for (int k = 0; k < 4; ++k) {
            gVerts[idxs[k]].nx += fn.x;
            gVerts[idxs[k]].ny += fn.y;
            gVerts[idxs[k]].nz += fn.z;
        }
        gIndices[gIndexCount++] = i0; gIndices[gIndexCount++] = i1; gIndices[gIndexCount++] = i2;
        gIndices[gIndexCount++] = i0; gIndices[gIndexCount++] = i2; gIndices[gIndexCount++] = i3;
    }
    for (int i = 0; i < sNV; ++i) {
        V3 n = norm(v3(gVerts[baseV + i].nx, gVerts[baseV + i].ny, gVerts[baseV + i].nz));
        gVerts[baseV + i].nx = n.x; gVerts[baseV + i].ny = n.y; gVerts[baseV + i].nz = n.z;
    }
    gVertCount += sNV;
}

// Helper: build a zero-pole Cube-Sphere control cage of resolution M per face
static int cubeVertMap[21 * 21 * 21]; // supports up to M=10 (grid -10..10)
static void build_cube_sphere_cage(int M) {
    int stride = 2 * M + 1;
    int total = stride * stride * stride;
    for (int i = 0; i < total; ++i) cubeVertMap[i] = -1;
    sNV = 0; sNQ = 0;

    auto get_v = [&](int ix, int iy, int iz) -> uint32_t {
        int slot = ((ix + M) * stride + (iy + M)) * stride + (iz + M);
        if (cubeVertMap[slot] >= 0) return (uint32_t)cubeVertMap[slot];
        V3 u = norm(v3((float)ix, (float)iy, (float)iz));
        int id = sNV++;
        sV0[id] = {u, 0.5f, 0.5f, 0.35f, 0.0f, 1.0f};
        cubeVertMap[slot] = id;
        return (uint32_t)id;
    };

    // 6 faces verified CCW outward: cross(U, V) == N
    const int faces[6][9] = {
        { 1, 0, 0,  0, 0,-1,  0, 1, 0}, // +X
        {-1, 0, 0,  0, 0, 1,  0, 1, 0}, // -X
        { 0, 1, 0,  1, 0, 0,  0, 0,-1}, // +Y
        { 0,-1, 0,  1, 0, 0,  0, 0, 1}, // -Y
        { 0, 0, 1,  1, 0, 0,  0, 1, 0}, // +Z
        { 0, 0,-1, -1, 0, 0,  0, 1, 0}, // -Z
    };
    for (int f = 0; f < 6; ++f) {
        int nx = faces[f][0], ny = faces[f][1], nz = faces[f][2];
        int ux = faces[f][3], uy = faces[f][4], uz = faces[f][5];
        int vx = faces[f][6], vy = faces[f][7], vz = faces[f][8];
        for (int j = 0; j < M; ++j) {
            for (int i = 0; i < M; ++i) {
                auto pt = [&](int a, int b) {
                    int sa = -M + 2 * a;
                    int sb = -M + 2 * b;
                    return get_v(nx * M + ux * sa + vx * sb,
                                 ny * M + uy * sa + vy * sb,
                                 nz * M + uz * sa + vz * sb);
                };
                sQ0[sNQ++] = {{pt(i, j), pt(i + 1, j), pt(i + 1, j + 1), pt(i, j + 1)}};
            }
        }
    }
}

// 1. Stylized Pixar-Proportioned Head (Catmull-Clark subdivided cube-sphere)
static void emit_pixar_head(const HeadXform& xf, float smileAmt) {
    build_cube_sphere_cage(8); // 384 control quads -> 1536 smooth Catmull-Clark quads
    for (int i = 0; i < sNV; ++i) {
        V3 u = sV0[i].p;
        float ax = m_abs(u.x);
        float front = m_smooth(0.15f, 0.78f, u.z);
        float frontTight = m_smooth(0.45f, 0.88f, u.z);

        // Base head oval (warm Pixar youth proportions)
        V3 p = v3(u.x * 0.56f, u.y * 0.65f, u.z * 0.59f);

        // Soft fuller cranium & tapered chin/jaw
        float top = m_smooth(0.0f, 0.75f, u.y);
        float jaw = m_smooth(0.0f, 0.85f, -u.y);
        p.x *= (1.0f + 0.09f * top) * (1.0f - 0.34f * jaw * (0.55f + 0.45f * m_clamp(u.z, 0.0f, 1.0f)));
        p.z -= 0.03f * top;
        float chin = m_exp_neg(-((u.x * u.x) / 0.07f + (u.y + 0.70f) * (u.y + 0.70f) / 0.06f)) * front;
        p.z += 0.065f * chin;
        p.y -= 0.045f * jaw * m_clamp(u.z, 0.0f, 1.0f);

        // Recessed eye sockets + soft brow ridge
        float dEye = ((ax - 0.34f) * (ax - 0.34f)) / 0.028f + ((u.y - 0.08f) * (u.y - 0.08f)) / 0.020f;
        float eyeSocket = m_exp_neg(-dEye) * front;
        p.z -= 0.125f * eyeSocket;
        float brow = m_exp_neg(-(((ax - 0.32f) * (ax - 0.32f)) / 0.055f + ((u.y - 0.27f) * (u.y - 0.27f)) / 0.012f)) * front;
        p.z += 0.036f * brow;

        // Apple cheeks
        float dCheek = ((ax - 0.43f) * (ax - 0.43f)) / 0.055f + ((u.y + 0.14f) * (u.y + 0.14f)) / 0.042f;
        float cheek = m_exp_neg(-dCheek) * front;
        p.z += 0.058f * cheek;
        p.x += (u.x >= 0.0f ? 1.0f : -1.0f) * 0.028f * cheek;

        // Cute sculpted nose bridge + upturned button tip
        float dNoseTip = (u.x * u.x) / 0.013f + ((u.y + 0.09f) * (u.y + 0.09f)) / 0.011f;
        float dNoseBr  = (u.x * u.x) / 0.007f + ((u.y - 0.03f) * (u.y - 0.03f)) / 0.022f;
        float noseTip = m_exp_neg(-dNoseTip) * frontTight;
        float noseBr  = m_exp_neg(-dNoseBr) * frontTight;
        p.z += 0.135f * noseTip + 0.052f * noseBr;
        p.y += 0.018f * noseTip;

        // Gentle smiling lips
        float mouthY = -0.35f + (0.18f + 0.12f * smileAmt) * (u.x * u.x);
        float mouthX = m_exp_neg(-(u.x * u.x) / 0.038f) * frontTight;
        float upLip  = m_exp_neg(-((u.y - (mouthY + 0.042f)) * (u.y - (mouthY + 0.042f))) / 0.0020f) * mouthX;
        float loLip  = m_exp_neg(-((u.y - (mouthY - 0.042f)) * (u.y - (mouthY - 0.042f))) / 0.0024f) * mouthX;
        float lipCut = m_exp_neg(-((u.y - mouthY) * (u.y - mouthY)) / 0.0008f) * mouthX;
        p.z += 0.040f * upLip + 0.044f * loLip - 0.026f * lipCut;

        // Offset head center up slightly above neck pivot
        p.y += 0.16f;

        float blush = m_clamp(0.68f * cheek + 0.58f * noseTip + 0.85f * (upLip + loLip), 0.0f, 1.0f);
        float thick = m_clamp(0.32f + 0.60f * noseTip + 0.20f * cheek, 0.0f, 1.0f);
        float ao    = m_clamp(1.0f - 0.34f * eyeSocket - 0.42f * lipCut - 0.18f * m_smooth(0.55f, 0.95f, -u.y), 0.35f, 1.0f);
        sV0[i] = {p, u.x * 0.5f + 0.5f, u.y * 0.5f + 0.5f, thick, blush, ao};
    }
    catmull_clark_step();
    flush_subdiv_to_gpu(0.0f, &xf);
}

// 2. Backlit Catmull-Clark Ears (high thickness for warm Pixar ear glow)
static void emit_ears(const HeadXform& xf) {
    for (int side = -1; side <= 1; side += 2) {
        build_cube_sphere_cage(4);
        float sf = (float)side;
        for (int i = 0; i < sNV; ++i) {
            V3 u = sV0[i].p;
            // Flattened cupped ear silhouette
            float cup = m_exp_neg(-((u.y * u.y) / 0.35f + ((u.z - 0.1f) * (u.z - 0.1f)) / 0.35f));
            float xLocal = u.x * 0.065f - sf * 0.022f * cup * m_smooth(0.0f, 0.8f, u.z);
            float yLocal = u.y * 0.155f + 0.02f * u.z;
            float zLocal = u.z * 0.115f;
            // Angle outward slightly around Y
            float ang = sf * 0.32f;
            float ca = m_cos(ang), sa = m_sin(ang);
            V3 p = v3(
                xLocal * ca + zLocal * sa + sf * 0.545f,
                yLocal + 0.13f,
                -xLocal * sa + zLocal * ca - 0.04f
            );
            float outerRim = m_smooth(-0.2f, 0.8f, sf * u.x);
            sV0[i] = {p, 0.5f, 0.5f, 0.95f, 0.45f * outerRim, 1.0f - 0.32f * cup * m_smooth(0.0f, 0.8f, u.z)};
        }
        catmull_clark_step();
        flush_subdiv_to_gpu(0.0f, &xf);
    }
}

// Helper: emit a UV sphere directly to GPU (verified CCW outward)
static void emit_sphere(V3 center, V3 radii, int rings, int segs, float matId,
                        float thick, float blush, float ao, const HeadXform* xf, bool eyeUv) {
    int nV = (rings + 1) * (segs + 1);
    int nI = rings * segs * 6;
    if (gVertCount + nV > MAX_VERTS || gIndexCount + nI > MAX_INDICES) return;
    int baseV = gVertCount;
    const float PI = 3.1415926535f;
    for (int r = 0; r <= rings; ++r) {
        float t = (float)r / (float)rings;
        float th = t * PI;
        float st = m_sin(th), ct = m_cos(th);
        for (int s = 0; s <= segs; ++s) {
            float pFrac = (float)s / (float)segs;
            float ph = pFrac * 2.0f * PI;
            V3 u = v3(st * m_sin(ph), ct, st * m_cos(ph));
            V3 pos = v3(center.x + u.x * radii.x, center.y + u.y * radii.y, center.z + u.z * radii.z);
            V3 nrm = norm(v3(u.x / radii.x, u.y / radii.y, u.z / radii.z));
            if (xf) {
                pos = apply_xform(*xf, pos);
                V3 origin = apply_xform(*xf, v3(0,0,0));
                nrm = norm(apply_xform(*xf, nrm) - origin);
            }
            float uvx = eyeUv ? u.x : pFrac;
            float uvy = eyeUv ? u.y : t;
            // Encode front-hemisphere flag into blush for eye iris shader
            float eyeFront = eyeUv ? (u.z > 0.0f ? 1.0f : 0.0f) : blush;
            gVerts[gVertCount++] = {pos.x, pos.y, pos.z, nrm.x, nrm.y, nrm.z, uvx, uvy, matId, thick, eyeFront, ao};
        }
    }
    int row = segs + 1;
    for (int r = 0; r < rings; ++r) {
        for (int s = 0; s < segs; ++s) {
            uint32_t a = (uint32_t)(baseV + r * row + s);
            uint32_t b = (uint32_t)(baseV + (r + 1) * row + s);
            uint32_t c = (uint32_t)(baseV + (r + 1) * row + s + 1);
            uint32_t d = (uint32_t)(baseV + r * row + s + 1);
            gIndices[gIndexCount++] = a; gIndices[gIndexCount++] = b; gIndices[gIndexCount++] = c;
            gIndices[gIndexCount++] = a; gIndices[gIndexCount++] = c; gIndices[gIndexCount++] = d;
        }
    }
}

// Helper: emit a tapered elliptical tube along a 4-point cubic Bezier curve
static void emit_bezier_tube(V3 p0, V3 p1, V3 p2, V3 p3, float rx0, float ry0, float rx1, float ry1,
                             int steps, int segs, float matId, float aoRoot, const HeadXform* xf) {
    int nV = (steps + 1) * (segs + 1);
    int nI = steps * segs * 6;
    if (gVertCount + nV > MAX_VERTS || gIndexCount + nI > MAX_INDICES) return;
    int baseV = gVertCount;
    const float TWO_PI = 6.2831853071f;

    for (int i = 0; i <= steps; ++i) {
        float t = (float)i / (float)steps;
        float it = 1.0f - t;
        V3 C = p0 * (it*it*it) + p1 * (3.0f*it*it*t) + p2 * (3.0f*it*t*t) + p3 * (t*t*t);
        V3 T = norm((p1 - p0) * (3.0f*it*it) + (p2 - p1) * (6.0f*it*t) + (p3 - p2) * (3.0f*t*t));
        V3 ref = m_abs(T.y) < 0.9f ? v3(0, 1, 0) : v3(1, 0, 0);
        V3 N = norm(cross(ref, T));
        V3 B = cross(T, N); // cross(B, T) == N -> verified outward CCW

        // Smooth tip taper + subtle root pinch
        float taper = m_smooth(0.0f, 0.10f, t) * m_smooth(1.0f, 0.72f, t);
        float rx = (rx0 * (1.0f - t) + rx1 * t) * (0.18f + 0.82f * taper);
        float ry = (ry0 * (1.0f - t) + ry1 * t) * (0.18f + 0.82f * taper);
        float ao = aoRoot + (1.0f - aoRoot) * m_smooth(0.0f, 0.45f, t);

        for (int s = 0; s <= segs; ++s) {
            float u = (float)s / (float)segs;
            float a = u * TWO_PI;
            float ca = m_cos(a), sa = m_sin(a);
            V3 localOff = N * (ca * rx) + B * (sa * ry);
            V3 pos = C + localOff;
            V3 nrm = norm(N * (ca / (rx + 1e-4f)) + B * (sa / (ry + 1e-4f)));
            if (xf) {
                pos = apply_xform(*xf, pos);
                V3 origin = apply_xform(*xf, v3(0,0,0));
                nrm = norm(apply_xform(*xf, nrm) - origin);
            }
            gVerts[gVertCount++] = {pos.x, pos.y, pos.z, nrm.x, nrm.y, nrm.z, u, t, matId, 0.15f, 0.0f, ao};
        }
    }
    int row = segs + 1;
    for (int i = 0; i < steps; ++i) {
        for (int s = 0; s < segs; ++s) {
            uint32_t a = (uint32_t)(baseV + i * row + s);
            uint32_t b = (uint32_t)(baseV + i * row + s + 1);
            uint32_t c = (uint32_t)(baseV + (i + 1) * row + s + 1);
            uint32_t d = (uint32_t)(baseV + (i + 1) * row + s);
            gIndices[gIndexCount++] = a; gIndices[gIndexCount++] = b; gIndices[gIndexCount++] = c;
            gIndices[gIndexCount++] = a; gIndices[gIndexCount++] = c; gIndices[gIndexCount++] = d;
        }
    }
}

// 3. Sculpted Pixar Hair Cap + 18 Sweeping Ribbon Clumps + Eyebrows + Blinking Eyelids
static void emit_hair_and_features(const HeadXform& xf, float blinkAmt) {
    // Base hair volume cap so scalp never gaps through clumps
    build_cube_sphere_cage(5);
    for (int i = 0; i < sNV; ++i) {
        V3 u = sV0[i].p;
        V3 p = v3(u.x * 0.60f, u.y * 0.67f + 0.19f, u.z * 0.62f - 0.04f);
        // Pull front hairline cleanly back above forehead
        float faceMask = m_smooth(0.25f, 0.85f, u.z) * m_smooth(0.42f, -0.10f, u.y);
        p.z -= 0.24f * faceMask;
        p.y += 0.10f * faceMask;
        sV0[i] = {p, u.x * 2.0f, u.y * 2.0f, 0.05f, 0.0f, 0.72f + 0.28f * m_smooth(-0.3f, 0.7f, u.y)};
    }
    catmull_clark_step();
    flush_subdiv_to_gpu(3.0f, &xf);

    // Sweeping front fringe / side-part Pixar hair clumps
    const V3 part = v3(-0.18f, 0.80f, 0.16f);
    // Right-sweeping bangs across forehead
    emit_bezier_tube(part, v3(0.06f, 0.80f, 0.44f), v3(0.32f, 0.64f, 0.56f), v3(0.50f, 0.34f, 0.42f), 0.14f, 0.07f, 0.04f, 0.025f, 14, 10, 3.0f, 0.62f, &xf);
    emit_bezier_tube(part, v3(0.14f, 0.84f, 0.34f), v3(0.46f, 0.66f, 0.42f), v3(0.62f, 0.24f, 0.26f), 0.15f, 0.075f, 0.05f, 0.03f, 14, 10, 3.0f, 0.62f, &xf);
    emit_bezier_tube(v3(-0.08f, 0.78f, 0.28f), v3(0.10f, 0.74f, 0.55f), v3(0.26f, 0.58f, 0.60f), v3(0.38f, 0.44f, 0.53f), 0.11f, 0.055f, 0.03f, 0.02f, 12, 10, 3.0f, 0.65f, &xf);
    // Left cheek-framing sweeps
    emit_bezier_tube(part, v3(-0.38f, 0.74f, 0.36f), v3(-0.56f, 0.46f, 0.38f), v3(-0.54f, 0.08f, 0.24f), 0.13f, 0.07f, 0.045f, 0.028f, 14, 10, 3.0f, 0.62f, &xf);
    emit_bezier_tube(v3(-0.22f, 0.76f, 0.24f), v3(-0.44f, 0.66f, 0.44f), v3(-0.52f, 0.38f, 0.44f), v3(-0.46f, 0.16f, 0.36f), 0.10f, 0.055f, 0.03f, 0.02f, 12, 10, 3.0f, 0.65f, &xf);
    // Crown & side-back cascading volume clumps (12 clumps around back/sides)
    for (int k = 0; k < 12; ++k) {
        float frac = (float)k / 11.0f;
        float ang = -2.25f + frac * 4.50f; // wraps around back from left temple to right temple
        float sx = m_sin(ang), cz = -m_cos(ang);
        V3 p0 = v3(sx * 0.16f, 0.82f, cz * 0.14f - 0.02f);
        V3 p1 = v3(sx * 0.58f, 0.68f, cz * 0.56f - 0.04f);
        V3 p2 = v3(sx * 0.68f, 0.22f, cz * 0.64f - 0.06f);
        V3 p3 = v3(sx * 0.56f, -0.26f + 0.08f * m_cos(ang * 2.0f), cz * 0.52f - 0.05f);
        emit_bezier_tube(p0, p1, p2, p3, 0.16f, 0.085f, 0.07f, 0.04f, 12, 8, 3.0f, 0.58f, &xf);
    }

    // Expressive Curved Eyebrows (MAT_HAIR) + Eyelids (MAT_SKIN, animated blink)
    for (int side = -1; side <= 1; side += 2) {
        float sf = (float)side;
        // Eyebrow arch
        emit_bezier_tube(
            v3(sf * 0.09f, 0.34f, 0.585f),
            v3(sf * 0.17f, 0.385f, 0.595f),
            v3(sf * 0.28f, 0.375f, 0.545f),
            v3(sf * 0.35f, 0.325f, 0.455f),
            0.024f, 0.015f, 0.010f, 0.008f, 10, 8, 3.0f, 0.85f, &xf
        );
        // Upper lash/eyelid rim (sweeps down during blink)
        float lidDrop = blinkAmt * 0.115f;
        emit_bezier_tube(
            v3(sf * 0.085f, 0.225f - lidDrop * 0.3f, 0.565f),
            v3(sf * 0.175f, 0.305f - lidDrop,        0.605f + blinkAmt * 0.015f),
            v3(sf * 0.255f, 0.300f - lidDrop,        0.585f + blinkAmt * 0.015f),
            v3(sf * 0.315f, 0.220f - lidDrop * 0.3f, 0.515f),
            0.020f, 0.016f, 0.015f, 0.012f, 10, 8, 0.0f, 0.82f, &xf
        );
        // Dark crisp upper eyelash line
        emit_bezier_tube(
            v3(sf * 0.095f, 0.222f - lidDrop * 0.3f, 0.576f),
            v3(sf * 0.180f, 0.296f - lidDrop,        0.616f + blinkAmt * 0.015f),
            v3(sf * 0.255f, 0.291f - lidDrop,        0.596f + blinkAmt * 0.015f),
            v3(sf * 0.312f, 0.218f - lidDrop * 0.3f, 0.525f),
            0.009f, 0.007f, 0.007f, 0.006f, 10, 6, 3.0f, 0.55f, &xf
        );
        // Eyelid closure cap when blinking
        if (blinkAmt > 0.08f) {
            emit_sphere(v3(sf * 0.195f, 0.225f + (1.0f - blinkAmt) * 0.06f, 0.480f),
                        v3(0.118f, 0.112f * blinkAmt, 0.116f), 10, 14, 0.0f, 0.35f, 0.15f, 0.90f, &xf, false);
        }
    }
}

// 4. Neck, Shoulders & Stylized Woven Collar Tunic
static void emit_neck_and_tunic(float breathY) {
    // Neck (MAT_SKIN)
    emit_bezier_tube(
        v3(0.0f, -0.34f, -0.04f),
        v3(0.0f, -0.50f, -0.04f),
        v3(0.0f, -0.66f, -0.03f),
        v3(0.0f, -0.82f + breathY, -0.01f),
        0.185f, 0.185f, 0.225f, 0.205f, 10, 18, 0.0f, 0.70f, nullptr
    );
    // Stylized rounded shoulders & tunic torso (MAT_CLOTH = 4)
    build_cube_sphere_cage(6);
    for (int i = 0; i < sNV; ++i) {
        V3 u = sV0[i].p;
        V3 p = v3(u.x * 0.86f, u.y * 0.42f - 0.96f + breathY, u.z * 0.42f - 0.02f);
        // Sculpt gentle shoulder slope & collar dip at front
        float neckDip = m_exp_neg(-((u.x * u.x) / 0.12f + ((u.z - 0.45f) * (u.z - 0.45f)) / 0.25f)) * m_smooth(0.2f, 0.9f, u.y);
        p.y -= 0.11f * neckDip;
        sV0[i] = {p, u.x * 3.0f, u.y * 3.0f, 0.0f, 0.0f, 0.78f + 0.22f * m_smooth(-0.6f, 0.6f, u.y)};
    }
    catmull_clark_step();
    flush_subdiv_to_gpu(4.0f, nullptr);

    // Rolled collar ring around neck base (MAT_CLOTH = 4)
    const int ringSteps = 28, ringSegs = 10;
    const float TWO_PI = 6.2831853071f;
    int baseV = gVertCount;
    if (gVertCount + (ringSteps + 1) * (ringSegs + 1) <= MAX_VERTS &&
        gIndexCount + ringSteps * ringSegs * 6 <= MAX_INDICES) {
        for (int i = 0; i <= ringSteps; ++i) {
            float u = (float)i / (float)ringSteps;
            float a = u * TWO_PI;
            float ca = m_cos(a), sa = m_sin(a);
            V3 center = v3(sa * 0.265f, -0.64f + breathY - 0.055f * ca, ca * 0.245f - 0.02f);
            V3 outDir = norm(v3(sa, 0.22f, ca));
            V3 upDir  = v3(0.0f, 1.0f, 0.0f);
            for (int s = 0; s <= ringSegs; ++s) {
                float v = (float)s / (float)ringSegs;
                float b = v * TWO_PI;
                V3 nrm = norm(outDir * m_cos(b) + upDir * m_sin(b));
                V3 pos = center + nrm * 0.058f;
                gVerts[gVertCount++] = {pos.x, pos.y, pos.z, nrm.x, nrm.y, nrm.z, u * 4.0f, v * 2.0f, 4.0f, 0.0f, 0.0f, 0.85f};
            }
        }
        int row = ringSegs + 1;
        for (int i = 0; i < ringSteps; ++i) {
            for (int s = 0; s < ringSegs; ++s) {
                uint32_t a = (uint32_t)(baseV + i * row + s);
                uint32_t b = (uint32_t)(baseV + (i + 1) * row + s);
                uint32_t c = (uint32_t)(baseV + (i + 1) * row + s + 1);
                uint32_t d = (uint32_t)(baseV + i * row + s + 1);
                gIndices[gIndexCount++] = a; gIndices[gIndexCount++] = b; gIndices[gIndexCount++] = c;
                gIndices[gIndexCount++] = a; gIndices[gIndexCount++] = c; gIndices[gIndexCount++] = d;
            }
        }
    }
}

extern "C" {

void build_frame(float timeSec, float aspect) {
    gVertCount = 0;
    gIndexCount = 0;

    // 3-second living portrait animation: expressive turn, gentle breath, natural blink
    float p = m_clamp(timeSec / 3.0f, 0.0f, 1.0f);
    float headYaw   = -0.46f + 0.92f * m_smooth(0.0f, 1.0f, p);
    float headPitch = -0.05f + 0.08f * m_sin(timeSec * 1.4f);
    float headRoll  = 0.05f * m_cos(timeSec * 1.1f);
    float breathY   = 0.012f * m_sin(timeSec * 2.2f);
    // Natural crisp blink peaking around t = 1.5s (50% contact sheet panel)
    float blinkAmt  = m_exp_neg(-((timeSec - 1.50f) * (timeSec - 1.50f)) / 0.018f);
    float smileAmt  = 0.45f + 0.55f * m_smooth(0.25f, 0.85f, p);

    HeadXform xf = make_head_xform(v3(0.0f, -0.36f, -0.03f), headYaw, headPitch, headRoll);

    // 1. Opaque Pass Geometry
    emit_pixar_head(xf, smileAmt);
    emit_ears(xf);
    emit_hair_and_features(xf, blinkAmt);
    emit_neck_and_tunic(breathY);

    // Inner eye shells (sclera + concave amber iris + pupil)
    for (int side = -1; side <= 1; side += 2) {
        float sf = (float)side;
        emit_sphere(v3(sf * 0.195f, 0.220f, 0.468f), v3(0.112f, 0.112f, 0.112f),
                    14, 20, 1.0f, 0.1f, 0.0f, 1.0f, &xf, true);
    }
    gOpaqueIndexCount = gIndexCount;

    // 2. Transparent Pass Geometry (outer glossy wet cornea shells)
    gTransIndexOffset = gIndexCount;
    for (int side = -1; side <= 1; side += 2) {
        float sf = (float)side;
        emit_sphere(v3(sf * 0.195f, 0.220f, 0.471f), v3(0.117f, 0.117f, 0.117f),
                    14, 20, 2.0f, 0.0f, 0.0f, 1.0f, &xf, true);
    }
    gTransIndexCount = gIndexCount - gTransIndexOffset;

    // Camera (55mm portrait lens FOV ~36 deg) + orbiting golden key light
    V3 camPos = v3(0.0f, 0.18f, 2.85f - 0.18f * m_smooth(0.0f, 1.0f, p));
    V3 camTarget = v3(0.0f, 0.10f, 0.0f);
    float view[16], proj[16], vp[16];
    mat4_lookat(view, camPos, camTarget, v3(0.0f, 1.0f, 0.0f));
    mat4_persp(proj, 0.63f, aspect > 0.1f ? aspect : 1.7777f, 0.1f, 20.0f);
    mat4_mul(vp, proj, view);

    float lightAng = -0.85f + 1.55f * p;
    V3 lightDir = norm(v3(m_sin(lightAng) * 1.4f, 0.85f, m_cos(lightAng) * 1.15f + 0.35f));
    float lView[16], lProj[16], lvp[16];
    mat4_lookat(lView, lightDir * 3.5f, v3(0.0f, 0.0f, 0.0f), v3(0.0f, 1.0f, 0.0f));
    mat4_ortho(lProj, -1.6f, 1.6f, -1.6f, 1.6f, 0.5f, 8.0f);
    mat4_mul(lvp, lProj, lView);

    for (int i = 0; i < 16; ++i) gCameraBuf[i] = vp[i];
    for (int i = 0; i < 16; ++i) gCameraBuf[16 + i] = lvp[i];
    gCameraBuf[32] = camPos.x; gCameraBuf[33] = camPos.y; gCameraBuf[34] = camPos.z;
    gCameraBuf[35] = timeSec;
    gCameraBuf[36] = lightDir.x; gCameraBuf[37] = lightDir.y; gCameraBuf[38] = lightDir.z;
    gCameraBuf[39] = 0.0f;
}

uintptr_t get_vert_ptr()          { return (uintptr_t)gVerts; }
int       get_vert_count()        { return gVertCount; }
uintptr_t get_index_ptr()         { return (uintptr_t)gIndices; }
int       get_index_count()       { return gIndexCount; }
int       get_opaque_index_count(){ return gOpaqueIndexCount; }
int       get_trans_index_offset(){ return gTransIndexOffset; }
int       get_trans_index_count() { return gTransIndexCount; }
uintptr_t get_camera_ptr()        { return (uintptr_t)gCameraBuf; }

} // extern "C"
