// Optimized host microbenchmark (C / clang -O3 -march=x86-64-v3) mirroring blood_bench_opt.
// Measures 5 trials and reports median/min/max ns/op honestly alongside BloodOpt & RustOpt.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const double GRAVITY = 9.80665;
static const float GRAVITY_F32 = 9.80665f;

typedef struct { double x, y, z; } Vec3;
typedef struct { double w, x, y, z; } Quat;
typedef struct { double m[9]; } Mat3;
typedef struct { float w, x, y, z; } Quatf;

typedef struct {
    uint64_t seq, ts;
    int validity;
    double gyro[3], accel[3];
    double temp_c;
} ImuSample;

typedef struct {
    ImuSample slots[32];
    uint64_t head, tail, count;
} Ring32;

static inline double fmax2(double a, double b) { return a > b ? a : b; }
static inline double fmin2(double a, double b) { return a < b ? a : b; }
static inline double clamp_sym(double x, double lim) { return x < -lim ? -lim : (x > lim ? lim : x); }
static inline double clamp_unit(double x) { return x < 0.0 ? 0.0 : (x > 1.0 ? 1.0 : x); }
static inline float fmax2f(float a, float b) { return a > b ? a : b; }
static inline float fmin2f(float a, float b) { return a < b ? a : b; }
static inline float clamp_sym_f(float x, float lim) { return x < -lim ? -lim : (x > lim ? lim : x); }
static inline float clamp_unit_f(float x) { return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x); }

static inline Vec3 v_cross(Vec3 a, Vec3 b) {
    return (Vec3){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static inline int v_try_norm_fast(Vec3 v, Vec3 *out) {
    double n2 = v.x * v.x + v.y * v.y + v.z * v.z;
    if (n2 > 1e-200 && n2 < 1e200) {
        double inv = 1.0 / sqrt(n2);
        *out = (Vec3){v.x * inv, v.y * inv, v.z * inv};
        return 1;
    }
    if (!isfinite(v.x) || !isfinite(v.y) || !isfinite(v.z)) return 0;
    double m = fmax2(fabs(v.x), fmax2(fabs(v.y), fabs(v.z)));
    if (m == 0.0) return 0;
    double x = v.x / m, y = v.y / m, z = v.z / m;
    double d = sqrt(x * x + y * y + z * z);
    if (!isfinite(d) || d == 0.0) return 0;
    double inv = 1.0 / d;
    *out = (Vec3){x * inv, y * inv, z * inv};
    return 1;
}
static inline int q_try_norm_fast(Quat q, Quat *out) {
    double n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (n2 > 1e-200 && n2 < 1e200) {
        double inv = 1.0 / sqrt(n2);
        *out = (Quat){q.w * inv, q.x * inv, q.y * inv, q.z * inv};
        return 1;
    }
    if (!isfinite(q.w) || !isfinite(q.x) || !isfinite(q.y) || !isfinite(q.z)) return 0;
    double m = fmax2(fmax2(fabs(q.w), fabs(q.x)), fmax2(fabs(q.y), fabs(q.z)));
    if (m == 0.0) return 0;
    double sw = q.w / m, sx = q.x / m, sy = q.y / m, sz = q.z / m;
    double d = sqrt(sw * sw + sx * sx + sy * sy + sz * sz);
    if (!isfinite(d) || d == 0.0) return 0;
    double inv = 1.0 / d;
    *out = (Quat){sw * inv, sx * inv, sy * inv, sz * inv};
    return 1;
}
static inline Quat q_mul(Quat a, Quat b) {
    return (Quat){
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}
static inline Vec3 q_rot_unit(Quat u, Vec3 v) {
    double tx = 2.0 * (u.y * v.z - u.z * v.y);
    double ty = 2.0 * (u.z * v.x - u.x * v.z);
    double tz = 2.0 * (u.x * v.y - u.y * v.x);
    return (Vec3){
        v.x + u.w * tx + (u.y * tz - u.z * ty),
        v.y + u.w * ty + (u.z * tx - u.x * tz),
        v.z + u.w * tz + (u.x * ty - u.y * tx),
    };
}
static inline Vec3 q_inv_rot_unit_z(Quat u) {
    return (Vec3){
        2.0 * (u.x * u.z - u.w * u.y),
        2.0 * (u.y * u.z + u.w * u.x),
        1.0 - 2.0 * (u.x * u.x + u.y * u.y),
    };
}
static inline Quat q_from_small_omega_dt(double wx, double wy, double wz, double dt) {
    double ax = wx * dt * 0.5, ay = wy * dt * 0.5, az = wz * dt * 0.5;
    double a2 = ax * ax + ay * ay + az * az;
    if (a2 < 1e-4) {
        double s = 1.0 - a2 * (1.0 / 6.0), c = 1.0 - a2 * 0.5;
        return (Quat){c, ax * s, ay * s, az * s};
    }
    double a = sqrt(a2), s = sin(a) / a, c = cos(a);
    return (Quat){c, ax * s, ay * s, az * s};
}
static inline Mat3 m_from_q(Quat u) {
    double xx = u.x * u.x, yy = u.y * u.y, zz = u.z * u.z;
    double xy = u.x * u.y, xz = u.x * u.z, yz = u.y * u.z;
    double wx = u.w * u.x, wy = u.w * u.y, wz = u.w * u.z;
    return (Mat3){{
        1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy),
        2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx),
        2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy),
    }};
}
static inline Mat3 m_mul(Mat3 a, Mat3 b) {
    Mat3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            r.m[i * 3 + j] = a.m[i * 3] * b.m[j] + a.m[i * 3 + 1] * b.m[3 + j] + a.m[i * 3 + 2] * b.m[6 + j];
    return r;
}
static inline int q_try_norm_f32(Quatf q, Quatf *out) {
    float n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (n2 > 1e-30f && n2 < 1e30f) {
        float inv = 1.0f / sqrtf(n2);
        *out = (Quatf){q.w * inv, q.x * inv, q.y * inv, q.z * inv};
        return 1;
    }
    return 0;
}
static inline Quatf q_mul_f32(Quatf a, Quatf b) {
    return (Quatf){
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

static uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}
static void sort5(double a[5]) {
    for (int i = 0; i < 5; i++)
        for (int j = i + 1; j < 5; j++)
            if (a[j] < a[i]) { double t = a[i]; a[i] = a[j]; a[j] = t; }
}
static volatile double g_sink = 0.0;
static void emit_row(const char *name, uint64_t iters, double s[5], double chk) {
    sort5(s);
    printf("COpt,%s,%llu,%.2f,%.2f,%.2f,%.6f\n", name, (unsigned long long)iters, s[2], s[0], s[4], chk);
    g_sink += chk;
}

static double b_vec3(uint64_t iters, double *chk) {
    Vec3 a = {1.2, -3.4, 5.6}, b = {-0.7, 2.1, 4.3};
    double acc = 0.0;
    uint64_t t0 = now_ns();
    for (uint64_t i = 0; i < iters; i++) {
        Vec3 u;
        if (v_try_norm_fast(v_cross(a, b), &u)) acc += u.x;
        a.x += 1e-9;
    }
    uint64_t dt = now_ns() - t0;
    *chk = acc;
    return (double)dt / (double)iters;
}
static double b_quat(uint64_t iters, double *chk) {
    Quat q = {0.9238795325, 0.2, -0.15, 0.2899}, dq = {0.999998, 0.001, -0.001, 0.001};
    Vec3 v = {1.0, -2.0, 3.0};
    double acc = 0.0;
    uint64_t t0 = now_ns();
    for (uint64_t i = 0; i < iters; i++) {
        Quat qn;
        if (q_try_norm_fast(q_mul(q, dq), &qn)) { q = qn; acc += q_rot_unit(q, v).z; }
    }
    uint64_t dt = now_ns() - t0;
    *chk = acc;
    return (double)dt / (double)iters;
}
static double b_mat3(uint64_t iters, double *chk) {
    Quat qm = {1, 0, 0, 0};
    q_try_norm_fast((Quat){0.9238795325, 0.2, -0.15, 0.2899}, &qm);
    Mat3 a = m_from_q(qm), b = m_from_q((Quat){0.999998, 0.001, -0.001, 0.001});
    uint64_t t0 = now_ns();
    for (uint64_t i = 0; i < iters; i++) a = m_mul(a, b);
    uint64_t dt = now_ns() - t0;
    *chk = a.m[0] + a.m[4] + a.m[8];
    return (double)dt / (double)iters;
}
static double b_ring(uint64_t iters, double *chk) {
    Ring32 rb = {0};
    ImuSample s = {.seq = 1, .ts = 1000, .validity = 1, .gyro = {0.1, 0.2, 0.3}, .accel = {0, 0, -GRAVITY}, .temp_c = 25.0};
    uint64_t sum = 0;
    uint64_t t0 = now_ns();
    for (uint64_t i = 0; i < iters; i++) {
        uint64_t v = i;
        __asm__ volatile("" : "+r"(v));
        s.seq = v;
        rb.slots[rb.tail & 31] = s;
        rb.tail++;
        ImuSample out = rb.slots[rb.head & 31];
        rb.head++;
        uint64_t o = out.seq;
        __asm__ volatile("" : "+r"(o));
        sum += o;
    }
    uint64_t dt = now_ns() - t0;
    *chk = (double)(sum & 0xffff);
    return (double)dt / (double)iters;
}
static double b_tick_f64(uint64_t iters, double *chk) {
    double gx_lut[64];
    for (int k = 0; k < 64; k++) gx_lut[k] = 0.02 * sin((double)k * 0.09817477042468103);
    Quat fq = {1, 0, 0, 0};
    Vec3 ib = {0, 0, 0};
    double ir = 0, ip = 0, iy = 0, pr = 0, pp = 0, py = 0, drs = 0, dps = 0, dys = 0, acc = 0;
    int init = 0;
    const double dt = 0.001, inv_dt = 1000.0;
    const double d_alpha = (2.0 * M_PI * 40.0 * dt) / (1.0 + 2.0 * M_PI * 40.0 * dt);
    const double glo2 = (0.65 * GRAVITY) * (0.65 * GRAVITY), ghi2 = (1.35 * GRAVITY) * (1.35 * GRAVITY);
    uint64_t t0 = now_ns();
    for (uint64_t i = 0; i < iters; i++) {
        double gx = gx_lut[i & 63], gy = -0.01, gz = 0.005;
        double ax = 0.15, ay = -0.1, az = -GRAVITY;
        double an2 = ax * ax + ay * ay + az * az;
        double cx = ib.x, cy = ib.y, cz = ib.z;
        if (an2 >= glo2 && an2 <= ghi2) {
            double inv_a = 1.0 / sqrt(an2);
            double mdx = -ax * inv_a, mdy = -ay * inv_a, mdz = -az * inv_a;
            Vec3 ed = q_inv_rot_unit_z(fq);
            double ex = mdy * ed.z - mdz * ed.y, ey = mdz * ed.x - mdx * ed.z, ez = mdx * ed.y - mdy * ed.x;
            ib.x = clamp_sym(ib.x + ex * 0.00005, 0.25);
            ib.y = clamp_sym(ib.y + ey * 0.00005, 0.25);
            ib.z = clamp_sym(ib.z + ez * 0.00005, 0.25);
            cx = ex * 1.5 + ib.x; cy = ey * 1.5 + ib.y; cz = ez * 1.5 + ib.z;
        }
        Quat dq = q_from_small_omega_dt(gx + cx, gy + cy, gz + cz, dt), nq;
        if (q_try_norm_fast(q_mul(fq, dq), &nq))
            fq = nq.w < 0.0 ? (Quat){-nq.w, -nq.x, -nq.y, -nq.z} : nq;
        double spr = clamp_sym(-11.0 * fq.x, 5.0), spp = clamp_sym(-11.0 * fq.y, 5.0), spy = clamp_sym(-6.0 * fq.z, 3.5);
        double er = spr - gx, ep = spp - gy, ey = spy - gz;
        double dr = init ? -(gx - pr) * inv_dt : 0.0, dp = init ? -(gy - pp) * inv_dt : 0.0, dy = init ? -(gz - py) * inv_dt : 0.0;
        drs = init ? drs + d_alpha * (dr - drs) : dr;
        dps = init ? dps + d_alpha * (dp - dps) : dp;
        dys = init ? dys + d_alpha * (dy - dys) : dy;
        pr = gx; pp = gy; py = gz; init = 1;
        ir = clamp_sym(ir + er * dt, 3.125); ip = clamp_sym(ip + ep * dt, 3.125); iy = clamp_sym(iy + ey * dt, 2.5);
        double wr = clamp_sym(0.22 * er + 0.08 * ir + 0.006 * drs, 0.70);
        double wp = clamp_sym(0.22 * ep + 0.08 * ip + 0.006 * dps, 0.70);
        double wy = clamp_sym(0.35 * ey + 0.10 * iy, 0.50);
        double t = 0.4, o0 = -wr + wp + wy, o1 = wr - wp + wy, o2 = wr + wp - wy, o3 = -wr - wp - wy;
        double mn = fmin2(fmin2(o0, o1), fmin2(o2, o3)), mx = fmax2(fmax2(o0, o1), fmax2(o2, o3));
        double span = mx - mn, sc = span > 1.0 ? 1.0 / span : 1.0;
        acc += clamp_unit(t + o0 * sc) + clamp_unit(t + o1 * sc) + clamp_unit(t + o2 * sc) + clamp_unit(t + o3 * sc);
    }
    uint64_t dt_ns = now_ns() - t0;
    *chk = acc;
    return (double)dt_ns / (double)iters;
}
static double b_tick_f32(uint64_t iters, double *chk) {
    float gx_lut[64];
    for (int k = 0; k < 64; k++) gx_lut[k] = (float)(0.02 * sin((double)k * 0.09817477042468103));
    Quatf fq = {1, 0, 0, 0};
    float ibx = 0, iby = 0, ibz = 0, ir = 0, ip = 0, iy = 0, pr = 0, pp = 0, py = 0, drs = 0, dps = 0, dys = 0, acc = 0;
    int init = 0;
    const float dt = 0.001f, inv_dt = 1000.0f, d_alpha = 0.20084376f;
    const float glo2 = (0.65f * GRAVITY_F32) * (0.65f * GRAVITY_F32), ghi2 = (1.35f * GRAVITY_F32) * (1.35f * GRAVITY_F32);
    uint64_t t0 = now_ns();
    for (uint64_t i = 0; i < iters; i++) {
        float gx = gx_lut[i & 63], gy = -0.01f, gz = 0.005f;
        float ax = 0.15f, ay = -0.1f, az = -GRAVITY_F32;
        float an2 = ax * ax + ay * ay + az * az;
        float cx = ibx, cy = iby, cz = ibz;
        if (an2 >= glo2 && an2 <= ghi2) {
            float inv_a = 1.0f / sqrtf(an2);
            float mdx = -ax * inv_a, mdy = -ay * inv_a, mdz = -az * inv_a;
            float edx = 2.0f * (fq.x * fq.z - fq.w * fq.y), edy = 2.0f * (fq.y * fq.z + fq.w * fq.x), edz = 1.0f - 2.0f * (fq.x * fq.x + fq.y * fq.y);
            float ex = mdy * edz - mdz * edy, ey = mdz * edx - mdx * edz, ez = mdx * edy - mdy * edx;
            ibx = clamp_sym_f(ibx + ex * 0.00005f, 0.25f); iby = clamp_sym_f(iby + ey * 0.00005f, 0.25f); ibz = clamp_sym_f(ibz + ez * 0.00005f, 0.25f);
            cx = ex * 1.5f + ibx; cy = ey * 1.5f + iby; cz = ez * 1.5f + ibz;
        }
        float hx = (gx + cx) * (dt * 0.5f), hy = (gy + cy) * (dt * 0.5f), hz = (gz + cz) * (dt * 0.5f);
        float a2 = hx * hx + hy * hy + hz * hz;
        Quatf dq, nq;
        if (a2 < 1e-4f) {
            float s = 1.0f - a2 * 0.16666667f, c = 1.0f - a2 * 0.5f;
            dq = (Quatf){c, hx * s, hy * s, hz * s};
        } else {
            float ang = sqrtf(a2), s = sinf(ang) / ang, c = cosf(ang);
            dq = (Quatf){c, hx * s, hy * s, hz * s};
        }
        if (q_try_norm_f32(q_mul_f32(fq, dq), &nq))
            fq = nq.w < 0.0f ? (Quatf){-nq.w, -nq.x, -nq.y, -nq.z} : nq;
        float spr = clamp_sym_f(-11.0f * fq.x, 5.0f), spp = clamp_sym_f(-11.0f * fq.y, 5.0f), spy = clamp_sym_f(-6.0f * fq.z, 3.5f);
        float er = spr - gx, ep = spp - gy, ey = spy - gz;
        float dr = init ? -(gx - pr) * inv_dt : 0.0f, dp = init ? -(gy - pp) * inv_dt : 0.0f, dy = init ? -(gz - py) * inv_dt : 0.0f;
        drs = init ? drs + d_alpha * (dr - drs) : dr; dps = init ? dps + d_alpha * (dp - dps) : dp; dys = init ? dys + d_alpha * (dy - dys) : dy;
        pr = gx; pp = gy; py = gz; init = 1;
        ir = clamp_sym_f(ir + er * dt, 3.125f); ip = clamp_sym_f(ip + ep * dt, 3.125f); iy = clamp_sym_f(iy + ey * dt, 2.5f);
        float wr = clamp_sym_f(0.22f * er + 0.08f * ir + 0.006f * drs, 0.70f);
        float wp = clamp_sym_f(0.22f * ep + 0.08f * ip + 0.006f * dps, 0.70f);
        float wy = clamp_sym_f(0.35f * ey + 0.10f * iy, 0.50f);
        float t = 0.4f, o0 = -wr + wp + wy, o1 = wr - wp + wy, o2 = wr + wp - wy, o3 = -wr - wp - wy;
        float mn = fmin2f(fmin2f(o0, o1), fmin2f(o2, o3)), mx = fmax2f(fmax2f(o0, o1), fmax2f(o2, o3));
        float span = mx - mn, sc = span > 1.0f ? 1.0f / span : 1.0f;
        acc += clamp_unit_f(t + o0 * sc) + clamp_unit_f(t + o1 * sc) + clamp_unit_f(t + o2 * sc) + clamp_unit_f(t + o3 * sc);
    }
    uint64_t dt_ns = now_ns() - t0;
    *chk = (double)acc;
    return (double)dt_ns / (double)iters;
}

int main(void) {
    const uint64_t it_m = 5000000ULL, it_t = 2000000ULL;
    double s1[5], s2[5], s3[5], s4[5], s5[5], s6[5], c1, c2, c3, c4, c5, c6;
    for (int k = 0; k < 5; k++) {
        s1[k] = b_vec3(it_m, &c1);
        s2[k] = b_quat(it_m, &c2);
        s3[k] = b_mat3(it_m, &c3);
        s4[k] = b_ring(it_m, &c4);
        s5[k] = b_tick_f64(it_t, &c5);
        s6[k] = b_tick_f32(it_t, &c6);
    }
    emit_row("vec3_cross_norm", it_m, s1, c1);
    emit_row("quat_mul_rot_unit", it_m, s2, c2);
    emit_row("mat3_mul", it_m, s3, c3);
    emit_row("ring32_push_pop", it_m, s4, c4);
    emit_row("full_tick_f64", it_t, s5, c5);
    emit_row("full_tick_f32", it_t, s6, c6);
    return 0;
}
