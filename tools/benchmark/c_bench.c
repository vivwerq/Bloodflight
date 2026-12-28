// Apples-to-apples host microbenchmark baseline (C / clang -O3, IEEE-754 f64).
// Mirrors the exact algorithms and precision of BLOODFLIGHT's Blood implementation.
// Host x86_64 numbers only — NOT STM32H743/Cortex-M7 WCET or PX4/ArduPilot/Betaflight numbers.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const double GRAVITY = 9.80665;

typedef struct { double x, y, z; } Vec3;
typedef struct { double w, x, y, z; } Quat;
typedef struct { double m[9]; } Mat3;

typedef struct {
    uint64_t seq, ts;
    int validity;
    Vec3 gyro, accel;
    double temp_c;
} ImuSample;

typedef struct {
    ImuSample slots[32];
    uint64_t head, tail, count, dropped;
} Ring32;

static inline double fmax3(double a, double b, double c) {
    double m = a > b ? a : b;
    return m > c ? m : c;
}

static inline Vec3 v_add(Vec3 a, Vec3 b) { return (Vec3){a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline Vec3 v_sub(Vec3 a, Vec3 b) { return (Vec3){a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline Vec3 v_scale(Vec3 a, double s) { return (Vec3){a.x * s, a.y * s, a.z * s}; }
static inline Vec3 v_cross(Vec3 a, Vec3 b) {
    return (Vec3){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static inline double v_norm(Vec3 v) {
    double m = fmax3(fabs(v.x), fabs(v.y), fabs(v.z));
    if (m == 0.0) return 0.0;
    double x = v.x / m, y = v.y / m, z = v.z / m;
    return m * sqrt(x * x + y * y + z * z);
}
static inline int v_try_norm(Vec3 v, Vec3 *out) {
    if (!isfinite(v.x) || !isfinite(v.y) || !isfinite(v.z)) return 0;
    double m = fmax3(fabs(v.x), fabs(v.y), fabs(v.z));
    if (m == 0.0) return 0;
    double x = v.x / m, y = v.y / m, z = v.z / m;
    double d = sqrt(x * x + y * y + z * z);
    if (!isfinite(d) || d == 0.0) return 0;
    *out = (Vec3){x / d, y / d, z / d};
    return 1;
}

static inline int q_try_norm(Quat q, Quat *out) {
    if (!isfinite(q.w) || !isfinite(q.x) || !isfinite(q.y) || !isfinite(q.z)) return 0;
    double m0 = fabs(q.w) > fabs(q.x) ? fabs(q.w) : fabs(q.x);
    double m1 = fabs(q.y) > fabs(q.z) ? fabs(q.y) : fabs(q.z);
    double m = m0 > m1 ? m0 : m1;
    if (m == 0.0) return 0;
    double sw = q.w / m, sx = q.x / m, sy = q.y / m, sz = q.z / m;
    double d = sqrt(sw * sw + sx * sx + sy * sy + sz * sz);
    if (!isfinite(d) || d == 0.0) return 0;
    *out = (Quat){sw / d, sx / d, sy / d, sz / d};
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
static inline Quat q_conj(Quat q) { return (Quat){q.w, -q.x, -q.y, -q.z}; }
static inline Quat q_canon(Quat q) {
    int flip = (q.w < 0.0) || (q.w == 0.0 && q.x < 0.0) ||
               (q.w == 0.0 && q.x == 0.0 && q.y < 0.0) ||
               (q.w == 0.0 && q.x == 0.0 && q.y == 0.0 && q.z < 0.0);
    return flip ? (Quat){-q.w, -q.x, -q.y, -q.z} : q;
}
static inline int q_rot(Quat q, Vec3 v, Vec3 *out) {
    Quat u;
    if (!q_try_norm(q, &u)) return 0;
    Vec3 qv = {u.x, u.y, u.z};
    Vec3 t = v_scale(v_cross(qv, v), 2.0);
    *out = v_add(v_add(v, v_scale(t, u.w)), v_cross(qv, t));
    return 1;
}
static inline int q_from_axis_angle(Vec3 axis, double angle, Quat *out) {
    Vec3 ua;
    if (!isfinite(angle) || !v_try_norm(axis, &ua)) return 0;
    double half = angle * 0.5;
    double s = sin(half), c = cos(half);
    return q_try_norm((Quat){c, ua.x * s, ua.y * s, ua.z * s}, out);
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
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            r.m[i * 3 + j] = a.m[i * 3 + 0] * b.m[0 * 3 + j]
                           + a.m[i * 3 + 1] * b.m[1 * 3 + j]
                           + a.m[i * 3 + 2] * b.m[2 * 3 + j];
        }
    }
    return r;
}

typedef struct {
    Quat q;
    Vec3 i_bias;
    double i_r, i_p, i_y;
    double prev_r, prev_p, prev_y;
    double d_r, d_p, d_y;
    int init;
} FlightState;

static inline double clamp_sym(double x, double lim) {
    return x < -lim ? -lim : (x > lim ? lim : x);
}
static inline double clamp_unit(double x) {
    return x < 0.0 ? 0.0 : (x > 1.0 ? 1.0 : x);
}

static uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

// Keep compiler from dead-code eliminating the loop body.
static volatile double g_sink = 0.0;
static volatile uint64_t g_isink = 0;

static void report(const char *name, uint64_t iters, uint64_t dt_ns, double chk) {
    double ns_op = (double)dt_ns / (double)iters;
    double mops = (double)iters / ((double)dt_ns * 1e-3);
    printf("C,%s,%llu,%.2f,%.2f,%.6f\n", name, (unsigned long long)iters, ns_op, mops, chk);
    g_sink += chk;
}

int main(void) {
    const uint64_t ITERS_MATH = 5000000ULL;
    const uint64_t ITERS_RING = 5000000ULL;
    const uint64_t ITERS_TICK = 2000000ULL;

    // 1. Vec3 normalize + cross
    {
        Vec3 a = {1.2, -3.4, 5.6}, b = {-0.7, 2.1, 4.3};
        double acc = 0.0;
        uint64_t t0 = now_ns();
        for (uint64_t i = 0; i < ITERS_MATH; i++) {
            Vec3 c = v_cross(a, b);
            Vec3 u;
            if (v_try_norm(c, &u)) acc += u.x;
            a.x += 1e-9;
        }
        report("vec3_cross_norm", ITERS_MATH, now_ns() - t0, acc);
    }

    // 2. Quaternion mul + rotate Vec3
    {
        Quat q = {0.9238795325, 0.2, -0.15, 0.2899};
        Quat dq = {0.999998, 0.001, -0.001, 0.001};
        Vec3 v = {1.0, -2.0, 3.0};
        double acc = 0.0;
        uint64_t t0 = now_ns();
        for (uint64_t i = 0; i < ITERS_MATH; i++) {
            Quat qn;
            if (q_try_norm(q_mul(q, dq), &qn)) {
                q = qn;
                Vec3 r;
                if (q_rot(q, v, &r)) acc += r.z;
            }
        }
        report("quat_mul_rotate", ITERS_MATH, now_ns() - t0, acc);
    }

    // 3. Matrix3 from_quaternion + multiply
    {
        Quat q = {0.9238795325, 0.2, -0.15, 0.2899};
        q_try_norm(q, &q);
        Mat3 acc_m = m_from_q(q);
        Mat3 b = m_from_q((Quat){0.999998, 0.001, -0.001, 0.001});
        uint64_t t0 = now_ns();
        for (uint64_t i = 0; i < ITERS_MATH; i++) {
            acc_m = m_mul(acc_m, b);
        }
        report("mat3_mul", ITERS_MATH, now_ns() - t0, acc_m.m[0] + acc_m.m[4] + acc_m.m[8]);
    }

    // 4. ImuRingBuffer push/pop (32 slots)
    {
        Ring32 rb = {0};
        ImuSample s = {.seq = 1, .ts = 1000, .validity = 1, .gyro = {0.1, 0.2, 0.3}, .accel = {0.0, 0.0, -GRAVITY}};
        uint64_t sum = 0;
        uint64_t t0 = now_ns();
        for (uint64_t i = 0; i < ITERS_RING; i++) {
            s.seq = i;
            rb.slots[rb.tail] = s;
            rb.tail = (rb.tail + 1) & 31;
            rb.count++;
            ImuSample out = rb.slots[rb.head];
            rb.head = (rb.head + 1) & 31;
            rb.count--;
            sum += out.seq;
        }
        g_isink += sum;
        report("ring32_push_pop", ITERS_RING, now_ns() - t0, (double)(sum & 0xffff));
    }

    // 5. Full 1 kHz flight-control tick (comp filter + attitude + PID + Quad-X mix + gate)
    {
        FlightState st = {.q = {1.0, 0.0, 0.0, 0.0}};
        const double dt = 0.001;
        const double d_alpha = (2.0 * M_PI * 40.0 * dt) / (1.0 + 2.0 * M_PI * 40.0 * dt);
        double acc = 0.0;
        uint64_t t0 = now_ns();
        for (uint64_t i = 0; i < ITERS_TICK; i++) {
            Vec3 gyro = {0.02 * sin((double)i * 0.001), -0.01, 0.005};
            Vec3 accel = {0.15, -0.1, -GRAVITY};
            double gmag = v_norm(accel) / GRAVITY;
            Vec3 corr = st.i_bias;
            if (gmag >= 0.65 && gmag <= 1.35) {
                Vec3 md, ed;
                v_try_norm(v_scale(accel, -1.0), &md);
                q_rot(q_conj(st.q), (Vec3){0.0, 0.0, 1.0}, &ed);
                Vec3 e = v_cross(md, ed);
                st.i_bias.x = clamp_sym(st.i_bias.x + e.x * 0.05 * dt, 0.25);
                st.i_bias.y = clamp_sym(st.i_bias.y + e.y * 0.05 * dt, 0.25);
                st.i_bias.z = clamp_sym(st.i_bias.z + e.z * 0.05 * dt, 0.25);
                corr = v_add(v_scale(e, 1.5), st.i_bias);
            }
            Vec3 omega = v_add(gyro, corr);
            double wn = v_norm(omega);
            Quat dq = {1.0, 0.0, 0.0, 0.0};
            if (wn > 1e-12) q_from_axis_angle(omega, wn * dt, &dq);
            Quat nq;
            if (q_try_norm(q_mul(st.q, dq), &nq)) st.q = q_canon(nq);

            // Attitude error (target = identity)
            Quat qe = q_canon(q_conj(st.q));
            double sp_r = clamp_sym(2.0 * qe.x * 5.5, 5.0);
            double sp_p = clamp_sym(2.0 * qe.y * 5.5, 5.0);
            double sp_y = clamp_sym(2.0 * qe.z * 3.0, 3.5);

            // Rate PID (roll/pitch/yaw)
            double er = sp_r - gyro.x, ep = sp_p - gyro.y, ey = sp_y - gyro.z;
            double dr = st.init ? -(gyro.x - st.prev_r) / dt : 0.0;
            double dp = st.init ? -(gyro.y - st.prev_p) / dt : 0.0;
            double dy = st.init ? -(gyro.z - st.prev_y) / dt : 0.0;
            st.d_r = st.init ? st.d_r + d_alpha * (dr - st.d_r) : dr;
            st.d_p = st.init ? st.d_p + d_alpha * (dp - st.d_p) : dp;
            st.d_y = st.init ? st.d_y + d_alpha * (dy - st.d_y) : dy;
            st.prev_r = gyro.x; st.prev_p = gyro.y; st.prev_y = gyro.z; st.init = 1;
            st.i_r = clamp_sym(st.i_r + er * dt, 0.25 / 0.08);
            st.i_p = clamp_sym(st.i_p + ep * dt, 0.25 / 0.08);
            st.i_y = clamp_sym(st.i_y + ey * dt, 0.25 / 0.10);
            double wr = clamp_sym(0.22 * er + 0.08 * st.i_r + 0.006 * st.d_r, 0.70);
            double wp = clamp_sym(0.22 * ep + 0.08 * st.i_p + 0.006 * st.d_p, 0.70);
            double wy = clamp_sym(0.35 * ey + 0.10 * st.i_y, 0.50);

            // Quad-X mix + desaturation + inhibit check
            double t = 0.4;
            double m0 = t - wr + wp + wy, m1 = t + wr - wp + wy, m2 = t + wr + wp - wy, m3 = t - wr - wp - wy;
            double mn = fmax3(-m0, -m1, -m2); if (-m3 > mn) mn = -m3; mn = -mn;
            double mx = fmax3(m0, m1, m2); if (m3 > mx) mx = m3;
            double span = mx - mn;
            double sc = span > 1.0 ? 1.0 / span : 1.0;
            m0 = t + (-wr + wp + wy) * sc;
            m1 = t + (wr - wp + wy) * sc;
            m2 = t + (wr + wp - wy) * sc;
            m3 = t + (-wr - wp - wy) * sc;
            acc += clamp_unit(m0) + clamp_unit(m1) + clamp_unit(m2) + clamp_unit(m3);
        }
        report("full_1khz_tick", ITERS_TICK, now_ns() - t0, acc);
    }

    return 0;
}
