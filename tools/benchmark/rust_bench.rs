// Apples-to-apples host microbenchmark baseline (Rust / rustc -C opt-level=3, IEEE-754 f64).
// Mirrors the exact algorithms and precision of BLOODFLIGHT's Blood implementation.
// Host x86_64 numbers only — NOT STM32H743/Cortex-M7 WCET or PX4/ArduPilot/Betaflight numbers.
use std::hint::black_box;
use std::time::Instant;

const GRAVITY: f64 = 9.806_65;

#[derive(Clone, Copy)]
struct Vec3 { x: f64, y: f64, z: f64 }
#[derive(Clone, Copy)]
struct Quat { w: f64, x: f64, y: f64, z: f64 }
#[derive(Clone, Copy)]
struct Mat3 { m: [f64; 9] }

#[allow(dead_code)]
#[derive(Clone, Copy, Default)]
struct ImuSample {
    seq: u64,
    ts: u64,
    validity: i32,
    gyro: [f64; 3],
    accel: [f64; 3],
    temp_c: f64,
}

struct Ring32 {
    slots: [ImuSample; 32],
    head: usize,
    tail: usize,
    count: usize,
}

#[inline]
fn v_add(a: Vec3, b: Vec3) -> Vec3 { Vec3 { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z } }
#[inline]
fn v_scale(a: Vec3, s: f64) -> Vec3 { Vec3 { x: a.x * s, y: a.y * s, z: a.z * s } }
#[inline]
fn v_cross(a: Vec3, b: Vec3) -> Vec3 {
    Vec3 { x: a.y * b.z - a.z * b.y, y: a.z * b.x - a.x * b.z, z: a.x * b.y - a.y * b.x }
}
#[inline]
fn v_norm(v: Vec3) -> f64 {
    let m = v.x.abs().max(v.y.abs().max(v.z.abs()));
    if m == 0.0 { return 0.0; }
    let (x, y, z) = (v.x / m, v.y / m, v.z / m);
    m * (x * x + y * y + z * z).sqrt()
}
#[inline]
fn v_try_norm(v: Vec3) -> Option<Vec3> {
    if !v.x.is_finite() || !v.y.is_finite() || !v.z.is_finite() { return None; }
    let m = v.x.abs().max(v.y.abs().max(v.z.abs()));
    if m == 0.0 { return None; }
    let (x, y, z) = (v.x / m, v.y / m, v.z / m);
    let d = (x * x + y * y + z * z).sqrt();
    if !d.is_finite() || d == 0.0 { return None; }
    Some(Vec3 { x: x / d, y: y / d, z: z / d })
}
#[inline]
fn q_try_norm(q: Quat) -> Option<Quat> {
    if !q.w.is_finite() || !q.x.is_finite() || !q.y.is_finite() || !q.z.is_finite() { return None; }
    let m = q.w.abs().max(q.x.abs()).max(q.y.abs().max(q.z.abs()));
    if m == 0.0 { return None; }
    let (sw, sx, sy, sz) = (q.w / m, q.x / m, q.y / m, q.z / m);
    let d = (sw * sw + sx * sx + sy * sy + sz * sz).sqrt();
    if !d.is_finite() || d == 0.0 { return None; }
    Some(Quat { w: sw / d, x: sx / d, y: sy / d, z: sz / d })
}
#[inline]
fn q_mul(a: Quat, b: Quat) -> Quat {
    Quat {
        w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    }
}
#[inline]
fn q_conj(q: Quat) -> Quat { Quat { w: q.w, x: -q.x, y: -q.y, z: -q.z } }
#[inline]
fn q_canon(q: Quat) -> Quat {
    let flip = q.w < 0.0 || (q.w == 0.0 && q.x < 0.0)
        || (q.w == 0.0 && q.x == 0.0 && q.y < 0.0)
        || (q.w == 0.0 && q.x == 0.0 && q.y == 0.0 && q.z < 0.0);
    if flip { Quat { w: -q.w, x: -q.x, y: -q.y, z: -q.z } } else { q }
}
#[inline]
fn q_rot(q: Quat, v: Vec3) -> Option<Vec3> {
    let u = q_try_norm(q)?;
    let qv = Vec3 { x: u.x, y: u.y, z: u.z };
    let t = v_scale(v_cross(qv, v), 2.0);
    Some(v_add(v_add(v, v_scale(t, u.w)), v_cross(qv, t)))
}
#[inline]
fn q_from_axis_angle(axis: Vec3, angle: f64) -> Option<Quat> {
    if !angle.is_finite() { return None; }
    let ua = v_try_norm(axis)?;
    let (s, c) = (angle * 0.5).sin_cos();
    q_try_norm(Quat { w: c, x: ua.x * s, y: ua.y * s, z: ua.z * s })
}
#[inline]
fn m_from_q(u: Quat) -> Mat3 {
    let (xx, yy, zz) = (u.x * u.x, u.y * u.y, u.z * u.z);
    let (xy, xz, yz) = (u.x * u.y, u.x * u.z, u.y * u.z);
    let (wx, wy, wz) = (u.w * u.x, u.w * u.y, u.w * u.z);
    Mat3 { m: [
        1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy),
        2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx),
        2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy),
    ] }
}
#[inline]
fn m_mul(a: Mat3, b: Mat3) -> Mat3 {
    let mut r = [0.0; 9];
    for i in 0..3 {
        for j in 0..3 {
            r[i * 3 + j] = a.m[i * 3] * b.m[j]
                + a.m[i * 3 + 1] * b.m[3 + j]
                + a.m[i * 3 + 2] * b.m[6 + j];
        }
    }
    Mat3 { m: r }
}
#[inline]
fn clamp_sym(x: f64, lim: f64) -> f64 { x.clamp(-lim, lim) }

fn report(name: &str, iters: u64, dt_ns: u128, chk: f64) {
    let ns_op = dt_ns as f64 / iters as f64;
    let mops = iters as f64 / (dt_ns as f64 * 1e-3);
    println!("Rust,{name},{iters},{ns_op:.2},{mops:.2},{chk:.6}");
    black_box(chk);
}

fn main() {
    const ITERS_MATH: u64 = 5_000_000;
    const ITERS_RING: u64 = 5_000_000;
    const ITERS_TICK: u64 = 2_000_000;

    // 1. Vec3 cross + normalize
    {
        let mut a = Vec3 { x: 1.2, y: -3.4, z: 5.6 };
        let b = Vec3 { x: -0.7, y: 2.1, z: 4.3 };
        let mut acc = 0.0;
        let t0 = Instant::now();
        for _ in 0..ITERS_MATH {
            if let Some(u) = v_try_norm(v_cross(a, b)) { acc += u.x; }
            a.x += 1e-9;
        }
        report("vec3_cross_norm", ITERS_MATH, t0.elapsed().as_nanos(), acc);
    }

    // 2. Quaternion mul + rotate Vec3
    {
        let mut q = Quat { w: 0.9238795325, x: 0.2, y: -0.15, z: 0.2899 };
        let dq = Quat { w: 0.999998, x: 0.001, y: -0.001, z: 0.001 };
        let v = Vec3 { x: 1.0, y: -2.0, z: 3.0 };
        let mut acc = 0.0;
        let t0 = Instant::now();
        for _ in 0..ITERS_MATH {
            if let Some(qn) = q_try_norm(q_mul(q, dq)) {
                q = qn;
                if let Some(r) = q_rot(q, v) { acc += r.z; }
            }
        }
        report("quat_mul_rotate", ITERS_MATH, t0.elapsed().as_nanos(), acc);
    }

    // 3. Matrix3 multiply
    {
        let q = q_try_norm(Quat { w: 0.9238795325, x: 0.2, y: -0.15, z: 0.2899 }).unwrap();
        let mut acc_m = m_from_q(q);
        let b = m_from_q(Quat { w: 0.999998, x: 0.001, y: -0.001, z: 0.001 });
        let t0 = Instant::now();
        for _ in 0..ITERS_MATH {
            acc_m = m_mul(acc_m, b);
        }
        report("mat3_mul", ITERS_MATH, t0.elapsed().as_nanos(), acc_m.m[0] + acc_m.m[4] + acc_m.m[8]);
    }

    // 4. ImuRingBuffer push/pop (32 slots)
    {
        let mut rb = Ring32 { slots: [ImuSample::default(); 32], head: 0, tail: 0, count: 0 };
        let mut s = ImuSample { seq: 1, ts: 1000, validity: 1, gyro: [0.1, 0.2, 0.3], accel: [0.0, 0.0, -GRAVITY], temp_c: 25.0 };
        let mut sum: u64 = 0;
        let t0 = Instant::now();
        for i in 0..ITERS_RING {
            s.seq = i;
            rb.slots[rb.tail] = s;
            rb.tail = (rb.tail + 1) & 31;
            rb.count += 1;
            let out = rb.slots[rb.head];
            rb.head = (rb.head + 1) & 31;
            rb.count -= 1;
            sum = sum.wrapping_add(out.seq);
        }
        report("ring32_push_pop", ITERS_RING, t0.elapsed().as_nanos(), (sum & 0xffff) as f64);
    }

    // 5. Full 1 kHz flight-control tick
    {
        let mut q = Quat { w: 1.0, x: 0.0, y: 0.0, z: 0.0 };
        let mut i_bias = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        let (mut i_r, mut i_p, mut i_y) = (0.0, 0.0, 0.0);
        let (mut prev_r, mut prev_p, mut prev_y) = (0.0, 0.0, 0.0);
        let (mut d_r, mut d_p, mut d_y) = (0.0, 0.0, 0.0);
        let mut init = false;
        let dt = 0.001_f64;
        let d_alpha = (2.0 * std::f64::consts::PI * 40.0 * dt) / (1.0 + 2.0 * std::f64::consts::PI * 40.0 * dt);
        let mut acc = 0.0;
        let t0 = Instant::now();
        for i in 0..ITERS_TICK {
            let gyro = Vec3 { x: 0.02 * (i as f64 * 0.001).sin(), y: -0.01, z: 0.005 };
            let accel = Vec3 { x: 0.15, y: -0.1, z: -GRAVITY };
            let gmag = v_norm(accel) / GRAVITY;
            let corr = if (0.65..=1.35).contains(&gmag) {
                let md = v_try_norm(v_scale(accel, -1.0)).unwrap();
                let ed = q_rot(q_conj(q), Vec3 { x: 0.0, y: 0.0, z: 1.0 }).unwrap();
                let e = v_cross(md, ed);
                i_bias.x = clamp_sym(i_bias.x + e.x * 0.05 * dt, 0.25);
                i_bias.y = clamp_sym(i_bias.y + e.y * 0.05 * dt, 0.25);
                i_bias.z = clamp_sym(i_bias.z + e.z * 0.05 * dt, 0.25);
                v_add(v_scale(e, 1.5), i_bias)
            } else {
                i_bias
            };
            let omega = v_add(gyro, corr);
            let wn = v_norm(omega);
            let dq = if wn > 1e-12 { q_from_axis_angle(omega, wn * dt).unwrap() } else { Quat { w: 1.0, x: 0.0, y: 0.0, z: 0.0 } };
            if let Some(nq) = q_try_norm(q_mul(q, dq)) { q = q_canon(nq); }

            let qe = q_canon(q_conj(q));
            let sp_r = clamp_sym(2.0 * qe.x * 5.5, 5.0);
            let sp_p = clamp_sym(2.0 * qe.y * 5.5, 5.0);
            let sp_y = clamp_sym(2.0 * qe.z * 3.0, 3.5);

            let (er, ep, ey) = (sp_r - gyro.x, sp_p - gyro.y, sp_y - gyro.z);
            let dr = if init { -(gyro.x - prev_r) / dt } else { 0.0 };
            let dp = if init { -(gyro.y - prev_p) / dt } else { 0.0 };
            let dy = if init { -(gyro.z - prev_y) / dt } else { 0.0 };
            d_r = if init { d_r + d_alpha * (dr - d_r) } else { dr };
            d_p = if init { d_p + d_alpha * (dp - d_p) } else { dp };
            d_y = if init { d_y + d_alpha * (dy - d_y) } else { dy };
            prev_r = gyro.x; prev_p = gyro.y; prev_y = gyro.z; init = true;
            i_r = clamp_sym(i_r + er * dt, 0.25 / 0.08);
            i_p = clamp_sym(i_p + ep * dt, 0.25 / 0.08);
            i_y = clamp_sym(i_y + ey * dt, 0.25 / 0.10);
            let wr = clamp_sym(0.22 * er + 0.08 * i_r + 0.006 * d_r, 0.70);
            let wp = clamp_sym(0.22 * ep + 0.08 * i_p + 0.006 * d_p, 0.70);
            let wy = clamp_sym(0.35 * ey + 0.10 * i_y, 0.50);

            let t = 0.4;
            let (m0, m1, m2, m3) = (t - wr + wp + wy, t + wr - wp + wy, t + wr + wp - wy, t - wr - wp - wy);
            let mn = m0.min(m1).min(m2.min(m3));
            let mx = m0.max(m1).max(m2.max(m3));
            let span = mx - mn;
            let sc = if span > 1.0 { 1.0 / span } else { 1.0 };
            acc += (t + (-wr + wp + wy) * sc).clamp(0.0, 1.0)
                 + (t + (wr - wp + wy) * sc).clamp(0.0, 1.0)
                 + (t + (wr + wp - wy) * sc).clamp(0.0, 1.0)
                 + (t + (-wr - wp - wy) * sc).clamp(0.0, 1.0);
        }
        report("full_1khz_tick", ITERS_TICK, t0.elapsed().as_nanos(), acc);
    }
}
