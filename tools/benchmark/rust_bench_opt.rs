// Optimized host microbenchmark (Rust / rustc -C opt-level=3 -C target-cpu=x86-64-v3) mirroring blood_bench_opt.
use std::hint::black_box;
use std::time::Instant;

const GRAVITY: f64 = 9.806_65;
const GRAVITY_F32: f32 = 9.806_65;

#[derive(Clone, Copy)] struct Vec3 { x: f64, y: f64, z: f64 }
#[derive(Clone, Copy)] struct Quat { w: f64, x: f64, y: f64, z: f64 }
#[derive(Clone, Copy)] struct Mat3 { m: [f64; 9] }
#[derive(Clone, Copy)] struct Quatf { w: f32, x: f32, y: f32, z: f32 }

#[allow(dead_code)]
#[derive(Clone, Copy, Default)]
struct ImuSample { seq: u64, ts: u64, validity: i32, gyro: [f64; 3], accel: [f64; 3], temp_c: f64 }
struct Ring32 { slots: [ImuSample; 32], head: usize, tail: usize }

#[inline] fn fmax_pos(a: f64, b: f64) -> f64 { if a > b { a } else { b } }
#[inline] fn fmin2(a: f64, b: f64) -> f64 { if a < b { a } else { b } }
#[inline] fn clamp_sym(x: f64, lim: f64) -> f64 { if x < -lim { -lim } else if x > lim { lim } else { x } }
#[inline] fn clamp_unit(x: f64) -> f64 { if x < 0.0 { 0.0 } else if x > 1.0 { 1.0 } else { x } }
#[inline] fn fmax2f(a: f32, b: f32) -> f32 { if a > b { a } else { b } }
#[inline] fn fmin2f(a: f32, b: f32) -> f32 { if a < b { a } else { b } }
#[inline] fn clamp_sym_f(x: f32, lim: f32) -> f32 { if x < -lim { -lim } else if x > lim { lim } else { x } }
#[inline] fn clamp_unit_f(x: f32) -> f32 { if x < 0.0 { 0.0 } else if x > 1.0 { 1.0 } else { x } }

#[inline] fn v_cross(a: Vec3, b: Vec3) -> Vec3 {
    Vec3 { x: a.y * b.z - a.z * b.y, y: a.z * b.x - a.x * b.z, z: a.x * b.y - a.y * b.x }
}
#[inline] fn v_try_norm_fast(v: Vec3) -> Option<Vec3> {
    let n2 = v.x * v.x + v.y * v.y + v.z * v.z;
    if n2 > 1e-200 && n2 < 1e200 {
        let inv = 1.0 / n2.sqrt();
        return Some(Vec3 { x: v.x * inv, y: v.y * inv, z: v.z * inv });
    }
    if !v.x.is_finite() || !v.y.is_finite() || !v.z.is_finite() { return None; }
    let m = fmax_pos(v.x.abs(), fmax_pos(v.y.abs(), v.z.abs()));
    if m == 0.0 { return None; }
    let (x, y, z) = (v.x / m, v.y / m, v.z / m);
    let d = (x * x + y * y + z * z).sqrt();
    if !d.is_finite() || d == 0.0 { return None; }
    let inv = 1.0 / d;
    Some(Vec3 { x: x * inv, y: y * inv, z: z * inv })
}
#[inline] fn q_try_norm_fast(q: Quat) -> Option<Quat> {
    let n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if n2 > 1e-200 && n2 < 1e200 {
        let inv = 1.0 / n2.sqrt();
        return Some(Quat { w: q.w * inv, x: q.x * inv, y: q.y * inv, z: q.z * inv });
    }
    if !q.w.is_finite() || !q.x.is_finite() || !q.y.is_finite() || !q.z.is_finite() { return None; }
    let m = fmax_pos(fmax_pos(q.w.abs(), q.x.abs()), fmax_pos(q.y.abs(), q.z.abs()));
    if m == 0.0 { return None; }
    let (sw, sx, sy, sz) = (q.w / m, q.x / m, q.y / m, q.z / m);
    let d = (sw * sw + sx * sx + sy * sy + sz * sz).sqrt();
    if !d.is_finite() || d == 0.0 { return None; }
    let inv = 1.0 / d;
    Some(Quat { w: sw * inv, x: sx * inv, y: sy * inv, z: sz * inv })
}
#[inline] fn q_mul(a: Quat, b: Quat) -> Quat {
    Quat {
        w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    }
}
#[inline] fn q_rot_unit(u: Quat, v: Vec3) -> Vec3 {
    let tx = 2.0 * (u.y * v.z - u.z * v.y);
    let ty = 2.0 * (u.z * v.x - u.x * v.z);
    let tz = 2.0 * (u.x * v.y - u.y * v.x);
    Vec3 {
        x: v.x + u.w * tx + (u.y * tz - u.z * ty),
        y: v.y + u.w * ty + (u.z * tx - u.x * tz),
        z: v.z + u.w * tz + (u.x * ty - u.y * tx),
    }
}
#[inline] fn q_inv_rot_unit_z(u: Quat) -> Vec3 {
    Vec3 {
        x: 2.0 * (u.x * u.z - u.w * u.y),
        y: 2.0 * (u.y * u.z + u.w * u.x),
        z: 1.0 - 2.0 * (u.x * u.x + u.y * u.y),
    }
}
#[inline] fn q_from_small_omega_dt(wx: f64, wy: f64, wz: f64, dt: f64) -> Quat {
    let (ax, ay, az) = (wx * dt * 0.5, wy * dt * 0.5, wz * dt * 0.5);
    let a2 = ax * ax + ay * ay + az * az;
    if a2 < 1e-4 {
        let (s, c) = (1.0 - a2 * (1.0 / 6.0), 1.0 - a2 * 0.5);
        Quat { w: c, x: ax * s, y: ay * s, z: az * s }
    } else {
        let a = a2.sqrt();
        let (s, c) = (a.sin() / a, a.cos());
        Quat { w: c, x: ax * s, y: ay * s, z: az * s }
    }
}
#[inline] fn m_from_q(u: Quat) -> Mat3 {
    let (xx, yy, zz) = (u.x * u.x, u.y * u.y, u.z * u.z);
    let (xy, xz, yz) = (u.x * u.y, u.x * u.z, u.y * u.z);
    let (wx, wy, wz) = (u.w * u.x, u.w * u.y, u.w * u.z);
    Mat3 { m: [
        1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy),
        2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx),
        2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy),
    ] }
}
#[inline] fn m_mul(a: Mat3, b: Mat3) -> Mat3 {
    let mut r = [0.0; 9];
    for i in 0..3 {
        for j in 0..3 {
            r[i * 3 + j] = a.m[i * 3] * b.m[j] + a.m[i * 3 + 1] * b.m[3 + j] + a.m[i * 3 + 2] * b.m[6 + j];
        }
    }
    Mat3 { m: r }
}
#[inline] fn q_try_norm_f32(q: Quatf) -> Option<Quatf> {
    let n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if n2 > 1e-30 && n2 < 1e30 {
        let inv = 1.0 / n2.sqrt();
        return Some(Quatf { w: q.w * inv, x: q.x * inv, y: q.y * inv, z: q.z * inv });
    }
    None
}
#[inline] fn q_mul_f32(a: Quatf, b: Quatf) -> Quatf {
    Quatf {
        w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    }
}

fn emit_row(name: &str, iters: u64, mut s: [f64; 5], chk: f64) {
    s.sort_by(|a, b| a.partial_cmp(b).unwrap());
    println!("RustOpt,{name},{iters},{:.2},{:.2},{:.2},{chk:.6}", s[2], s[0], s[4]);
    black_box(chk);
}

fn main() {
    let (it_m, it_t) = (5_000_000u64, 2_000_000u64);
    let (mut s1, mut s2, mut s3, mut s4, mut s5, mut s6) = ([0.0; 5], [0.0; 5], [0.0; 5], [0.0; 5], [0.0; 5], [0.0; 5]);
    let (mut c1, mut c2, mut c3, mut c4, mut c5, mut c6) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

    for k in 0..5 {
        // 1. vec3
        let mut a = Vec3 { x: 1.2, y: -3.4, z: 5.6 };
        let b = Vec3 { x: -0.7, y: 2.1, z: 4.3 };
        let mut acc = 0.0;
        let t0 = Instant::now();
        for _ in 0..it_m {
            if let Some(u) = v_try_norm_fast(v_cross(a, b)) { acc += u.x; }
            a.x += 1e-9;
        }
        s1[k] = t0.elapsed().as_nanos() as f64 / it_m as f64; c1 = black_box(acc);

        // 2. quat
        let mut q = Quat { w: 0.923_879_532_5, x: 0.2, y: -0.15, z: 0.289_9 };
        let dq = Quat { w: 0.999_998, x: 0.001, y: -0.001, z: 0.001 };
        let v = Vec3 { x: 1.0, y: -2.0, z: 3.0 };
        let mut acc = 0.0;
        let t0 = Instant::now();
        for _ in 0..it_m {
            if let Some(qn) = q_try_norm_fast(q_mul(q, dq)) { q = qn; acc += q_rot_unit(q, v).z; }
        }
        s2[k] = t0.elapsed().as_nanos() as f64 / it_m as f64; c2 = black_box(acc);

        // 3. mat3
        let qm = q_try_norm_fast(Quat { w: 0.923_879_532_5, x: 0.2, y: -0.15, z: 0.289_9 }).unwrap();
        let mut am = m_from_q(qm);
        let bm = m_from_q(Quat { w: 0.999_998, x: 0.001, y: -0.001, z: 0.001 });
        let t0 = Instant::now();
        for _ in 0..it_m { am = m_mul(am, bm); }
        s3[k] = t0.elapsed().as_nanos() as f64 / it_m as f64; c3 = black_box(am.m[0] + am.m[4] + am.m[8]);

        // 4. ring32
        let mut rb = Ring32 { slots: [ImuSample::default(); 32], head: 0, tail: 0 };
        let mut sm = ImuSample { seq: 1, ts: 1000, validity: 1, gyro: [0.1, 0.2, 0.3], accel: [0.0, 0.0, -GRAVITY], temp_c: 25.0 };
        let mut sum: u64 = 0;
        let t0 = Instant::now();
        for i in 0..it_m {
            sm.seq = black_box(i);
            rb.slots[rb.tail & 31] = sm;
            rb.tail = rb.tail.wrapping_add(1);
            let out = rb.slots[rb.head & 31];
            rb.head = rb.head.wrapping_add(1);
            sum = sum.wrapping_add(black_box(out.seq));
        }
        s4[k] = t0.elapsed().as_nanos() as f64 / it_m as f64; c4 = black_box((sum & 0xffff) as f64);

        // 5. full tick f64 (pre-sampled 64-entry IMU LUT; no synthetic sin() in loop)
        let mut gx_lut = [0.0f64; 64];
        for k in 0..64 { gx_lut[k] = 0.02 * (k as f64 * 0.098_174_770_424_681_03).sin(); }
        let mut fq = Quat { w: 1.0, x: 0.0, y: 0.0, z: 0.0 };
        let (mut ibx, mut iby, mut ibz) = (0.0, 0.0, 0.0);
        let (mut ir, mut ip, mut iy) = (0.0, 0.0, 0.0);
        let (mut pr, mut pp, mut py) = (0.0, 0.0, 0.0);
        let (mut drs, mut dps, mut dys) = (0.0, 0.0, 0.0);
        let mut init = false;
        let (dt, inv_dt) = (0.001_f64, 1000.0_f64);
        let d_alpha = (2.0 * std::f64::consts::PI * 40.0 * dt) / (1.0 + 2.0 * std::f64::consts::PI * 40.0 * dt);
        let (glo2, ghi2) = ((0.65 * GRAVITY).powi(2), (1.35 * GRAVITY).powi(2));
        let mut acc = 0.0;
        let t0 = Instant::now();
        for i in 0..it_t {
            let (gx, gy, gz) = (gx_lut[(i & 63) as usize], -0.01, 0.005);
            let (ax, ay, az) = (0.15, -0.1, -GRAVITY);
            let an2 = ax * ax + ay * ay + az * az;
            let (mut cx, mut cy, mut cz) = (ibx, iby, ibz);
            if an2 >= glo2 && an2 <= ghi2 {
                let inv_a = 1.0 / an2.sqrt();
                let (mdx, mdy, mdz) = (-ax * inv_a, -ay * inv_a, -az * inv_a);
                let ed = q_inv_rot_unit_z(fq);
                let (ex, ey, ez) = (mdy * ed.z - mdz * ed.y, mdz * ed.x - mdx * ed.z, mdx * ed.y - mdy * ed.x);
                ibx = clamp_sym(ibx + ex * 0.000_05, 0.25);
                iby = clamp_sym(iby + ey * 0.000_05, 0.25);
                ibz = clamp_sym(ibz + ez * 0.000_05, 0.25);
                cx = ex * 1.5 + ibx; cy = ey * 1.5 + iby; cz = ez * 1.5 + ibz;
            }
            let dq = q_from_small_omega_dt(gx + cx, gy + cy, gz + cz, dt);
            if let Some(nq) = q_try_norm_fast(q_mul(fq, dq)) {
                fq = if nq.w < 0.0 { Quat { w: -nq.w, x: -nq.x, y: -nq.y, z: -nq.z } } else { nq };
            }
            let (spr, spp, spy) = (clamp_sym(-11.0 * fq.x, 5.0), clamp_sym(-11.0 * fq.y, 5.0), clamp_sym(-6.0 * fq.z, 3.5));
            let (er, ep, ey) = (spr - gx, spp - gy, spy - gz);
            let (dr, dp, dy) = if init { (-(gx - pr) * inv_dt, -(gy - pp) * inv_dt, -(gz - py) * inv_dt) } else { (0.0, 0.0, 0.0) };
            drs = if init { drs + d_alpha * (dr - drs) } else { dr };
            dps = if init { dps + d_alpha * (dp - dps) } else { dp };
            dys = if init { dys + d_alpha * (dy - dys) } else { dy };
            pr = gx; pp = gy; py = gz; init = true;
            ir = clamp_sym(ir + er * dt, 3.125); ip = clamp_sym(ip + ep * dt, 3.125); iy = clamp_sym(iy + ey * dt, 2.5);
            let wr = clamp_sym(0.22 * er + 0.08 * ir + 0.006 * drs, 0.70);
            let wp = clamp_sym(0.22 * ep + 0.08 * ip + 0.006 * dps, 0.70);
            let wy = clamp_sym(0.35 * ey + 0.10 * iy, 0.50);
            let (t, o0, o1, o2, o3) = (0.4, -wr + wp + wy, wr - wp + wy, wr + wp - wy, -wr - wp - wy);
            let mn = fmin2(fmin2(o0, o1), fmin2(o2, o3));
            let mx = fmax_pos(fmax_pos(o0, o1), fmax_pos(o2, o3));
            let span = mx - mn;
            let sc = if span > 1.0 { 1.0 / span } else { 1.0 };
            acc += clamp_unit(t + o0 * sc) + clamp_unit(t + o1 * sc) + clamp_unit(t + o2 * sc) + clamp_unit(t + o3 * sc);
        }
        s5[k] = t0.elapsed().as_nanos() as f64 / it_t as f64; c5 = black_box(acc);

        // 6. full tick f32 (pre-sampled 64-entry IMU LUT)
        let mut gx_lut_f32 = [0.0f32; 64];
        for k in 0..64 { gx_lut_f32[k] = (0.02 * (k as f64 * 0.098_174_770_424_681_03).sin()) as f32; }
        let mut fq = Quatf { w: 1.0, x: 0.0, y: 0.0, z: 0.0 };
        let (mut ibx, mut iby, mut ibz) = (0.0f32, 0.0f32, 0.0f32);
        let (mut ir, mut ip, mut iy) = (0.0f32, 0.0f32, 0.0f32);
        let (mut pr, mut pp, mut py) = (0.0f32, 0.0f32, 0.0f32);
        let (mut drs, mut dps, mut dys) = (0.0f32, 0.0f32, 0.0f32);
        let mut init = false;
        let (dt, inv_dt, d_alpha) = (0.001f32, 1000.0f32, 0.200_843_76f32);
        let (glo2, ghi2) = ((0.65f32 * GRAVITY_F32).powi(2), (1.35f32 * GRAVITY_F32).powi(2));
        let mut acc = 0.0f32;
        let t0 = Instant::now();
        for i in 0..it_t {
            let (gx, gy, gz) = (gx_lut_f32[(i & 63) as usize], -0.01f32, 0.005f32);
            let (ax, ay, az) = (0.15f32, -0.1f32, -GRAVITY_F32);
            let an2 = ax * ax + ay * ay + az * az;
            let (mut cx, mut cy, mut cz) = (ibx, iby, ibz);
            if an2 >= glo2 && an2 <= ghi2 {
                let inv_a = 1.0f32 / an2.sqrt();
                let (mdx, mdy, mdz) = (-ax * inv_a, -ay * inv_a, -az * inv_a);
                let (edx, edy, edz) = (2.0f32 * (fq.x * fq.z - fq.w * fq.y), 2.0f32 * (fq.y * fq.z + fq.w * fq.x), 1.0f32 - 2.0f32 * (fq.x * fq.x + fq.y * fq.y));
                let (ex, ey, ez) = (mdy * edz - mdz * edy, mdz * edx - mdx * edz, mdx * edy - mdy * edx);
                ibx = clamp_sym_f(ibx + ex * 0.000_05f32, 0.25f32);
                iby = clamp_sym_f(iby + ey * 0.000_05f32, 0.25f32);
                ibz = clamp_sym_f(ibz + ez * 0.000_05f32, 0.25f32);
                cx = ex * 1.5f32 + ibx; cy = ey * 1.5f32 + iby; cz = ez * 1.5f32 + ibz;
            }
            let (hx, hy, hz) = ((gx + cx) * (dt * 0.5f32), (gy + cy) * (dt * 0.5f32), (gz + cz) * (dt * 0.5f32));
            let a2 = hx * hx + hy * hy + hz * hz;
            let dq = if a2 < 1e-4f32 {
                let (s, c) = (1.0f32 - a2 * 0.166_666_67f32, 1.0f32 - a2 * 0.5f32);
                Quatf { w: c, x: hx * s, y: hy * s, z: hz * s }
            } else {
                let ang = a2.sqrt();
                let (s, c) = (ang.sin() / ang, ang.cos());
                Quatf { w: c, x: hx * s, y: hy * s, z: hz * s }
            };
            if let Some(nq) = q_try_norm_f32(q_mul_f32(fq, dq)) {
                fq = if nq.w < 0.0 { Quatf { w: -nq.w, x: -nq.x, y: -nq.y, z: -nq.z } } else { nq };
            }
            let (spr, spp, spy) = (clamp_sym_f(-11.0 * fq.x, 5.0), clamp_sym_f(-11.0 * fq.y, 5.0), clamp_sym_f(-6.0 * fq.z, 3.5));
            let (er, ep, ey) = (spr - gx, spp - gy, spy - gz);
            let (dr, dp, dy) = if init { (-(gx - pr) * inv_dt, -(gy - pp) * inv_dt, -(gz - py) * inv_dt) } else { (0.0, 0.0, 0.0) };
            drs = if init { drs + d_alpha * (dr - drs) } else { dr };
            dps = if init { dps + d_alpha * (dp - dps) } else { dp };
            dys = if init { dys + d_alpha * (dy - dys) } else { dy };
            pr = gx; pp = gy; py = gz; init = true;
            ir = clamp_sym_f(ir + er * dt, 3.125); ip = clamp_sym_f(ip + ep * dt, 3.125); iy = clamp_sym_f(iy + ey * dt, 2.5);
            let wr = clamp_sym_f(0.22 * er + 0.08 * ir + 0.006 * drs, 0.70);
            let wp = clamp_sym_f(0.22 * ep + 0.08 * ip + 0.006 * dps, 0.70);
            let wy = clamp_sym_f(0.35 * ey + 0.10 * iy, 0.50);
            let (t, o0, o1, o2, o3) = (0.4f32, -wr + wp + wy, wr - wp + wy, wr + wp - wy, -wr - wp - wy);
            let mn = fmin2f(fmin2f(o0, o1), fmin2f(o2, o3));
            let mx = fmax2f(fmax2f(o0, o1), fmax2f(o2, o3));
            let span = mx - mn;
            let sc = if span > 1.0 { 1.0 / span } else { 1.0 };
            acc += clamp_unit_f(t + o0 * sc) + clamp_unit_f(t + o1 * sc) + clamp_unit_f(t + o2 * sc) + clamp_unit_f(t + o3 * sc);
        }
        s6[k] = t0.elapsed().as_nanos() as f64 / it_t as f64; c6 = black_box(acc) as f64;
    }

    emit_row("vec3_cross_norm", it_m, s1, c1);
    emit_row("quat_mul_rot_unit", it_m, s2, c2);
    emit_row("mat3_mul", it_m, s3, c3);
    emit_row("ring32_push_pop", it_m, s4, c4);
    emit_row("full_tick_f64", it_t, s5, c5);
    emit_row("full_tick_f32", it_t, s6, c6);
}
