//! 无 libm 的确定性数值原语；host 与 G474 逐位一致。

pub const SQRT3: f32 = 1.732_050_8;
pub const INV_SQRT3: f32 = 0.577_350_26;

/// 归一化到 `[0, TAU)`；非有限或 `|x| > 1e4` 返回 0。
#[inline]
pub fn wrap_tau(x: f32) -> f32 {
    if !x.is_finite() || x.abs() > 1.0e4 {
        return 0.0;
    }
    let k = (x / core::f32::consts::TAU) as i32;
    let mut r = x - (k as f32) * core::f32::consts::TAU;
    if r >= core::f32::consts::TAU {
        r -= core::f32::consts::TAU;
    } else if r < 0.0 {
        r += core::f32::consts::TAU;
    }
    if r > 0.0 && r < core::f32::consts::TAU {
        r
    } else {
        0.0
    }
}

/// 机械角→电角度：`wrap_tau(enc_dir * p * (theta_mech - enc_mech_zero_rad))`。
///
/// `enc_dir` 由调用方保证为 `±1`；负方向经 `wrap_tau` 归一到 `[0, TAU)`。
#[inline]
pub fn electrical_angle(
    theta_mech_rad: f32,
    enc_mech_zero_rad: f32,
    enc_dir: i8,
    pole_pairs: u32,
) -> f32 {
    let dir = if enc_dir < 0 { -1.0_f32 } else { 1.0_f32 };
    wrap_tau((theta_mech_rad - enc_mech_zero_rad) * dir * pole_pairs as f32)
}

/// 机械角速度→电角速度，与 [`electrical_angle`] 的方向约定一致。
#[inline]
pub fn electrical_omega(omega_mech_rad_s: f32, enc_dir: i8, pole_pairs: u32) -> f32 {
    if !omega_mech_rad_s.is_finite() {
        return 0.0;
    }
    let dir = if enc_dir < 0 { -1.0_f32 } else { 1.0_f32 };
    omega_mech_rad_s * dir * pole_pairs as f32
}

/// 无 panic 的对称夹紧（`f32::clamp` 会生成 `do_panic`）。
#[inline]
pub(crate) fn clamp_symmetric(x: f32, limit: f32) -> f32 {
    if x > limit {
        limit
    } else if x < -limit {
        -limit
    } else {
        x
    }
}

/// 逆平方根牛顿迭代 3 次；`x ≤ 0` 或 `NaN` 返回 0，`+inf` 原样返回。
#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
#[inline]
pub fn sqrt_f32(x: f32) -> f32 {
    if x <= 0.0 || x.is_nan() {
        return 0.0;
    }
    if x == f32::INFINITY {
        return x;
    }
    let half_x = 0.5 * x;
    let mut inv_sqrt = f32::from_bits(0x5f37_5a86 - (x.to_bits() >> 1));
    inv_sqrt *= 1.5 - half_x * inv_sqrt * inv_sqrt;
    inv_sqrt *= 1.5 - half_x * inv_sqrt * inv_sqrt;
    inv_sqrt *= 1.5 - half_x * inv_sqrt * inv_sqrt;
    x * inv_sqrt
}

#[cfg(test)]
mod tests {
    use super::{electrical_angle, electrical_omega, sqrt_f32, wrap_tau};
    #[test]
    fn wrap_tau_boundaries_negative_and_nonfinite() {
        let tau = core::f32::consts::TAU;
        assert_eq!(wrap_tau(0.0).to_bits(), 0);
        assert_eq!(wrap_tau(-0.0).to_bits(), 0);
        assert_eq!(wrap_tau(tau).to_bits(), 0);
        assert_eq!(wrap_tau(-tau).to_bits(), 0);
        assert!((wrap_tau(-1.0e-6) - (tau - 1.0e-6)).abs() <= 1.0e-9);
        assert!((wrap_tau(-tau / 2.0) - tau / 2.0).abs() <= 1.0e-9);
        let wrapped = wrap_tau(88.0);
        assert!((0.0..tau).contains(&wrapped));
        assert!(wrap_tau(f32::NAN) == 0.0);
        assert!(wrap_tau(f32::INFINITY) == 0.0);
        assert!(wrap_tau(f32::NEG_INFINITY) == 0.0);
        assert!(wrap_tau(1.0e5) == 0.0);
        assert!((wrap_tau(2.0 * tau + 0.25) - 0.25).abs() <= 1.0e-6);
        assert!((wrap_tau(-2.0 * tau - 0.25) - (tau - 0.25)).abs() <= 1.0e-6);
    }
    #[test]
    fn electrical_angle_uses_zero_and_direction() {
        let tau = core::f32::consts::TAU;
        let p = 14_u32;
        for zero in [0.0, 1.0e-7, tau - 1.0e-7, tau / 2.0, 0.37] {
            for dir in [-1_i8, 1_i8] {
                assert!(electrical_angle(zero, zero, dir, p).abs() <= 1.0e-6);
                let delta = 0.012_345_f32;
                let pos = electrical_angle(zero + delta, zero, dir, p);
                let neg = if dir > 0 {
                    wrap_tau(delta * p as f32)
                } else {
                    wrap_tau(-(delta * p as f32))
                };
                assert!((pos - neg).abs() <= 1.0e-5, "zero={zero} dir={dir}");
            }
        }
        assert_eq!(electrical_angle(0.5, 0.0, 1, p), wrap_tau(0.5 * p as f32));
        assert_eq!(electrical_angle(0.5, 0.0, -1, p), wrap_tau(-0.5 * p as f32));
    }
    #[test]
    fn electrical_angle_wrap_continuity_no_spike() {
        let tau = core::f32::consts::TAU;
        let step = 1.0e-5_f32;
        for zero in [0.0, 1.0e-7, tau - 1.0e-7, tau / 2.0, 0.37] {
            for dir in [-1_i8, 1_i8] {
                for sign in [1.0_f32, -1.0] {
                    let mut prev: Option<f32> = None;
                    for i in -10..=10 {
                        let theta = wrap_tau(zero + sign * i as f32 * step);
                        let cur = electrical_angle(theta, zero, dir, 14);
                        assert!((0.0..tau).contains(&cur));
                        if let Some(prev) = prev {
                            let mut diff = cur - prev;
                            if diff > core::f32::consts::PI {
                                diff -= tau;
                            } else if diff < -core::f32::consts::PI {
                                diff += tau;
                            }
                            assert!(
                                diff.abs() <= 14.0 * step * 1.01 + 2.0e-5,
                                "zero={zero} dir={dir} sign={sign} i={i} diff={diff}"
                            );
                        }
                        prev = Some(cur);
                    }
                }
            }
        }
    }
    #[test]
    fn electrical_omega_flips_with_dir() {
        assert_eq!(electrical_omega(2.0, 1, 14), 28.0);
        assert_eq!(electrical_omega(2.0, -1, 14), -28.0);
        assert_eq!(electrical_omega(0.0, -1, 14), 0.0);
        assert_eq!(electrical_omega(f32::NAN, 1, 14), 0.0);
    }
    #[test]
    fn sqrt_matches_std_over_the_control_range() {
        let mut x = 1e-6f32;
        while x < 1e3 {
            let expected = x.sqrt();
            let actual = sqrt_f32(x);
            let relative = (actual - expected).abs() / expected;
            assert!(relative < 1e-5, "x={x} actual={actual} expected={expected}");
            x *= 1.7;
        }
    }
    #[test]
    fn sqrt_handles_zero_and_non_finite_inputs() {
        assert_eq!(sqrt_f32(0.0), 0.0);
        assert_eq!(sqrt_f32(-1.0), 0.0);
        assert_eq!(sqrt_f32(f32::NAN), 0.0);
        assert_eq!(sqrt_f32(f32::INFINITY), f32::INFINITY);
    }
}
