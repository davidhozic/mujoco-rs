//! Module containing safe wrappers around derivative functions.
use crate::wrappers::mj_primitive::*;
use crate::mujoco_c;
use std::ptr;

/// Derivatives of [`mju_sub_quat`](super::utility::mju_sub_quat).
/// Nullable: Da, Db.
/// Db = -Da^T
pub fn mjd_sub_quat(qa: &[MjtNum; 4], qb: &[MjtNum; 4], da: Option<&mut [MjtNum; 9]>, db: Option<&mut [MjtNum; 9]>)  {
    // SAFETY: all arguments are valid references; nullable parameters use null when None.
    unsafe { mujoco_c::mjd_subQuat(
        qa, qb,
        da.map_or(ptr::null_mut(), |d| d),
        db.map_or(ptr::null_mut(), |d| d)
    ) }
}

/// Derivatives of [`mju_quat_integrate`](super::utility::mju_quat_integrate).
/// Nullable: Dquat, Dvel, Dscale.
///
/// `dvel` is the derivative with respect to `scale * vel`. Multiply it by `scale` to obtain the
/// derivative with respect to `vel`.
pub fn mjd_quat_integrate(vel: &[MjtNum; 3], scale: MjtNum, dquat: Option<&mut [MjtNum; 9]>, dvel: Option<&mut [MjtNum; 9]>, dscale: Option<&mut [MjtNum; 3]>)  {
    // SAFETY: all arguments are valid references; nullable parameters use null when None.
    unsafe { mujoco_c::mjd_quatIntegrate(
        vel, scale,
        dquat.map_or(ptr::null_mut(), |d| d),
        dvel.map_or(ptr::null_mut(), |d| d),
        dscale.map_or(ptr::null_mut(), |d| d)
    ) }
}



#[cfg(test)]
mod tests {
    use crate::util::testing::assert_slice_relative_eq;
    use crate::assert_relative_eq;
    use super::*;

    #[test]
    fn test_sub_quat() {
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let qa: [MjtNum; 4] = [half, 0.0, 0.0, half];
        let qb: [MjtNum; 4] = [1.0, 0.0, 0.0, 0.0];

        let mut da = [0.0; 9];
        let mut db = [0.0; 9];
        mjd_sub_quat(&qa, &qb, Some(&mut da), Some(&mut db));

        let q = std::f64::consts::FRAC_PI_4;
        let expected_da = [q, -q, 0.0, q, q, 0.0, 0.0, 0.0, 1.0];
        let expected_db = [-q, -q, 0.0, q, -q, 0.0, 0.0, 0.0, -1.0];
        assert_slice_relative_eq(&da, &expected_da, 1e-9);
        assert_slice_relative_eq(&db, &expected_db, 1e-9);
    }

    #[test]
    fn test_quat_integrate() {
        let vel: [MjtNum; 3] = [0.1, -0.2, 0.3];
        let scale: MjtNum = 0.5;

        // Case 1: No derivatives
        mjd_quat_integrate(&vel, scale, None, None, None);

        // Case 2: With all derivatives
        let mut dquat = [0.0; 9];
        let mut dvel = [0.0; 9];
        let mut dscale = [0.0; 3];
        mjd_quat_integrate(&vel, scale, Some(&mut dquat), Some(&mut dvel), Some(&mut dscale));

        // Sanity: Dquat should be close to identity when vel ~= 0
        let vel_zero = [0.0, 0.0, 0.0];
        let mut dquat_zero = [0.0; 9];
        mjd_quat_integrate(&vel_zero, 0.0, Some(&mut dquat_zero), None, None);

        for i in 0..3 {
            for j in 0..3 {
                let expected = if i == j { 1.0 } else { 0.0 };
                assert_relative_eq!(dquat_zero[3 * i + j], expected, epsilon = 1e-9);
            }
        }

        // Sanity: dscale should scale with vel (not all zeros)
        assert!(dscale.iter().any(|&x| x.abs() > 1e-12));
    }
}
