use crate::math::Vec3;
use nalgebra::{Unit, UnitQuaternion};

pub type Quat = UnitQuaternion<f64>;

pub fn quat_identity() -> Quat {
    Quat::identity()
}

pub fn quat_from_axis_angle(axis: Vec3, angle: f64) -> Quat {
    Quat::from_axis_angle(&Unit::new_normalize(axis), angle)
}

pub fn rotate(q: &Quat, v: &Vec3) -> Vec3 {
    q.transform_vector(v)
}

pub fn quat_mul(a: &Quat, b: &Quat) -> Quat {
    a * b
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::vec3::vec3;
    use std::f64::consts::PI;

    #[test]
    fn rotate_x_by_90_around_z() {
        let q = quat_from_axis_angle(vec3(0.0, 0.0, 1.0), PI / 2.0);
        let v = vec3(1.0, 0.0, 0.0);
        let r = rotate(&q, &v);
        assert!((r - vec3(0.0, 1.0, 0.0)).norm() < 1e-9);
    }

    #[test]
    fn multiply_not_commutative() {
        let qx = quat_from_axis_angle(vec3(1.0, 0.0, 0.0), 0.5);
        let qy = quat_from_axis_angle(vec3(0.0, 1.0, 0.0), 0.3);
        let a = quat_mul(&qx, &qy);
        let b = quat_mul(&qy, &qx);
        // compare as quaternions (rotation); they should differ
        let diff = (a.quaternion().coords - b.quaternion().coords).norm();
        assert!(diff > 1e-9);
    }

    #[test]
    fn normalize_unit() {
        let q = quat_from_axis_angle(vec3(1.0, 2.0, 3.0), 1.0);
        assert!((q.norm() - 1.0).abs() < 1e-12);
    }
}
