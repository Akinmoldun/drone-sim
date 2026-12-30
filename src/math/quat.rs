use crate::math::Vec3;
use nalgebra::UnitQuaternion;

pub type Quat = UnitQuaternion<f64>;

pub fn quat_from_axis_angle(axis: Vec3, angle: f64) -> Quat {
    let a = axis.normalize();
    Quat::from_axis_angle(&nalgebra::Unit::new_normalize(nalgebra::Vector3::new(a.x, a.y, a.z)), angle)
}

pub fn rotate(q: Quat, v: Vec3) -> Vec3 {
    let r = q * nalgebra::Vector3::new(v.x, v.y, v.z);
    Vec3::new(r.x, r.y, r.z)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normalize_unit() {
        let v = Vec3::new(1.0, 2.0, 3.0);
        let q = quat_from_axis_angle(v, 1.0);
        assert!((q.norm() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn multiply_not_commutative() {
        let a = quat_from_axis_angle(Vec3::new(1.0, 0.0, 0.0), 0.5);
        let b = quat_from_axis_angle(Vec3::new(0.0, 1.0, 0.0), 0.3);
        let ab = a * b;
        let ba = b * a;
        assert!((ab.coords - ba.coords).norm() > 1e-9);
    }

    #[test]
    fn rotate_x_by_90_around_z() {
        let q = quat_from_axis_angle(Vec3::new(0.0, 0.0, 1.0), std::f64::consts::FRAC_PI_2);
        let v = Vec3::new(1.0, 0.0, 0.0);
        let r = rotate(q, v);
        assert!((r.x).abs() < 1e-9);
        assert!((r.y - 1.0).abs() < 1e-9);
    }
}
