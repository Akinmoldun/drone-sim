use nalgebra::Vector3;

/// 3D vector used across the simulator.
///
/// `Vec3` is an alias for `nalgebra::Vector3<f64>`, so all vector math
/// (addition, scaling, cross product, norms, rotations) comes from nalgebra.
/// This alias is the single place that fixes the scalar type.
pub type Vec3 = Vector3<f64>;

/// Build a `Vec3` from its three components.
pub fn vec3(x: f64, y: f64, z: f64) -> Vec3 {
    Vector3::new(x, y, z)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn add_vectors() {
        let a = vec3(1.0, 2.0, 3.0);
        let b = vec3(4.0, 5.0, 6.0);
        let c = a + b;
        assert_eq!(c, vec3(5.0, 7.0, 9.0));
    }

    #[test]
    fn normalize_length_one() {
        let v = vec3(3.0, 4.0, 0.0);
        let n = v.normalize();
        assert!((n.norm() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn cross_product() {
        let x = vec3(1.0, 0.0, 0.0);
        let y = vec3(0.0, 1.0, 0.0);
        let z = x.cross(&y);
        assert!((z - vec3(0.0, 0.0, 1.0)).norm() < 1e-12);
    }
}
