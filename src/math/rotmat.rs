//! 3x3 rotation matrix implementation matching the C++ RotMat struct.

use super::Vec3;
use std::fmt;
use std::ops::{Add, AddAssign, Sub, SubAssign, Mul, MulAssign, Div, DivAssign, Index, IndexMut};
use serde::{Deserialize, Serialize};
use nalgebra::UnitQuaternion;

/// 3x3 rotation matrix with column-major storage.
/// 
/// This struct matches the C++ RotMat implementation from RocketSim,
/// storing three Vec3 columns: forward, right, and up vectors.
#[repr(C, align(16))]
#[derive(Clone, Copy, Serialize, Deserialize)]
pub struct RotMat {
    /// Forward vector (first column)
    pub forward: Vec3,
    /// Right vector (second column)
    pub right: Vec3,
    /// Up vector (third column)
    pub up: Vec3,
}

impl RotMat {
    /// Creates a new RotMat from three column vectors
    #[inline]
    pub const fn new(forward: Vec3, right: Vec3, up: Vec3) -> Self {
        Self { forward, right, up }
    }
    
    /// Creates a zero matrix
    #[inline]
    pub const fn zero() -> Self {
        Self::new(Vec3::zero(), Vec3::zero(), Vec3::zero())
    }
    
    /// Creates an identity matrix
    #[inline]
    pub const fn identity() -> Self {
        Self::new(
            Vec3::new(1.0, 0.0, 0.0), // forward = X axis
            Vec3::new(0.0, 1.0, 0.0), // right = Y axis
            Vec3::new(0.0, 0.0, 1.0), // up = Z axis
        )
    }
    
    /// Creates a rotation matrix using look-at semantics
    /// 
    /// # Arguments
    /// * `forward_dir` - The forward direction (normalized)
    /// * `up_dir` - The up direction (does not need to be perpendicular to forward)
    pub fn look_at(forward_dir: Vec3, up_dir: Vec3) -> Self {
        let f = forward_dir.normalized();
        let tr = up_dir.cross(f);
        let u = f.cross(tr).normalized();
        let r = u.cross(f).normalized();
        
        Self::new(f, r, u)
    }
    
    /// Creates a rotation matrix from Euler angles (yaw, pitch, roll)
    pub fn from_euler(yaw: f32, pitch: f32, roll: f32) -> Self {
        let cy = yaw.cos();
        let sy = yaw.sin();
        let cp = (-pitch).cos(); // Note: pitch is negated to match C++ behavior
        let sp = (-pitch).sin();
        let cr = (-roll).cos();   // Note: roll is negated to match C++ behavior
        let sr = (-roll).sin();
        
        // YPR rotation order (matches Rocket League)
        Self::new(
            Vec3::new(cp * cy, cp * sy, -sp),
            Vec3::new(sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, sr * cp),
            Vec3::new(cr * sp * cy + sr * sy, cr * sp * sy - sr * cy, cr * cp),
        )
    }
    
    /// Extracts Euler angles from the rotation matrix
    pub fn to_euler(self) -> (f32, f32, f32) {
        // Extract yaw, pitch, roll from rotation matrix
        let sy = (self.forward.y).atan2(self.forward.x);
        let sp = (-self.forward.z).asin();
        let sr = (self.right.z).atan2(self.up.z);
        
        (sy, -sp, -sr) // Negate pitch and roll to match C++ behavior
    }

    /// Creates a rotation matrix from a quaternion
    pub fn from_quat(quat: UnitQuaternion<f32>) -> Self {
        let matrix = quat.to_rotation_matrix();
        let m = matrix.matrix();
        
        // Convert nalgebra matrix to our column vectors
        Self::new(
            Vec3::new(m[(0, 0)], m[(1, 0)], m[(2, 0)]), // forward
            Vec3::new(m[(0, 1)], m[(1, 1)], m[(2, 1)]), // right  
            Vec3::new(m[(0, 2)], m[(1, 2)], m[(2, 2)]), // up
        )
    }

    /// Converts this rotation matrix to a quaternion
    pub fn to_quat(self) -> UnitQuaternion<f32> {
        // Create a nalgebra matrix from our vectors
        let matrix = nalgebra::Matrix3::new(
            self.forward.x, self.right.x, self.up.x,
            self.forward.y, self.right.y, self.up.y,
            self.forward.z, self.right.z, self.up.z,
        );
        
        UnitQuaternion::from_matrix(&matrix)
    }
    
    /// Transforms a vector by this rotation matrix
    #[inline]
    pub fn transform_vector(self, vec: Vec3) -> Vec3 {
        Vec3::new(
            self.forward.x * vec.x + self.right.x * vec.y + self.up.x * vec.z,
            self.forward.y * vec.x + self.right.y * vec.y + self.up.y * vec.z,
            self.forward.z * vec.x + self.right.z * vec.y + self.up.z * vec.z,
        )
    }
    
    /// Computes the dot product with a vector (per-column dot products)
    #[inline]
    pub fn dot_vector(self, vec: Vec3) -> Vec3 {
        Vec3::new(
            vec.dot(self.forward),
            vec.dot(self.right),
            vec.dot(self.up),
        )
    }
    
    /// Matrix multiplication with another RotMat
    pub fn dot_matrix(self, other: Self) -> Self {
        // For column-major matrices: result[i] = self * other[i]
        Self::new(
            self.transform_vector(other.forward),
            self.transform_vector(other.right),
            self.transform_vector(other.up),
        )
    }
    
    /// Returns the transpose of the matrix
    #[inline]
    pub fn transpose(self) -> Self {
        Self::new(
            Vec3::new(self.forward.x, self.right.x, self.up.x),
            Vec3::new(self.forward.y, self.right.y, self.up.y),
            Vec3::new(self.forward.z, self.right.z, self.up.z),
        )
    }
    
    /// Returns the inverse of the rotation matrix (same as transpose for orthogonal matrices)
    #[inline]
    pub fn inverse(self) -> Self {
        self.transpose()
    }
    
    /// Computes the determinant of the matrix
    #[inline]
    pub fn determinant(self) -> f32 {
        self.forward.x * (self.right.y * self.up.z - self.right.z * self.up.y)
            - self.forward.y * (self.right.x * self.up.z - self.right.z * self.up.x)
            + self.forward.z * (self.right.x * self.up.y - self.right.y * self.up.x)
    }
    
    /// Orthonormalizes the matrix using Gram-Schmidt process
    pub fn orthonormalize(&mut self) {
        // Normalize forward vector
        self.forward = self.forward.normalized();
        
        // Make right orthogonal to forward and normalize
        self.right = (self.right - self.forward * self.right.dot(self.forward)).normalized();
        
        // Make up orthogonal to both forward and right
        self.up = self.forward.cross(self.right).normalized();
    }
    
    /// Returns an orthonormalized copy of the matrix
    #[inline]
    pub fn orthonormalized(mut self) -> Self {
        self.orthonormalize();
        self
    }
}

// Implement Default
impl Default for RotMat {
    #[inline]
    fn default() -> Self {
        Self::identity()
    }
}

// Implement Debug
impl fmt::Debug for RotMat {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RotMat")
            .field("forward", &self.forward)
            .field("right", &self.right)
            .field("up", &self.up)
            .finish()
    }
}

// Implement Display (matches C++ output format)
impl fmt::Display for RotMat {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(f, "(FRU)(")?;
        writeln!(f, "\t{},", self.forward)?;
        writeln!(f, "\t{},", self.right)?;
        writeln!(f, "\t{}", self.up)?;
        write!(f, ")")
    }
}

// Implement PartialEq
impl PartialEq for RotMat {
    #[inline]
    fn eq(&self, other: &Self) -> bool {
        self.forward == other.forward && self.right == other.right && self.up == other.up
    }
}

// Matrix indexing (column-major access)
impl Index<usize> for RotMat {
    type Output = Vec3;
    
    #[inline]
    fn index(&self, index: usize) -> &Self::Output {
        match index {
            0 => &self.forward,
            1 => &self.right,
            2 => &self.up,
            _ => panic!("RotMat column index out of bounds: {}", index),
        }
    }
}

impl IndexMut<usize> for RotMat {
    #[inline]
    fn index_mut(&mut self, index: usize) -> &mut Self::Output {
        match index {
            0 => &mut self.forward,
            1 => &mut self.right,
            2 => &mut self.up,
            _ => panic!("RotMat column index out of bounds: {}", index),
        }
    }
}

// Custom indexing for individual matrix elements [column][row]
impl RotMat {
    /// Gets a reference to the element at [column][row]
    #[inline]
    pub fn get(&self, col: usize, row: usize) -> &f32 {
        &self[col][row]
    }
    
    /// Gets a mutable reference to the element at [column][row]
    #[inline]
    pub fn get_mut(&mut self, col: usize, row: usize) -> &mut f32 {
        &mut self[col][row]
    }
    
    /// Sets the element at [column][row]
    #[inline]
    pub fn set(&mut self, col: usize, row: usize, value: f32) {
        self[col][row] = value;
    }
}

// Arithmetic operations with RotMat
impl Add for RotMat {
    type Output = Self;
    
    #[inline]
    fn add(self, other: Self) -> Self::Output {
        Self::new(
            self.forward + other.forward,
            self.right + other.right,
            self.up + other.up,
        )
    }
}

impl AddAssign for RotMat {
    #[inline]
    fn add_assign(&mut self, other: Self) {
        *self = *self + other;
    }
}

impl Sub for RotMat {
    type Output = Self;
    
    #[inline]
    fn sub(self, other: Self) -> Self::Output {
        Self::new(
            self.forward - other.forward,
            self.right - other.right,
            self.up - other.up,
        )
    }
}

impl SubAssign for RotMat {
    #[inline]
    fn sub_assign(&mut self, other: Self) {
        *self = *self - other;
    }
}

// Matrix multiplication (proper matrix multiplication, not element-wise)
impl Mul for RotMat {
    type Output = Self;
    
    #[inline]
    fn mul(self, other: Self) -> Self::Output {
        self.dot_matrix(other)
    }
}

impl MulAssign for RotMat {
    #[inline]
    fn mul_assign(&mut self, other: Self) {
        *self = *self * other;
    }
}

// Scalar operations
impl Mul<f32> for RotMat {
    type Output = Self;
    
    #[inline]
    fn mul(self, scalar: f32) -> Self::Output {
        Self::new(
            self.forward * scalar,
            self.right * scalar,
            self.up * scalar,
        )
    }
}

impl Mul<RotMat> for f32 {
    type Output = RotMat;
    
    #[inline]
    fn mul(self, mat: RotMat) -> Self::Output {
        mat * self
    }
}

impl MulAssign<f32> for RotMat {
    #[inline]
    fn mul_assign(&mut self, scalar: f32) {
        *self = *self * scalar;
    }
}

impl Div<f32> for RotMat {
    type Output = Self;
    
    #[inline]
    fn div(self, scalar: f32) -> Self::Output {
        Self::new(
            self.forward / scalar,
            self.right / scalar,
            self.up / scalar,
        )
    }
}

impl DivAssign<f32> for RotMat {
    #[inline]
    fn div_assign(&mut self, scalar: f32) {
        *self = *self / scalar;
    }
}

// Vector transformation operations
impl Mul<Vec3> for RotMat {
    type Output = Vec3;
    
    #[inline]
    fn mul(self, vec: Vec3) -> Self::Output {
        self.transform_vector(vec)
    }
}

/// Conversion traits for integration with other math libraries
impl RotMat {
    /// Converts from nalgebra::Matrix3
    #[inline]
    pub fn from_nalgebra(mat: nalgebra::Matrix3<f32>) -> Self {
        Self::new(
            Vec3::new(mat[(0, 0)], mat[(1, 0)], mat[(2, 0)]),
            Vec3::new(mat[(0, 1)], mat[(1, 1)], mat[(2, 1)]),
            Vec3::new(mat[(0, 2)], mat[(1, 2)], mat[(2, 2)]),
        )
    }
    
    /// Converts to nalgebra::Matrix3
    #[inline]
    pub fn to_nalgebra(self) -> nalgebra::Matrix3<f32> {
        nalgebra::Matrix3::new(
            self.forward.x, self.right.x, self.up.x,
            self.forward.y, self.right.y, self.up.y,
            self.forward.z, self.right.z, self.up.z,
        )
    }
    
    /// Converts from nalgebra::Rotation3
    #[inline]
    pub fn from_nalgebra_rotation(rot: nalgebra::Rotation3<f32>) -> Self {
        Self::from_nalgebra(rot.matrix().clone())
    }
    
    /// Converts to nalgebra::Rotation3
    #[inline]
    pub fn to_nalgebra_rotation(self) -> nalgebra::Rotation3<f32> {
        nalgebra::Rotation3::from_matrix_unchecked(self.to_nalgebra())
    }
    
    /// Converts from glam::Mat3
    #[inline]
    pub fn from_glam(mat: glam::Mat3) -> Self {
        Self::new(
            Vec3::from_glam(mat.x_axis),
            Vec3::from_glam(mat.y_axis),
            Vec3::from_glam(mat.z_axis),
        )
    }
    
    /// Converts to glam::Mat3
    #[inline]
    pub fn to_glam(self) -> glam::Mat3 {
        glam::Mat3::from_cols(
            self.forward.to_glam(),
            self.right.to_glam(),
            self.up.to_glam(),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::{assert_relative_eq, assert_abs_diff_eq};
    use std::f32::consts::{PI, FRAC_PI_2, FRAC_PI_4};
    
    #[test]
    fn test_rotmat_creation() {
        let forward = Vec3::new(1.0, 0.0, 0.0);
        let right = Vec3::new(0.0, 1.0, 0.0);
        let up = Vec3::new(0.0, 0.0, 1.0);
        
        let mat = RotMat::new(forward, right, up);
        assert_eq!(mat.forward, forward);
        assert_eq!(mat.right, right);
        assert_eq!(mat.up, up);
    }
    
    #[test]
    fn test_rotmat_identity() {
        let identity = RotMat::identity();
        assert_eq!(identity.forward, Vec3::new(1.0, 0.0, 0.0));
        assert_eq!(identity.right, Vec3::new(0.0, 1.0, 0.0));
        assert_eq!(identity.up, Vec3::new(0.0, 0.0, 1.0));
        
        // Identity matrix should not change vectors
        let test_vec = Vec3::new(1.0, 2.0, 3.0);
        assert_eq!(identity * test_vec, test_vec);
    }
    
    #[test]
    fn test_rotmat_transpose() {
        let mat = RotMat::new(
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(4.0, 5.0, 6.0),
            Vec3::new(7.0, 8.0, 9.0),
        );
        
        let transposed = mat.transpose();
        assert_eq!(transposed.forward, Vec3::new(1.0, 4.0, 7.0));
        assert_eq!(transposed.right, Vec3::new(2.0, 5.0, 8.0));
        assert_eq!(transposed.up, Vec3::new(3.0, 6.0, 9.0));
    }
    
    #[test]
    fn test_rotmat_determinant() {
        let identity = RotMat::identity();
        assert_relative_eq!(identity.determinant(), 1.0);
        
        // Test a known matrix
        let mat = RotMat::new(
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        );
        assert_relative_eq!(mat.determinant(), 1.0);
    }
    
    #[test]
    fn test_rotmat_euler_conversion() {
        // Test conversion to and from Euler angles
        let yaw = FRAC_PI_4;
        let pitch = FRAC_PI_4;
        let roll = FRAC_PI_4;
        
        let mat = RotMat::from_euler(yaw, pitch, roll);
        let (extracted_yaw, extracted_pitch, extracted_roll) = mat.to_euler();
        
        assert_relative_eq!(extracted_yaw, yaw, epsilon = 1e-6);
        assert_relative_eq!(extracted_pitch, pitch, epsilon = 1e-6);
        assert_relative_eq!(extracted_roll, roll, epsilon = 1e-6);
    }
    
    #[test]
    fn test_rotmat_look_at() {
        let forward = Vec3::new(1.0, 0.0, 0.0);
        let up = Vec3::new(0.0, 0.0, 1.0);
        
        let mat = RotMat::look_at(forward, up);
        
        // Forward should be normalized input forward
        assert_relative_eq!(mat.forward.length(), 1.0);
        assert_relative_eq!(mat.forward.x, 1.0, epsilon = 1e-6);
        
        // All vectors should be orthonormal
        assert_relative_eq!(mat.forward.dot(mat.right), 0.0, epsilon = 1e-6);
        assert_relative_eq!(mat.forward.dot(mat.up), 0.0, epsilon = 1e-6);
        assert_relative_eq!(mat.right.dot(mat.up), 0.0, epsilon = 1e-6);
        
        assert_relative_eq!(mat.forward.length(), 1.0, epsilon = 1e-6);
        assert_relative_eq!(mat.right.length(), 1.0, epsilon = 1e-6);
        assert_relative_eq!(mat.up.length(), 1.0, epsilon = 1e-6);
    }
    
    #[test]
    fn test_rotmat_vector_transform() {
        let mat = RotMat::identity();
        let vec = Vec3::new(1.0, 2.0, 3.0);
        
        // Identity transformation should not change the vector
        assert_eq!(mat.transform_vector(vec), vec);
        assert_eq!(mat * vec, vec);
        
        // Test 90-degree rotation around Z-axis
        let rotation_z = RotMat::new(
            Vec3::new(0.0, 1.0, 0.0),  // forward = Y
            Vec3::new(-1.0, 0.0, 0.0), // right = -X
            Vec3::new(0.0, 0.0, 1.0),  // up = Z
        );
        
        let rotated = rotation_z * Vec3::new(1.0, 0.0, 0.0);
        assert_relative_eq!(rotated.x, 0.0, epsilon = 1e-6);
        assert_relative_eq!(rotated.y, 1.0, epsilon = 1e-6);
        assert_relative_eq!(rotated.z, 0.0, epsilon = 1e-6);
    }
    
    #[test]
    fn test_rotmat_matrix_multiplication() {
        let mat1 = RotMat::identity();
        let mat2 = RotMat::identity();
        
        let result = mat1 * mat2;
        assert_eq!(result, RotMat::identity());
        
        // Test with actual rotation matrices
        let rot_x = RotMat::from_euler(0.0, FRAC_PI_2, 0.0);
        let rot_y = RotMat::from_euler(FRAC_PI_2, 0.0, 0.0);
        
        let combined = rot_x * rot_y;
        
        // Combined rotation should transform vectors correctly
        let test_vec = Vec3::new(1.0, 0.0, 0.0);
        let result1 = combined * test_vec;
        let result2 = rot_x * (rot_y * test_vec);
        
        assert_relative_eq!(result1.x, result2.x, epsilon = 1e-6);
        assert_relative_eq!(result1.y, result2.y, epsilon = 1e-6);
        assert_relative_eq!(result1.z, result2.z, epsilon = 1e-6);
    }
    
    #[test]
    fn test_rotmat_arithmetic() {
        let mat1 = RotMat::new(
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        );
        let mat2 = RotMat::new(
            Vec3::new(1.0, 1.0, 1.0),
            Vec3::new(1.0, 1.0, 1.0),
            Vec3::new(1.0, 1.0, 1.0),
        );
        
        let sum = mat1 + mat2;
        assert_eq!(sum.forward, Vec3::new(2.0, 1.0, 1.0));
        assert_eq!(sum.right, Vec3::new(1.0, 2.0, 1.0));
        assert_eq!(sum.up, Vec3::new(1.0, 1.0, 2.0));
        
        let diff = mat2 - mat1;
        assert_eq!(diff.forward, Vec3::new(0.0, 1.0, 1.0));
        assert_eq!(diff.right, Vec3::new(1.0, 0.0, 1.0));
        assert_eq!(diff.up, Vec3::new(1.0, 1.0, 0.0));
        
        let scaled = mat1 * 2.0;
        assert_eq!(scaled.forward, Vec3::new(2.0, 0.0, 0.0));
        assert_eq!(scaled.right, Vec3::new(0.0, 2.0, 0.0));
        assert_eq!(scaled.up, Vec3::new(0.0, 0.0, 2.0));
    }
    
    #[test]
    fn test_rotmat_indexing() {
        let mat = RotMat::new(
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(4.0, 5.0, 6.0),
            Vec3::new(7.0, 8.0, 9.0),
        );
        
        assert_eq!(mat[0], Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(mat[1], Vec3::new(4.0, 5.0, 6.0));
        assert_eq!(mat[2], Vec3::new(7.0, 8.0, 9.0));
        
        // Test element access
        assert_eq!(*mat.get(0, 0), 1.0);
        assert_eq!(*mat.get(1, 1), 5.0);
        assert_eq!(*mat.get(2, 2), 9.0);
    }
    
    #[test]
    fn test_rotmat_orthonormalize() {
        let mut mat = RotMat::new(
            Vec3::new(2.0, 0.0, 0.0),    // Not normalized
            Vec3::new(0.1, 1.0, 0.0),    // Not orthogonal
            Vec3::new(0.0, 0.1, 2.0),    // Not normalized
        );
        
        mat.orthonormalize();
        
        // Check that all vectors are normalized
        assert_relative_eq!(mat.forward.length(), 1.0, epsilon = 1e-6);
        assert_relative_eq!(mat.right.length(), 1.0, epsilon = 1e-6);
        assert_relative_eq!(mat.up.length(), 1.0, epsilon = 1e-6);
        
        // Check that vectors are orthogonal
        assert_relative_eq!(mat.forward.dot(mat.right), 0.0, epsilon = 1e-6);
        assert_relative_eq!(mat.forward.dot(mat.up), 0.0, epsilon = 1e-6);
        assert_relative_eq!(mat.right.dot(mat.up), 0.0, epsilon = 1e-6);
    }
    
    #[test]
    fn test_rotmat_conversions() {
        let mat = RotMat::identity();
        
        // Test nalgebra conversion
        let nalgebra_mat = mat.to_nalgebra();
        let back_from_nalgebra = RotMat::from_nalgebra(nalgebra_mat);
        assert_eq!(mat, back_from_nalgebra);
        
        // Test glam conversion
        let glam_mat = mat.to_glam();
        let back_from_glam = RotMat::from_glam(glam_mat);
        assert_eq!(mat, back_from_glam);
    }
}