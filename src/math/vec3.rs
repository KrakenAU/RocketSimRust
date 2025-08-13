//! SIMD-optimized 3D vector implementation matching the C++ Vec struct.

use std::fmt;
use std::ops::{Add, AddAssign, Sub, SubAssign, Mul, MulAssign, Div, DivAssign, Neg, Index, IndexMut};
use serde::{Deserialize, Serialize};

/// SIMD-optimized 3D vector with 16-byte alignment.
/// 
/// This struct matches the C++ Vec implementation from RocketSim,
/// including the 4th component (_w) for SIMD operations.
#[repr(C, align(16))]
#[derive(Clone, Copy, Serialize, Deserialize)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub _w: f32, // 4th component for SIMD operations, should always be 0
}

impl Vec3 {
    /// Zero vector constant
    pub const ZERO: Self = Self::new(0.0, 0.0, 0.0);
    /// Unit vector along the X axis
    pub const X: Self = Self::new(1.0, 0.0, 0.0);
    /// Unit vector along the Y axis  
    pub const Y: Self = Self::new(0.0, 1.0, 0.0);
    /// Unit vector along the Z axis (up)
    pub const Z: Self = Self::new(0.0, 0.0, 1.0);
    /// Alias for Z (up direction)
    pub const UP: Self = Self::Z;

    /// Creates a new Vec3 with the given x, y, z components
    #[inline]
    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z, _w: 0.0 }
    }
    
    /// Creates a Vec3 with all components set to zero
    #[inline]
    pub const fn zero() -> Self {
        Self::new(0.0, 0.0, 0.0)
    }
    
    /// Creates a Vec3 with all components set to one
    #[inline]
    pub const fn one() -> Self {
        Self::new(1.0, 1.0, 1.0)
    }
    
    /// Creates a unit vector along the X axis
    #[inline]
    pub const fn unit_x() -> Self {
        Self::new(1.0, 0.0, 0.0)
    }
    
    /// Creates a unit vector along the Y axis
    #[inline]
    pub const fn unit_y() -> Self {
        Self::new(0.0, 1.0, 0.0)
    }
    
    /// Creates a unit vector along the Z axis
    #[inline]
    pub const fn unit_z() -> Self {
        Self::new(0.0, 0.0, 1.0)
    }
    
    /// Checks if all components (including _w) are zero
    #[inline]
    pub fn is_zero(self) -> bool {
        self.x == 0.0 && self.y == 0.0 && self.z == 0.0 && self._w == 0.0
    }
    
    /// Creates a copy with z component zeroed (for 2D operations)
    #[inline]
    pub fn to_2d(self) -> Self {
        Self::new(self.x, self.y, 0.0)
    }
    
    /// Computes the squared length of the vector (including _w component for C++ compatibility)
    #[inline]
    pub fn length_sq(self) -> f32 {
        self.x * self.x + self.y * self.y + self.z * self.z + self._w * self._w
    }
    
    /// Computes the length of the vector
    #[inline]
    pub fn length(self) -> f32 {
        let length_sq = self.length_sq();
        if length_sq > 0.0 {
            length_sq.sqrt()
        } else {
            0.0
        }
    }
    
    /// Computes the squared 2D length (x and y components only)
    #[inline]
    pub fn length_sq_2d(self) -> f32 {
        self.x * self.x + self.y * self.y
    }
    
    /// Computes the 2D length (x and y components only)
    #[inline]
    pub fn length_2d(self) -> f32 {
        let length_sq_2d = self.length_sq_2d();
        if length_sq_2d > 0.0 {
            length_sq_2d.sqrt()
        } else {
            0.0
        }
    }
    
    /// Alias for length() method - computes the magnitude of the vector
    #[inline]
    pub fn magnitude(self) -> f32 {
        self.length()
    }
    
    /// Computes the dot product with another vector (including _w component)
    #[inline]
    pub fn dot(self, other: Self) -> f32 {
        self.x * other.x + self.y * other.y + self.z * other.z + self._w * other._w
    }
    
    /// Computes the cross product with another vector (3D only, _w is ignored)
    #[inline]
    pub fn cross(self, other: Self) -> Self {
        Self::new(
            self.y * other.z - self.z * other.y,
            self.z * other.x - self.x * other.z,
            self.x * other.y - self.y * other.x,
        )
    }
    
    /// Computes the squared distance to another vector
    #[inline]
    pub fn dist_sq(self, other: Self) -> f32 {
        (self - other).length_sq()
    }
    
    /// Computes the distance to another vector
    #[inline]
    pub fn dist(self, other: Self) -> f32 {
        self.dist_sq(other).sqrt()
    }
    
    /// Computes the squared 2D distance to another vector
    #[inline]
    pub fn dist_sq_2d(self, other: Self) -> f32 {
        let dx = self.x - other.x;
        let dy = self.y - other.y;
        dx * dx + dy * dy
    }
    
    /// Computes the 2D distance to another vector
    #[inline]
    pub fn dist_2d(self, other: Self) -> f32 {
        self.dist_sq_2d(other).sqrt()
    }
    
    /// Returns a normalized copy of the vector (safe, returns zero vector if length is too small)
    #[inline]
    pub fn normalized(self) -> Self {
        let length = self.length();
        if length > f32::EPSILON * f32::EPSILON {
            self / length
        } else {
            Self::zero()
        }
    }
    
    /// Normalizes the vector in place
    #[inline]
    pub fn normalize(&mut self) {
        *self = self.normalized();
    }
    
    /// Returns the component-wise minimum of two vectors
    #[inline]
    pub fn min(self, other: Self) -> Self {
        Self::new(
            self.x.min(other.x),
            self.y.min(other.y),
            self.z.min(other.z),
        )
    }
    
    /// Returns the component-wise maximum of two vectors
    #[inline]
    pub fn max(self, other: Self) -> Self {
        Self::new(
            self.x.max(other.x),
            self.y.max(other.y),
            self.z.max(other.z),
        )
    }
    
    /// Clamps each component between min and max
    #[inline]
    pub fn clamp(self, min: Self, max: Self) -> Self {
        Self::new(
            self.x.clamp(min.x, max.x),
            self.y.clamp(min.y, max.y),
            self.z.clamp(min.z, max.z),
        )
    }
    
    /// Returns the component with the largest absolute value
    #[inline]
    pub fn abs_max_component(self) -> f32 {
        self.x.abs().max(self.y.abs()).max(self.z.abs())
    }
}

// Implement Default
impl Default for Vec3 {
    #[inline]
    fn default() -> Self {
        Self::zero()
    }
}

// Implement Debug
impl fmt::Debug for Vec3 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Vec3({}, {}, {})", self.x, self.y, self.z)
    }
}

// Implement Display
impl fmt::Display for Vec3 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "[ {}, {}, {} ]", self.x, self.y, self.z)
    }
}

// Implement PartialEq
impl PartialEq for Vec3 {
    #[inline]
    fn eq(&self, other: &Self) -> bool {
        self.x == other.x && self.y == other.y && self.z == other.z && self._w == other._w
    }
}

// Implement ordering operations (component-wise)
impl PartialOrd for Vec3 {
    #[inline]
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        // Component-wise comparison like in C++
        if self.x < other.x && self.y < other.y && self.z < other.z {
            Some(std::cmp::Ordering::Less)
        } else if self.x > other.x && self.y > other.y && self.z > other.z {
            Some(std::cmp::Ordering::Greater)
        } else if self == other {
            Some(std::cmp::Ordering::Equal)
        } else {
            None
        }
    }
    
    #[inline]
    fn lt(&self, other: &Self) -> bool {
        self.x < other.x && self.y < other.y && self.z < other.z
    }
    
    #[inline]
    fn gt(&self, other: &Self) -> bool {
        self.x > other.x && self.y > other.y && self.z > other.z
    }
}

// Indexing operations
impl Index<usize> for Vec3 {
    type Output = f32;
    
    #[inline]
    fn index(&self, index: usize) -> &Self::Output {
        match index {
            0 => &self.x,
            1 => &self.y,
            2 => &self.z,
            _ => panic!("Vec3 index out of bounds: {}", index),
        }
    }
}

impl IndexMut<usize> for Vec3 {
    #[inline]
    fn index_mut(&mut self, index: usize) -> &mut Self::Output {
        match index {
            0 => &mut self.x,
            1 => &mut self.y,
            2 => &mut self.z,
            _ => panic!("Vec3 index out of bounds: {}", index),
        }
    }
}

// Arithmetic operations with Vec3
impl Add for Vec3 {
    type Output = Self;
    
    #[inline]
    fn add(self, other: Self) -> Self::Output {
        Self::new(
            self.x + other.x,
            self.y + other.y,
            self.z + other.z,
        )
    }
}

impl AddAssign for Vec3 {
    #[inline]
    fn add_assign(&mut self, other: Self) {
        *self = *self + other;
    }
}

impl Sub for Vec3 {
    type Output = Self;
    
    #[inline]
    fn sub(self, other: Self) -> Self::Output {
        Self::new(
            self.x - other.x,
            self.y - other.y,
            self.z - other.z,
        )
    }
}

impl SubAssign for Vec3 {
    #[inline]
    fn sub_assign(&mut self, other: Self) {
        *self = *self - other;
    }
}

impl Mul for Vec3 {
    type Output = Self;
    
    #[inline]
    fn mul(self, other: Self) -> Self::Output {
        Self::new(
            self.x * other.x,
            self.y * other.y,
            self.z * other.z,
        )
    }
}

impl MulAssign for Vec3 {
    #[inline]
    fn mul_assign(&mut self, other: Self) {
        *self = *self * other;
    }
}

impl Div for Vec3 {
    type Output = Self;
    
    #[inline]
    fn div(self, other: Self) -> Self::Output {
        Self::new(
            self.x / other.x,
            self.y / other.y,
            self.z / other.z,
        )
    }
}

impl DivAssign for Vec3 {
    #[inline]
    fn div_assign(&mut self, other: Self) {
        *self = *self / other;
    }
}

// Arithmetic operations with scalars
impl Mul<f32> for Vec3 {
    type Output = Self;
    
    #[inline]
    fn mul(self, scalar: f32) -> Self::Output {
        Self::new(
            self.x * scalar,
            self.y * scalar,
            self.z * scalar,
        )
    }
}

impl Mul<Vec3> for f32 {
    type Output = Vec3;
    
    #[inline]
    fn mul(self, vec: Vec3) -> Self::Output {
        vec * self
    }
}

impl MulAssign<f32> for Vec3 {
    #[inline]
    fn mul_assign(&mut self, scalar: f32) {
        *self = *self * scalar;
    }
}

impl Div<f32> for Vec3 {
    type Output = Self;
    
    #[inline]
    fn div(self, scalar: f32) -> Self::Output {
        Self::new(
            self.x / scalar,
            self.y / scalar,
            self.z / scalar,
        )
    }
}

impl Div<Vec3> for f32 {
    type Output = Vec3;
    
    #[inline]
    fn div(self, vec: Vec3) -> Self::Output {
        Vec3::new(
            self / vec.x,
            self / vec.y,
            self / vec.z,
        )
    }
}

impl DivAssign<f32> for Vec3 {
    #[inline]
    fn div_assign(&mut self, scalar: f32) {
        *self = *self / scalar;
    }
}

// Negation
impl Neg for Vec3 {
    type Output = Self;
    
    #[inline]
    fn neg(self) -> Self::Output {
        Self::new(-self.x, -self.y, -self.z)
    }
}

/// Conversion traits for integration with other math libraries
impl Vec3 {
    /// Converts from glam::Vec3
    #[inline]
    pub fn from_glam(vec: glam::Vec3) -> Self {
        Self::new(vec.x, vec.y, vec.z)
    }
    
    /// Converts to glam::Vec3
    #[inline]
    pub fn to_glam(self) -> glam::Vec3 {
        glam::Vec3::new(self.x, self.y, self.z)
    }
    
    /// Converts from nalgebra::Vector3
    #[inline]
    pub fn from_nalgebra(vec: nalgebra::Vector3<f32>) -> Self {
        Self::new(vec.x, vec.y, vec.z)
    }
    
    /// Converts to nalgebra::Vector3
    #[inline]
    pub fn to_nalgebra(self) -> nalgebra::Vector3<f32> {
        nalgebra::Vector3::new(self.x, self.y, self.z)
    }
    
    /// Converts from nalgebra::Point3
    #[inline]
    pub fn from_nalgebra_point(point: nalgebra::Point3<f32>) -> Self {
        Self::new(point.x, point.y, point.z)
    }
    
    /// Converts to nalgebra::Point3
    #[inline]
    pub fn to_nalgebra_point(self) -> nalgebra::Point3<f32> {
        nalgebra::Point3::new(self.x, self.y, self.z)
    }
    
    /// Converts from rapier3d::Vector (when rapier feature is enabled)
    #[cfg(feature = "rapier")]
    #[inline]
    pub fn from_rapier_vector(vec: rapier3d::math::Vector<f32>) -> Self {
        Self::new(vec.x, vec.y, vec.z)
    }
    
    /// Converts to rapier3d::Vector (when rapier feature is enabled)
    #[cfg(feature = "rapier")]
    #[inline]
    pub fn to_rapier_vector(self) -> rapier3d::math::Vector<f32> {
        rapier3d::math::Vector::new(self.x, self.y, self.z)
    }
    
    /// Converts from rapier3d::Point (when rapier feature is enabled)
    #[cfg(feature = "rapier")]
    #[inline]
    pub fn from_rapier_point(point: rapier3d::math::Point<f32>) -> Self {
        Self::new(point.x, point.y, point.z)
    }
    
    /// Converts to rapier3d::Point (when rapier feature is enabled)
    #[cfg(feature = "rapier")]
    #[inline]
    pub fn to_rapier_point(self) -> rapier3d::math::Point<f32> {
        rapier3d::math::Point::new(self.x, self.y, self.z)
    }
}

// Static assertion macro for ensuring memory layout compatibility with C++
macro_rules! static_assert_size_and_align {
    ($ty:ty: $size:expr, $align:expr) => {
        const _: fn() = || {
            let _ = std::mem::transmute::<[u8; $size], $ty>;
            let _ = std::mem::transmute::<$ty, [u8; $size]>;
            assert!(std::mem::align_of::<$ty>() == $align);
        };
    };
}

// Static assertions to ensure compatibility with C++
static_assert_size_and_align! {
    Vec3: 16, 16
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::{assert_relative_eq, assert_abs_diff_eq};
    
    #[test]
    fn test_vec3_creation() {
        let v = Vec3::new(1.0, 2.0, 3.0);
        assert_eq!(v.x, 1.0);
        assert_eq!(v.y, 2.0);
        assert_eq!(v.z, 3.0);
        assert_eq!(v._w, 0.0);
    }
    
    #[test]
    fn test_vec3_constants() {
        assert_eq!(Vec3::zero(), Vec3::new(0.0, 0.0, 0.0));
        assert_eq!(Vec3::one(), Vec3::new(1.0, 1.0, 1.0));
        assert_eq!(Vec3::unit_x(), Vec3::new(1.0, 0.0, 0.0));
        assert_eq!(Vec3::unit_y(), Vec3::new(0.0, 1.0, 0.0));
        assert_eq!(Vec3::unit_z(), Vec3::new(0.0, 0.0, 1.0));
    }
    
    #[test]
    fn test_vec3_length() {
        let v = Vec3::new(3.0, 4.0, 0.0);
        assert_relative_eq!(v.length(), 5.0);
        assert_relative_eq!(v.length_sq(), 25.0);
        assert_relative_eq!(v.length_2d(), 5.0);
        assert_relative_eq!(v.length_sq_2d(), 25.0);
    }
    
    #[test]
    fn test_vec3_dot_cross() {
        let v1 = Vec3::new(1.0, 0.0, 0.0);
        let v2 = Vec3::new(0.0, 1.0, 0.0);
        
        assert_relative_eq!(v1.dot(v2), 0.0);
        
        let cross = v1.cross(v2);
        assert_relative_eq!(cross.x, 0.0);
        assert_relative_eq!(cross.y, 0.0);
        assert_relative_eq!(cross.z, 1.0);
    }
    
    #[test]
    fn test_vec3_arithmetic() {
        let v1 = Vec3::new(1.0, 2.0, 3.0);
        let v2 = Vec3::new(4.0, 5.0, 6.0);
        
        assert_eq!(v1 + v2, Vec3::new(5.0, 7.0, 9.0));
        assert_eq!(v2 - v1, Vec3::new(3.0, 3.0, 3.0));
        assert_eq!(v1 * v2, Vec3::new(4.0, 10.0, 18.0));
        assert_eq!(v2 / v1, Vec3::new(4.0, 2.5, 2.0));
        
        assert_eq!(v1 * 2.0, Vec3::new(2.0, 4.0, 6.0));
        assert_eq!(2.0 * v1, Vec3::new(2.0, 4.0, 6.0));
        assert_eq!(v1 / 2.0, Vec3::new(0.5, 1.0, 1.5));
        
        assert_eq!(-v1, Vec3::new(-1.0, -2.0, -3.0));
    }
    
    #[test]
    fn test_vec3_normalize() {
        let v = Vec3::new(3.0, 4.0, 0.0);
        let normalized = v.normalized();
        
        assert_relative_eq!(normalized.length(), 1.0);
        assert_relative_eq!(normalized.x, 0.6);
        assert_relative_eq!(normalized.y, 0.8);
        assert_relative_eq!(normalized.z, 0.0);
    }
    
    #[test]
    fn test_vec3_indexing() {
        let mut v = Vec3::new(1.0, 2.0, 3.0);
        
        assert_eq!(v[0], 1.0);
        assert_eq!(v[1], 2.0);
        assert_eq!(v[2], 3.0);
        
        v[0] = 10.0;
        assert_eq!(v.x, 10.0);
    }
    
    #[test]
    fn test_vec3_comparison() {
        let v1 = Vec3::new(1.0, 2.0, 3.0);
        let v2 = Vec3::new(1.0, 2.0, 3.0);
        let v3 = Vec3::new(2.0, 3.0, 4.0);
        let v4 = Vec3::new(0.0, 1.0, 2.0);
        
        assert_eq!(v1, v2);
        assert!(v4 < v1);
        assert!(v1 < v3);
    }
    
    #[test]
    fn test_vec3_memory_layout() {
        // Ensure the struct has the expected size and alignment
        assert_eq!(std::mem::size_of::<Vec3>(), 16);
        assert_eq!(std::mem::align_of::<Vec3>(), 16);
        
        // Ensure field layout matches C++
        let v = Vec3::new(1.0, 2.0, 3.0);
        let ptr = &v as *const Vec3 as *const f32;
        
        unsafe {
            assert_eq!(*ptr.offset(0), 1.0); // x
            assert_eq!(*ptr.offset(1), 2.0); // y
            assert_eq!(*ptr.offset(2), 3.0); // z
            assert_eq!(*ptr.offset(3), 0.0); // _w
        }
    }
    
    #[test]
    fn test_vec3_conversions() {
        let v = Vec3::new(1.0, 2.0, 3.0);
        
        // Test glam conversion
        let glam_vec = v.to_glam();
        let back_from_glam = Vec3::from_glam(glam_vec);
        assert_eq!(v, back_from_glam);
        
        // Test nalgebra conversion
        let nalgebra_vec = v.to_nalgebra();
        let back_from_nalgebra = Vec3::from_nalgebra(nalgebra_vec);
        assert_eq!(v, back_from_nalgebra);
        
        // Test nalgebra point conversion
        let nalgebra_point = v.to_nalgebra_point();
        let back_from_point = Vec3::from_nalgebra_point(nalgebra_point);
        assert_eq!(v, back_from_point);
    }
}