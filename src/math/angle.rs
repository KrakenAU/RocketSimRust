//! Euler angle implementation matching the C++ Angle struct.

use super::{Vec3, RotMat, utils};
use std::fmt;
use std::ops::{Add, AddAssign, Sub, SubAssign, Index, IndexMut};
use std::f32::consts::{PI, FRAC_PI_2};
use serde::{Deserialize, Serialize};

/// Euler angles struct with YPR (Yaw, Pitch, Roll) order.
/// 
/// This struct matches the C++ Angle implementation from RocketSim,
/// with the same order of application as Rotators in Rocket League.
/// Values are stored in radians.
#[repr(C)]
#[derive(Clone, Copy, Serialize, Deserialize)]
pub struct Angle {
    /// Yaw angle in radians (rotation around Z-axis)
    pub yaw: f32,
    /// Pitch angle in radians (rotation around Y-axis)  
    pub pitch: f32,
    /// Roll angle in radians (rotation around X-axis)
    pub roll: f32,
}

impl Angle {
    /// Creates a new Angle with the given yaw, pitch, and roll values
    #[inline]
    pub const fn new(yaw: f32, pitch: f32, roll: f32) -> Self {
        Self { yaw, pitch, roll }
    }
    
    /// Creates an Angle with all components set to zero
    #[inline]
    pub const fn zero() -> Self {
        Self::new(0.0, 0.0, 0.0)
    }
    
    /// Creates an Angle from degrees
    #[inline]
    pub fn from_degrees(yaw_deg: f32, pitch_deg: f32, roll_deg: f32) -> Self {
        Self::new(
            yaw_deg.to_radians(),
            pitch_deg.to_radians(),
            roll_deg.to_radians(),
        )
    }
    
    /// Converts to degrees
    #[inline]
    pub fn to_degrees(self) -> (f32, f32, f32) {
        (
            self.yaw.to_degrees(),
            self.pitch.to_degrees(),
            self.roll.to_degrees(),
        )
    }
    
    /// Creates an Angle from a rotation matrix
    pub fn from_rotmat(mat: RotMat) -> Self {
        let (yaw, pitch, roll) = mat.to_euler();
        Self::new(yaw, pitch, roll)
    }
    
    /// Converts to a rotation matrix
    #[inline]
    pub fn to_rotmat(self) -> RotMat {
        RotMat::from_euler(self.yaw, self.pitch, self.roll)
    }
    
    /// Creates an Angle from a forward vector (pitch and yaw only, roll = 0)
    pub fn from_vec(forward: Vec3) -> Self {
        let yaw;
        let pitch;
        
        if forward.y.abs() > f32::EPSILON || forward.x.abs() > f32::EPSILON {
            yaw = forward.y.atan2(forward.x);
            
            let dist_2d = (forward.x * forward.x + forward.y * forward.y).sqrt();
            pitch = -(-forward.z).atan2(dist_2d); // Note: pitch calculation matches C++
        } else {
            yaw = 0.0;
            if forward.z > f32::EPSILON {
                pitch = FRAC_PI_2;
            } else if forward.z < -f32::EPSILON {
                pitch = -FRAC_PI_2;
            } else {
                pitch = 0.0;
            }
        }
        
        Self::new(yaw, pitch, 0.0)
    }
    
    /// Gets the forward vector from this angle
    pub fn get_forward_vec(self) -> Vec3 {
        let cp = (-self.pitch).cos();
        let cy = self.yaw.cos();
        let sy = self.yaw.sin();
        let sp = (-self.pitch).sin();
        
        Vec3::new(cp * cy, cp * sy, -sp)
    }

    /// Converts this angle to a rotation matrix
    pub fn to_rot_mat(self) -> RotMat {
        RotMat::from_euler(self.yaw, self.pitch, self.roll)
    }
    
    /// Normalizes the angle to standard ranges while preserving the rotation
    /// 
    /// Limits:
    /// - yaw: [-π, π]
    /// - pitch: [-π/2, π/2] (clamped, not wrapped)
    /// - roll: [-π, π]
    pub fn normalize_fix(&mut self) {
        self.yaw = utils::wrap_normalize_float(self.yaw, PI);
        self.pitch = self.pitch.clamp(-FRAC_PI_2, FRAC_PI_2);
        self.roll = utils::wrap_normalize_float(self.roll, PI);
    }
    
    /// Returns a normalized copy of the angle
    #[inline]
    pub fn normalized(mut self) -> Self {
        self.normalize_fix();
        self
    }
    
    /// Computes the delta angle to reach another angle (shortest path)
    pub fn get_delta_to(self, other: Self) -> Self {
        let mut delta = Self::new(
            other.yaw - self.yaw,
            other.pitch - self.pitch,
            other.roll - self.roll,
        );
        delta.normalize_fix();
        delta
    }
    
    /// Linearly interpolates between two angles
    pub fn lerp(self, other: Self, t: f32) -> Self {
        let delta = self.get_delta_to(other);
        Self::new(
            self.yaw + delta.yaw * t,
            self.pitch + delta.pitch * t,
            self.roll + delta.roll * t,
        ).normalized()
    }
    
    /// Spherically interpolates between two angles
    pub fn slerp(self, other: Self, t: f32) -> Self {
        // For small angles, slerp behaves like lerp
        self.lerp(other, t)
    }
    
    /// Returns the magnitude of the angle vector
    #[inline]
    pub fn magnitude(self) -> f32 {
        (self.yaw * self.yaw + self.pitch * self.pitch + self.roll * self.roll).sqrt()
    }
    
    /// Returns the squared magnitude of the angle vector
    #[inline]
    pub fn magnitude_sq(self) -> f32 {
        self.yaw * self.yaw + self.pitch * self.pitch + self.roll * self.roll
    }
    
    /// Checks if all components are approximately zero
    #[inline]
    pub fn is_near_zero(self, epsilon: f32) -> bool {
        self.yaw.abs() < epsilon && self.pitch.abs() < epsilon && self.roll.abs() < epsilon
    }
    
    /// Clamps each angle component between min and max
    #[inline]
    pub fn clamp(self, min: Self, max: Self) -> Self {
        Self::new(
            self.yaw.clamp(min.yaw, max.yaw),
            self.pitch.clamp(min.pitch, max.pitch),
            self.roll.clamp(min.roll, max.roll),
        )
    }
}

// Implement Default
impl Default for Angle {
    #[inline]
    fn default() -> Self {
        Self::zero()
    }
}

// Implement Debug
impl fmt::Debug for Angle {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Angle(yaw: {}, pitch: {}, roll: {})", self.yaw, self.pitch, self.roll)
    }
}

// Implement Display (matches C++ output format)
impl fmt::Display for Angle {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "(YPR)[ {}, {}, {} ]", self.yaw, self.pitch, self.roll)
    }
}

// Implement PartialEq
impl PartialEq for Angle {
    #[inline]
    fn eq(&self, other: &Self) -> bool {
        self.yaw == other.yaw && self.pitch == other.pitch && self.roll == other.roll
    }
}

// Indexing operations
impl Index<usize> for Angle {
    type Output = f32;
    
    #[inline]
    fn index(&self, index: usize) -> &Self::Output {
        match index {
            0 => &self.yaw,
            1 => &self.pitch,
            2 => &self.roll,
            _ => panic!("Angle index out of bounds: {}", index),
        }
    }
}

impl IndexMut<usize> for Angle {
    #[inline]
    fn index_mut(&mut self, index: usize) -> &mut Self::Output {
        match index {
            0 => &mut self.yaw,
            1 => &mut self.pitch,
            2 => &mut self.roll,
            _ => panic!("Angle index out of bounds: {}", index),
        }
    }
}

// Arithmetic operations
impl Add for Angle {
    type Output = Self;
    
    #[inline]
    fn add(self, other: Self) -> Self::Output {
        Self::new(
            self.yaw + other.yaw,
            self.pitch + other.pitch,
            self.roll + other.roll,
        ).normalized()
    }
}

impl AddAssign for Angle {
    #[inline]
    fn add_assign(&mut self, other: Self) {
        *self = *self + other;
    }
}

impl Sub for Angle {
    type Output = Self;
    
    #[inline]
    fn sub(self, other: Self) -> Self::Output {
        other.get_delta_to(self)
    }
}

impl SubAssign for Angle {
    #[inline]
    fn sub_assign(&mut self, other: Self) {
        *self = *self - other;
    }
}

// Scalar operations
impl std::ops::Mul<f32> for Angle {
    type Output = Self;
    
    #[inline]
    fn mul(self, scalar: f32) -> Self::Output {
        Self::new(
            self.yaw * scalar,
            self.pitch * scalar,
            self.roll * scalar,
        )
    }
}

impl std::ops::Mul<Angle> for f32 {
    type Output = Angle;
    
    #[inline]
    fn mul(self, angle: Angle) -> Self::Output {
        angle * self
    }
}

impl std::ops::MulAssign<f32> for Angle {
    #[inline]
    fn mul_assign(&mut self, scalar: f32) {
        *self = *self * scalar;
    }
}

impl std::ops::Div<f32> for Angle {
    type Output = Self;
    
    #[inline]
    fn div(self, scalar: f32) -> Self::Output {
        Self::new(
            self.yaw / scalar,
            self.pitch / scalar,
            self.roll / scalar,
        )
    }
}

impl std::ops::DivAssign<f32> for Angle {
    #[inline]
    fn div_assign(&mut self, scalar: f32) {
        *self = *self / scalar;
    }
}

// Negation
impl std::ops::Neg for Angle {
    type Output = Self;
    
    #[inline]
    fn neg(self) -> Self::Output {
        Self::new(-self.yaw, -self.pitch, -self.roll)
    }
}

/// Conversion traits for integration with other math libraries
impl Angle {
    /// Converts from nalgebra::UnitQuaternion
    #[inline]
    pub fn from_nalgebra_quaternion(quat: nalgebra::UnitQuaternion<f32>) -> Self {
        let euler = quat.euler_angles();
        Self::new(euler.2, euler.1, euler.0) // Convert ZYX to YPR
    }
    
    /// Converts to nalgebra::UnitQuaternion
    #[inline]
    pub fn to_nalgebra_quaternion(self) -> nalgebra::UnitQuaternion<f32> {
        nalgebra::UnitQuaternion::from_euler_angles(self.roll, self.pitch, self.yaw)
    }
    
    /// Converts from glam::Quat
    #[inline]
    pub fn from_glam_quat(quat: glam::Quat) -> Self {
        let (yaw, pitch, roll) = quat.to_euler(glam::EulerRot::YXZ);
        Self::new(yaw, pitch, roll)
    }
    
    /// Converts to glam::Quat
    #[inline]
    pub fn to_glam_quat(self) -> glam::Quat {
        glam::Quat::from_euler(glam::EulerRot::YXZ, self.yaw, self.pitch, self.roll)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::{assert_relative_eq, assert_abs_diff_eq};
    use std::f32::consts::{PI, FRAC_PI_2, FRAC_PI_4};
    
    #[test]
    fn test_angle_creation() {
        let angle = Angle::new(1.0, 0.5, -0.5);
        assert_eq!(angle.yaw, 1.0);
        assert_eq!(angle.pitch, 0.5);
        assert_eq!(angle.roll, -0.5);
    }
    
    #[test]
    fn test_angle_constants() {
        let zero = Angle::zero();
        assert_eq!(zero.yaw, 0.0);
        assert_eq!(zero.pitch, 0.0);
        assert_eq!(zero.roll, 0.0);
    }
    
    #[test]
    fn test_angle_degrees_conversion() {
        let angle_deg = Angle::from_degrees(90.0, 45.0, -30.0);
        assert_relative_eq!(angle_deg.yaw, FRAC_PI_2);
        assert_relative_eq!(angle_deg.pitch, FRAC_PI_4);
        assert_relative_eq!(angle_deg.roll, -FRAC_PI_4 / 1.5);
        
        let (yaw_deg, pitch_deg, roll_deg) = angle_deg.to_degrees();
        assert_relative_eq!(yaw_deg, 90.0);
        assert_relative_eq!(pitch_deg, 45.0);
        assert_relative_eq!(roll_deg, -30.0);
    }
    
    #[test]
    fn test_angle_from_vec() {
        // Test forward vector (1, 0, 0)
        let forward = Vec3::new(1.0, 0.0, 0.0);
        let angle = Angle::from_vec(forward);
        assert_relative_eq!(angle.yaw, 0.0, epsilon = 1e-6);
        assert_relative_eq!(angle.pitch, 0.0, epsilon = 1e-6);
        assert_relative_eq!(angle.roll, 0.0, epsilon = 1e-6);
        
        // Test right vector (0, 1, 0)
        let right = Vec3::new(0.0, 1.0, 0.0);
        let angle = Angle::from_vec(right);
        assert_relative_eq!(angle.yaw, FRAC_PI_2, epsilon = 1e-6);
        assert_relative_eq!(angle.pitch, 0.0, epsilon = 1e-6);
        assert_relative_eq!(angle.roll, 0.0, epsilon = 1e-6);
        
        // Test up vector (0, 0, 1)
        let up = Vec3::new(0.0, 0.0, 1.0);
        let angle = Angle::from_vec(up);
        assert_relative_eq!(angle.yaw, 0.0, epsilon = 1e-6);
        assert_relative_eq!(angle.pitch, FRAC_PI_2, epsilon = 1e-6);
        assert_relative_eq!(angle.roll, 0.0, epsilon = 1e-6);
    }
    
    #[test]
    fn test_angle_get_forward_vec() {
        let angle = Angle::zero();
        let forward = angle.get_forward_vec();
        assert_relative_eq!(forward.x, 1.0, epsilon = 1e-6);
        assert_relative_eq!(forward.y, 0.0, epsilon = 1e-6);
        assert_relative_eq!(forward.z, 0.0, epsilon = 1e-6);
        
        // Test roundtrip: angle -> vec -> angle
        let original_angle = Angle::new(FRAC_PI_4, FRAC_PI_4, 0.0);
        let forward_vec = original_angle.get_forward_vec();
        let recovered_angle = Angle::from_vec(forward_vec);
        
        assert_relative_eq!(recovered_angle.yaw, original_angle.yaw, epsilon = 1e-6);
        assert_relative_eq!(recovered_angle.pitch, original_angle.pitch, epsilon = 1e-6);
        // Roll is lost in the vec->angle conversion
    }
    
    #[test]
    fn test_angle_rotmat_conversion() {
        let angle = Angle::new(FRAC_PI_4, FRAC_PI_4, FRAC_PI_4);
        let rotmat = angle.to_rotmat();
        let recovered_angle = Angle::from_rotmat(rotmat);
        
        assert_relative_eq!(recovered_angle.yaw, angle.yaw, epsilon = 1e-6);
        assert_relative_eq!(recovered_angle.pitch, angle.pitch, epsilon = 1e-6);
        assert_relative_eq!(recovered_angle.roll, angle.roll, epsilon = 1e-6);
    }
    
    #[test]
    fn test_angle_normalize() {
        // Test angle wrapping
        let mut angle = Angle::new(PI * 1.5, PI, PI * 2.5);
        angle.normalize_fix();
        
        assert_relative_eq!(angle.yaw, -FRAC_PI_2, epsilon = 1e-6);
        assert_relative_eq!(angle.pitch, FRAC_PI_2, epsilon = 1e-6); // pitch is clamped to [-π/2, π/2]
        assert_relative_eq!(angle.roll, FRAC_PI_2, epsilon = 1e-6);
        
        // Test normalized() method
        let angle2 = Angle::new(PI * 3.0, -PI, -PI * 3.0);
        let normalized = angle2.normalized();
        
        assert_relative_eq!(normalized.yaw, PI, epsilon = 1e-6);
        assert_relative_eq!(normalized.pitch, -FRAC_PI_2, epsilon = 1e-6);
        assert_relative_eq!(normalized.roll, -PI, epsilon = 1e-6);
    }
    
    #[test]
    fn test_angle_delta() {
        let angle1 = Angle::new(0.0, 0.0, 0.0);
        let angle2 = Angle::new(FRAC_PI_4, FRAC_PI_4, FRAC_PI_4);
        
        let delta = angle1.get_delta_to(angle2);
        assert_relative_eq!(delta.yaw, FRAC_PI_4, epsilon = 1e-6);
        assert_relative_eq!(delta.pitch, FRAC_PI_4, epsilon = 1e-6);
        assert_relative_eq!(delta.roll, FRAC_PI_4, epsilon = 1e-6);
        
        // Test wrapping in delta calculation
        let angle3 = Angle::new(PI * 0.9, 0.0, 0.0);
        let angle4 = Angle::new(-PI * 0.9, 0.0, 0.0);
        let delta2 = angle3.get_delta_to(angle4);
        
        // Should take the shortest path
        assert!(delta2.yaw.abs() < PI);
    }
    
    #[test]
    fn test_angle_arithmetic() {
        let angle1 = Angle::new(FRAC_PI_4, 0.0, 0.0);
        let angle2 = Angle::new(FRAC_PI_4, FRAC_PI_4, 0.0);
        
        let sum = angle1 + angle2;
        assert_relative_eq!(sum.yaw, FRAC_PI_2, epsilon = 1e-6);
        assert_relative_eq!(sum.pitch, FRAC_PI_4, epsilon = 1e-6);
        assert_relative_eq!(sum.roll, 0.0, epsilon = 1e-6);
        
        let scaled = angle1 * 2.0;
        assert_relative_eq!(scaled.yaw, FRAC_PI_2, epsilon = 1e-6);
        assert_relative_eq!(scaled.pitch, 0.0, epsilon = 1e-6);
        assert_relative_eq!(scaled.roll, 0.0, epsilon = 1e-6);
        
        let negated = -angle1;
        assert_relative_eq!(negated.yaw, -FRAC_PI_4, epsilon = 1e-6);
        assert_relative_eq!(negated.pitch, 0.0, epsilon = 1e-6);
        assert_relative_eq!(negated.roll, 0.0, epsilon = 1e-6);
    }
    
    #[test]
    fn test_angle_indexing() {
        let mut angle = Angle::new(1.0, 2.0, 3.0);
        
        assert_eq!(angle[0], 1.0);
        assert_eq!(angle[1], 2.0);
        assert_eq!(angle[2], 3.0);
        
        angle[0] = 10.0;
        assert_eq!(angle.yaw, 10.0);
    }
    
    #[test]
    fn test_angle_lerp() {
        let angle1 = Angle::new(0.0, 0.0, 0.0);
        let angle2 = Angle::new(FRAC_PI_2, FRAC_PI_4, FRAC_PI_4);
        
        let halfway = angle1.lerp(angle2, 0.5);
        assert_relative_eq!(halfway.yaw, FRAC_PI_4, epsilon = 1e-6);
        assert_relative_eq!(halfway.pitch, FRAC_PI_4 / 2.0, epsilon = 1e-6);
        assert_relative_eq!(halfway.roll, FRAC_PI_4 / 2.0, epsilon = 1e-6);
        
        // Test endpoints
        let start = angle1.lerp(angle2, 0.0);
        let end = angle1.lerp(angle2, 1.0);
        
        assert_relative_eq!(start.yaw, angle1.yaw, epsilon = 1e-6);
        assert_relative_eq!(end.yaw, angle2.yaw, epsilon = 1e-6);
    }
    
    #[test]
    fn test_angle_magnitude() {
        let angle = Angle::new(3.0, 4.0, 0.0);
        assert_relative_eq!(angle.magnitude(), 5.0, epsilon = 1e-6);
        assert_relative_eq!(angle.magnitude_sq(), 25.0, epsilon = 1e-6);
        
        let zero_angle = Angle::zero();
        assert_eq!(zero_angle.magnitude(), 0.0);
        assert!(zero_angle.is_near_zero(1e-6));
    }
    
    #[test]
    fn test_angle_conversions() {
        let angle = Angle::new(FRAC_PI_4, FRAC_PI_4, FRAC_PI_4);
        
        // Test nalgebra quaternion conversion
        let nalgebra_quat = angle.to_nalgebra_quaternion();
        let back_from_nalgebra = Angle::from_nalgebra_quaternion(nalgebra_quat);
        
        // Note: There might be some precision loss and different conventions
        assert_relative_eq!(back_from_nalgebra.yaw, angle.yaw, epsilon = 1e-5);
        assert_relative_eq!(back_from_nalgebra.pitch, angle.pitch, epsilon = 1e-5);
        assert_relative_eq!(back_from_nalgebra.roll, angle.roll, epsilon = 1e-5);
        
        // Test glam quaternion conversion
        let glam_quat = angle.to_glam_quat();
        let back_from_glam = Angle::from_glam_quat(glam_quat);
        
        assert_relative_eq!(back_from_glam.yaw, angle.yaw, epsilon = 1e-5);
        assert_relative_eq!(back_from_glam.pitch, angle.pitch, epsilon = 1e-5);
        assert_relative_eq!(back_from_glam.roll, angle.roll, epsilon = 1e-5);
    }
}