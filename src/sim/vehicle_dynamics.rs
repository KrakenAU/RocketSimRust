//! Vehicle dynamics module for accurate Rocket League car physics.
//!
//! This module implements the core vehicle dynamics that are essential for
//! matching the original Rocket League physics. It includes:
//! - Wheel suspension simulation
//! - Ray casting for ground contact detection
//! - Friction and traction calculations
//! - Steering response curves
//! - Force application matching the C++ btVehicleRL implementation

use crate::math::Vec3;
use crate::rl_const;
use crate::sim::CarConfig;
use rapier3d::prelude::*;
use nalgebra::{Vector3, Point3, UnitQuaternion};

/// Configuration for vehicle physics tuning, matching btVehicleRL::btVehicleTuning
#[derive(Debug, Clone)]
pub struct VehicleTuning {
    /// Suspension stiffness (5.88 in original)
    pub suspension_stiffness: f32,
    /// Suspension compression damping (0.83 in original)
    pub suspension_compression: f32,
    /// Suspension relaxation damping (0.88 in original)
    pub suspension_damping: f32,
    /// Maximum suspension travel in cm (500.0 in original)
    pub max_suspension_travel_cm: f32,
    /// Friction slip coefficient (10.5 in original)
    pub friction_slip: f32,
    /// Maximum suspension force (6000.0 in original)
    pub max_suspension_force: f32,
}

impl Default for VehicleTuning {
    fn default() -> Self {
        Self {
            suspension_stiffness: 5.88,
            suspension_compression: 0.83,
            suspension_damping: 0.88,
            max_suspension_travel_cm: 500.0,
            friction_slip: 10.5,
            max_suspension_force: 6000.0,
        }
    }
}

/// Wheel information for vehicle dynamics, matching btWheelInfoRL
#[derive(Debug, Clone)]
pub struct WheelInfo {
    /// Chassis connection point in local coordinates
    pub chassis_connection_cs: Vec3,
    /// Wheel direction in local coordinates (typically downward)
    pub wheel_direction_cs: Vec3,
    /// Wheel axle direction in local coordinates
    pub wheel_axle_cs: Vec3,
    /// Suspension rest length
    pub suspension_rest_length: f32,
    /// Wheel radius
    pub wheel_radius: f32,
    /// Whether this is a front wheel (affects steering)
    pub is_front_wheel: bool,
    
    // Suspension properties
    pub suspension_stiffness: f32,
    pub wheels_damping_compression: f32,
    pub wheels_damping_relaxation: f32,
    pub friction_slip: f32,
    pub max_suspension_travel_cm: f32,
    pub max_suspension_force: f32,
    
    // Dynamic state
    pub is_in_contact: bool,
    pub is_in_contact_with_world: bool,
    pub suspension_length: f32,
    pub suspension_relative_velocity: f32,
    pub wheels_suspension_force: f32,
    pub clipped_inv_contact_dot_suspension: f32,
    pub extra_pushback: f32,
    
    // Contact information
    pub contact_point_ws: Vec3,
    pub contact_normal_ws: Vec3,
    pub hard_point_ws: Vec3,
    pub wheel_direction_ws: Vec3,
    pub wheel_axle_ws: Vec3,
    pub ground_object: Option<ColliderHandle>,
    
    // Wheel control
    pub steering: f32,
    pub engine_force: f32,
    pub brake: f32,
    pub steer_angle: f32,
    
    // Friction forces
    pub lat_friction: f32,
    pub long_friction: f32,
    pub impulse: Vec3,
    pub vel_at_contact_point: Vec3,
    
    // Force scaling
    pub suspension_force_scale: f32,
    
    // Transform
    pub world_transform: nalgebra::Isometry3<f32>,
}

impl WheelInfo {
    /// Create a new wheel with the given parameters
    pub fn new(
        chassis_connection_cs: Vec3,
        wheel_direction_cs: Vec3,
        wheel_axle_cs: Vec3,
        suspension_rest_length: f32,
        wheel_radius: f32,
        tuning: &VehicleTuning,
        is_front_wheel: bool,
    ) -> Self {
        Self {
            chassis_connection_cs,
            wheel_direction_cs,
            wheel_axle_cs,
            suspension_rest_length,
            wheel_radius,
            is_front_wheel,
            
            suspension_stiffness: tuning.suspension_stiffness,
            wheels_damping_compression: tuning.suspension_compression,
            wheels_damping_relaxation: tuning.suspension_damping,
            friction_slip: tuning.friction_slip,
            max_suspension_travel_cm: tuning.max_suspension_travel_cm,
            max_suspension_force: tuning.max_suspension_force,
            
            is_in_contact: false,
            is_in_contact_with_world: false,
            suspension_length: suspension_rest_length,
            suspension_relative_velocity: 0.0,
            wheels_suspension_force: 0.0,
            clipped_inv_contact_dot_suspension: 1.0,
            extra_pushback: 0.0,
            
            contact_point_ws: Vec3::ZERO,
            contact_normal_ws: -wheel_direction_cs,
            hard_point_ws: Vec3::ZERO,
            wheel_direction_ws: Vec3::ZERO,
            wheel_axle_ws: Vec3::ZERO,
            ground_object: None,
            
            steering: 0.0,
            engine_force: 0.0,
            brake: 0.0,
            steer_angle: 0.0,
            
            lat_friction: 0.0,
            long_friction: 0.0,
            impulse: Vec3::ZERO,
            vel_at_contact_point: Vec3::ZERO,
            
            suspension_force_scale: if is_front_wheel {
                rl_const::bt_vehicle::SUSPENSION_FORCE_SCALE_FRONT
            } else {
                rl_const::bt_vehicle::SUSPENSION_FORCE_SCALE_BACK
            },
            
            world_transform: nalgebra::Isometry3::identity(),
        }
    }
    
    /// Get suspension rest length
    pub fn get_suspension_rest_length(&self) -> f32 {
        self.suspension_rest_length
    }
}

/// Vehicle dynamics system that handles all wheel-based physics
#[derive(Debug)]
pub struct VehicleDynamics {
    /// Wheel information for each wheel
    pub wheels: Vec<WheelInfo>,
    /// Vehicle tuning parameters
    pub tuning: VehicleTuning,
    /// Coordinate system indices
    pub index_right_axis: usize,
    pub index_up_axis: usize,
    pub index_forward_axis: usize,
    /// Steering value
    pub steering_value: f32,
    /// Pitch control value
    pub pitch_control: f32,
}

impl VehicleDynamics {
    /// Create a new vehicle dynamics system
    pub fn new(config: &CarConfig) -> Self {
        let mut dynamics = Self {
            wheels: Vec::new(),
            tuning: VehicleTuning::default(),
            index_right_axis: 0,
            index_up_axis: 2,
            index_forward_axis: 1,
            steering_value: 0.0,
            pitch_control: 0.0,
        };
        
        // Add wheels based on car configuration
        dynamics.setup_wheels(config);
        
        dynamics
    }
    
    /// Setup wheels based on car configuration
    fn setup_wheels(&mut self, config: &CarConfig) {
        let wheel_positions = config.wheel_positions();
        
        for (i, &wheel_pos) in wheel_positions.iter().enumerate() {
            let is_front = i < 2; // First two wheels are front wheels
            
            let wheel = WheelInfo::new(
                wheel_pos,
                Vec3::new(0.0, 0.0, -1.0), // Wheel direction (downward)
                Vec3::new(-1.0, 0.0, 0.0), // Wheel axle (left-right)
                rl_const::bt_vehicle::MAX_SUSPENSION_TRAVEL / 2.0, // Rest length
                if is_front { config.front_wheels.wheel_radius } else { config.back_wheels.wheel_radius },
                &self.tuning,
                is_front,
            );
            
            self.wheels.push(wheel);
        }
    }
    
    /// Update wheel transforms to world space
    pub fn update_wheel_transforms_ws(&mut self, chassis_transform: &nalgebra::Isometry3<f32>) {
        for wheel in &mut self.wheels {
            wheel.is_in_contact = false;
            wheel.is_in_contact_with_world = false;
            
            // Transform wheel positions to world space
            wheel.hard_point_ws = Vec3::from_nalgebra_point(
                chassis_transform.transform_point(&Point3::new(
                    wheel.chassis_connection_cs.x,
                    wheel.chassis_connection_cs.y,
                    wheel.chassis_connection_cs.z,
                ))
            );
            
            wheel.wheel_direction_ws = Vec3::from_nalgebra(
                chassis_transform.transform_vector(&Vector3::new(
                    wheel.wheel_direction_cs.x,
                    wheel.wheel_direction_cs.y,
                    wheel.wheel_direction_cs.z,
                ))
            );
            
            wheel.wheel_axle_ws = Vec3::from_nalgebra(
                chassis_transform.transform_vector(&Vector3::new(
                    wheel.wheel_axle_cs.x,
                    wheel.wheel_axle_cs.y,
                    wheel.wheel_axle_cs.z,
                ))
            );
        }
    }
    
    /// Cast ray for wheel collision detection, matching btVehicleRL::rayCast
    pub fn ray_cast_wheel(
        &mut self,
        wheel_index: usize,
        query_pipeline: &QueryPipeline,
        rigid_body_set: &RigidBodySet,
        collider_set: &ColliderSet,
        chassis_collider: ColliderHandle,
        chassis_body: &RigidBody,
    ) -> f32 {
        if wheel_index >= self.wheels.len() {
            return -1.0;
        }
        
        let wheel = &mut self.wheels[wheel_index];
        let mut depth = -1.0;
        
        let suspension_travel = wheel.max_suspension_travel_cm / 100.0;
        let real_ray_length = wheel.get_suspension_rest_length() + suspension_travel + wheel.wheel_radius
            - rl_const::bt_vehicle::SUSPENSION_SUBTRACTION;
        
        // Setup ray from wheel position
        let source = Point3::new(
            wheel.hard_point_ws.x,
            wheel.hard_point_ws.y,
            wheel.hard_point_ws.z,
        );
        let target = source + Vector3::new(
            wheel.wheel_direction_ws.x * real_ray_length,
            wheel.wheel_direction_ws.y * real_ray_length,
            wheel.wheel_direction_ws.z * real_ray_length,
        );
        
        wheel.contact_point_ws = Vec3::from_nalgebra_point(target);
        wheel.ground_object = None;
        
        // Cast ray
        let ray = Ray::new(source, (target - source).normalize());
        let filter = QueryFilter::default().exclude_collider(chassis_collider);
        
        if let Some((collider_handle, toi)) = query_pipeline.cast_ray(
            rigid_body_set,
            collider_set,
            &ray,
            real_ray_length,
            true,
            filter,
        ) {
            // Hit something
            let hit_point = ray.point_at(toi);
            wheel.contact_point_ws = Vec3::from_nalgebra_point(hit_point);
            depth = real_ray_length * toi;
            
            // Get surface normal (simplified - in real implementation would get from surface)
            wheel.contact_normal_ws = Vec3::new(0.0, 0.0, 1.0); // Assume flat ground for now
            wheel.is_in_contact = true;
            wheel.ground_object = Some(collider_handle);
            
            // Check if colliding with world (static object)
            if let Some(collider) = collider_set.get(collider_handle) {
                if let Some(rigid_body) = rigid_body_set.get(collider.parent().unwrap()) {
                    wheel.is_in_contact_with_world = rigid_body.body_type() == RigidBodyType::Fixed;
                }
            }
            
            // Calculate suspension length
            // Calculate up vector inline to avoid borrowing issues
            let rotation_matrix = chassis_body.rotation().to_rotation_matrix();
            let up_vector = Vec3::new(
                rotation_matrix[(0, self.index_up_axis)],
                rotation_matrix[(1, self.index_up_axis)],
                rotation_matrix[(2, self.index_up_axis)],
            );
            let wheel_trace_len_sq = (wheel.hard_point_ws - wheel.contact_point_ws).dot(up_vector);
            wheel.suspension_length = wheel_trace_len_sq - wheel.wheel_radius;
            
            // Clamp suspension travel
            let min_suspension_len = wheel.get_suspension_rest_length() - suspension_travel;
            let max_suspension_len = wheel.get_suspension_rest_length() + suspension_travel;
            wheel.suspension_length = wheel.suspension_length.clamp(min_suspension_len, max_suspension_len);
            
            // Calculate suspension relative velocity
            let denominator = wheel.contact_normal_ws.dot(up_vector);
            let rel_pos = wheel.contact_point_ws - Vec3::from_nalgebra_point(*chassis_body.center_of_mass());
            wheel.vel_at_contact_point = Vec3::from_nalgebra(chassis_body.velocity_at_point(&Point3::new(
                rel_pos.x, rel_pos.y, rel_pos.z
            )));
            
            let proj_vel = wheel.contact_normal_ws.dot(wheel.vel_at_contact_point);
            
            if denominator > 0.1 {
                let inv = 1.0 / denominator;
                wheel.suspension_relative_velocity = proj_vel * inv;
                wheel.clipped_inv_contact_dot_suspension = inv;
            } else {
                wheel.suspension_relative_velocity = 0.0;
                wheel.clipped_inv_contact_dot_suspension = 10.0;
            }
            
            // Calculate extra pushback for static objects
            if wheel.is_in_contact_with_world {
                let ray_pushback_thresh = (wheel.suspension_rest_length + wheel.wheel_radius)
                    - rl_const::bt_vehicle::SUSPENSION_SUBTRACTION;
                if wheel_trace_len_sq < ray_pushback_thresh {
                    // In real implementation, would call resolveSingleCollision
                    wheel.extra_pushback = 0.0; // Simplified for now
                }
            }
        } else {
            // No contact
            wheel.suspension_length = wheel.get_suspension_rest_length() + suspension_travel;
            wheel.suspension_relative_velocity = 0.0;
            wheel.contact_normal_ws = -wheel.wheel_direction_ws;
            wheel.clipped_inv_contact_dot_suspension = 1.0;
            wheel.extra_pushback = 0.0;
        }
        
        depth
    }
    
    /// Update suspension forces for all wheels
    pub fn update_suspension(
        &mut self,
        delta_time: f32,
        chassis_body: &mut RigidBody,
    ) {
        // Calculate suspension forces
        for wheel in &mut self.wheels {
            if wheel.is_in_contact {
                let force = (wheel.get_suspension_rest_length() - wheel.suspension_length)
                    * wheel.suspension_stiffness
                    * wheel.clipped_inv_contact_dot_suspension;
                
                let damping_vel_scale = if wheel.suspension_relative_velocity < 0.0 {
                    wheel.wheels_damping_compression
                } else {
                    wheel.wheels_damping_relaxation
                };
                
                wheel.wheels_suspension_force = force - (damping_vel_scale * wheel.suspension_relative_velocity);
                wheel.wheels_suspension_force *= wheel.suspension_force_scale;
                
                // Never apply downward suspension forces (Rocket League behavior)
                if wheel.wheels_suspension_force < 0.0 {
                    wheel.wheels_suspension_force = 0.0;
                }
            } else {
                wheel.wheels_suspension_force = 0.0;
            }
        }
        
        // Apply suspension forces
        for wheel in &self.wheels {
            if wheel.wheels_suspension_force != 0.0 {
                let contact_point_offset = wheel.contact_point_ws - Vec3::from_nalgebra_point(*chassis_body.center_of_mass());
                let base_force_scale = (wheel.wheels_suspension_force * delta_time) + wheel.extra_pushback;
                let force = wheel.contact_normal_ws * base_force_scale;
                
                chassis_body.apply_impulse_at_point(
                    Vector3::new(force.x, force.y, force.z),
                    Point3::new(contact_point_offset.x, contact_point_offset.y, contact_point_offset.z),
                    true,
                );
            }
        }
    }
    
    /// Calculate friction impulses for all wheels
    pub fn calc_friction_impulses(
        &mut self,
        time_step: f32,
        chassis_body: &RigidBody,
        collider_set: &ColliderSet,
    ) {
        let friction_scale = chassis_body.mass() / 3.0;
        
        // Pre-calculate data for friction calculations
        let mut friction_data = Vec::new();
        for (i, wheel) in self.wheels.iter().enumerate() {
            if let Some(_ground_handle) = wheel.ground_object {
                // Calculate axle direction (includes steering)
                let steering_quat = UnitQuaternion::from_axis_angle(
                    &nalgebra::Unit::new_normalize(Vector3::new(
                        wheel.contact_normal_ws.x,
                        wheel.contact_normal_ws.y,
                        wheel.contact_normal_ws.z,
                    )),
                    wheel.steer_angle,
                );
                
                let mut axle_dir = Vec3::from_nalgebra(
                    steering_quat * Vector3::new(
                        wheel.wheel_axle_ws.x,
                        wheel.wheel_axle_ws.y,
                        wheel.wheel_axle_ws.z,
                    )
                );
                
                // Project axle direction onto contact surface
                let surf_normal_ws = wheel.contact_normal_ws;
                let proj = axle_dir.dot(surf_normal_ws);
                axle_dir = (axle_dir - surf_normal_ws * proj).normalized();
                
                // Calculate forward direction
                let forward_dir = surf_normal_ws.cross(axle_dir).normalized();
                
                // Calculate friction impulses
                let side_impulse = self.calc_lateral_friction_impulse_simple(
                    wheel, axle_dir, time_step
                );
                
                let rolling_friction = self.calc_longitudinal_friction_impulse_simple(
                    wheel, chassis_body, forward_dir, time_step
                );
                
                // Store calculated impulse
                let total_friction_force = (forward_dir * rolling_friction * wheel.long_friction)
                    + (axle_dir * side_impulse * wheel.lat_friction);
                let impulse = total_friction_force * friction_scale;
                
                friction_data.push((i, impulse));
            } else {
                friction_data.push((i, Vec3::ZERO));
            }
        }
        
        // Apply calculated impulses to wheels
        for (i, impulse) in friction_data {
            if let Some(wheel) = self.wheels.get_mut(i) {
                wheel.impulse = impulse;
            }
        }
    }
    
    /// Apply friction impulses to the chassis
    pub fn apply_friction_impulses(
        &self,
        time_step: f32,
        chassis_body: &mut RigidBody,
    ) {
        let up_dir = self.get_up_vector_from_chassis(chassis_body);
        
        for wheel in &self.wheels {
            if !wheel.impulse.is_zero() {
                let wheel_contact_offset = wheel.contact_point_ws - Vec3::from_nalgebra_point(*chassis_body.center_of_mass());
                let contact_up_dot = up_dir.dot(wheel_contact_offset);
                let wheel_rel_pos = wheel_contact_offset - up_dir * contact_up_dot;
                
                chassis_body.apply_impulse_at_point(
                    Vector3::new(wheel.impulse.x, wheel.impulse.y, wheel.impulse.z) * time_step,
                    Point3::new(wheel_rel_pos.x, wheel_rel_pos.y, wheel_rel_pos.z),
                    true,
                );
            }
        }
    }
    
    /// Calculate lateral (sideways) friction impulse for a wheel - simple version
    fn calc_lateral_friction_impulse_simple(
        &self,
        wheel: &WheelInfo,
        axle_dir: Vec3,
        time_step: f32,
    ) -> f32 {
        // Simplified lateral friction calculation
        let relative_velocity = wheel.vel_at_contact_point.dot(axle_dir);
        let desired_vel_change = -relative_velocity;
        let impulse = desired_vel_change / time_step;
        
        // Apply friction limits
        impulse.clamp(-wheel.friction_slip, wheel.friction_slip)
    }
    
    /// Calculate longitudinal (forward/backward) friction impulse for a wheel - simple version
    fn calc_longitudinal_friction_impulse_simple(
        &self,
        wheel: &WheelInfo,
        chassis_body: &RigidBody,
        forward_dir: Vec3,
        time_step: f32,
    ) -> f32 {
        if wheel.engine_force == 0.0 {
            if wheel.brake > 0.0 {
                // Braking - simplified without ground body
                let contact_point = Point3::new(
                    wheel.contact_point_ws.x,
                    wheel.contact_point_ws.y,
                    wheel.contact_point_ws.z,
                );
                let car_rel_contact_point = contact_point - chassis_body.center_of_mass();
                let v1 = chassis_body.velocity_at_point(&contact_point);
                let contact_vel = v1; // Assuming ground is static
                let rel_vel = Vec3::from_nalgebra(contact_vel).dot(forward_dir);
                
                // Apply time step filtering for stability at low frame rates
                let filtered_rel_vel = if time_step > (1.0 / 80.0) {
                    let threshold = -(1.0 / (time_step * 150.0)) + 0.8;
                    if rel_vel.abs() < threshold { 0.0 } else { rel_vel }
                } else {
                    rel_vel
                };
                
                // Magic number from original implementation
                const ROLLING_FRICTION_SCALE_MAGIC: f32 = 113.73963;
                (-filtered_rel_vel * ROLLING_FRICTION_SCALE_MAGIC).clamp(-wheel.brake, wheel.brake)
            } else {
                // No friction when coasting without brake
                0.0
            }
        } else {
            // Engine force (already accounts for mass scaling)
            -wheel.engine_force / (chassis_body.mass() / 3.0)
        }
    }
    
    /// Get the up vector from chassis orientation
    fn get_up_vector_from_chassis(&self, chassis_body: &RigidBody) -> Vec3 {
        let rotation_matrix = chassis_body.rotation().to_rotation_matrix();
        Vec3::new(
            rotation_matrix[(0, self.index_up_axis)],
            rotation_matrix[(1, self.index_up_axis)],
            rotation_matrix[(2, self.index_up_axis)],
        )
    }
    
    /// Get the forward vector from chassis orientation
    pub fn get_forward_vector(&self, chassis_body: &RigidBody) -> Vec3 {
        let rotation_matrix = chassis_body.rotation().to_rotation_matrix();
        Vec3::new(
            rotation_matrix[(0, self.index_forward_axis)],
            rotation_matrix[(1, self.index_forward_axis)],
            rotation_matrix[(2, self.index_forward_axis)],
        )
    }
    
    /// Get the right vector from chassis orientation
    pub fn get_right_vector(&self, chassis_body: &RigidBody) -> Vec3 {
        let rotation_matrix = chassis_body.rotation().to_rotation_matrix();
        Vec3::new(
            rotation_matrix[(0, self.index_right_axis)],
            rotation_matrix[(1, self.index_right_axis)],
            rotation_matrix[(2, self.index_right_axis)],
        )
    }
    
    /// Set steering angle for front wheels
    pub fn set_steering(&mut self, steering: f32) {
        self.steering_value = steering;
        
        for wheel in &mut self.wheels {
            if wheel.is_front_wheel {
                wheel.steering = steering;
                wheel.steer_angle = steering * rl_const::steer_angle_from_speed_curve().get_output(0.0, 0.53356);
            }
        }
    }
    
    /// Apply engine force to wheels
    pub fn apply_engine_force(&mut self, force: f32) {
        for wheel in &mut self.wheels {
            wheel.engine_force = force;
        }
    }
    
    /// Apply brake force to wheels
    pub fn set_brake(&mut self, brake_force: f32) {
        for wheel in &mut self.wheels {
            wheel.brake = brake_force;
        }
    }
    
    /// Update wheel transforms for rendering
    pub fn update_wheel_transform(&mut self, wheel_index: usize) {
        if wheel_index >= self.wheels.len() {
            return;
        }
        
        let wheel = &mut self.wheels[wheel_index];
        let up = -wheel.wheel_direction_ws;
        let right = wheel.wheel_axle_ws;
        let fwd = up.cross(right).normalized();
        
        // Apply steering rotation
        let steering_quat = UnitQuaternion::from_axis_angle(
            &nalgebra::Unit::new_normalize(Vector3::new(up.x, up.y, up.z)),
            wheel.steer_angle,
        );
        
        // Build rotation matrix
        let mut basis = nalgebra::Matrix3::identity();
        basis[(0, self.index_right_axis)] = -right.x;
        basis[(1, self.index_right_axis)] = -right.y;
        basis[(2, self.index_right_axis)] = -right.z;
        
        basis[(0, self.index_up_axis)] = up.x;
        basis[(1, self.index_up_axis)] = up.y;
        basis[(2, self.index_up_axis)] = up.z;
        
        basis[(0, self.index_forward_axis)] = fwd.x;
        basis[(1, self.index_forward_axis)] = fwd.y;
        basis[(2, self.index_forward_axis)] = fwd.z;
        
        let steering_matrix = steering_quat.to_rotation_matrix();
        let final_rotation = UnitQuaternion::from_matrix(&(steering_matrix * basis));
        
        let wheel_position = wheel.hard_point_ws + wheel.wheel_direction_ws * wheel.suspension_length;
        
        wheel.world_transform = nalgebra::Isometry3::from_parts(
            nalgebra::Translation3::new(wheel_position.x, wheel_position.y, wheel_position.z),
            final_rotation,
        );
    }
    
    /// Get the number of wheels
    pub fn num_wheels(&self) -> usize {
        self.wheels.len()
    }
    
    /// Get wheel info by index
    pub fn get_wheel_info(&self, index: usize) -> Option<&WheelInfo> {
        self.wheels.get(index)
    }
    
    /// Get mutable wheel info by index
    pub fn get_wheel_info_mut(&mut self, index: usize) -> Option<&mut WheelInfo> {
        self.wheels.get_mut(index)
    }
    
    /// Reset suspension to rest position
    pub fn reset_suspension(&mut self) {
        for wheel in &mut self.wheels {
            wheel.suspension_length = wheel.get_suspension_rest_length();
            wheel.suspension_relative_velocity = 0.0;
            wheel.contact_normal_ws = -wheel.wheel_direction_ws;
            wheel.clipped_inv_contact_dot_suspension = 1.0;
            wheel.extra_pushback = 0.0;
        }
    }
    
    /// Get forward speed of the vehicle
    pub fn get_forward_speed(&self, chassis_body: &RigidBody) -> f32 {
        let forward_vector = self.get_forward_vector(chassis_body);
        let velocity = Vec3::from_nalgebra(*chassis_body.linvel());
        velocity.dot(forward_vector)
    }
    
    /// Get upwards direction from wheel contacts (for ground stick)
    pub fn get_upwards_dir_from_wheel_contacts(&self) -> Vec3 {
        let mut sum_contact_dir = Vec3::ZERO;
        let mut contact_count = 0;
        
        for wheel in &self.wheels {
            if wheel.is_in_contact {
                sum_contact_dir = sum_contact_dir + wheel.contact_normal_ws;
                contact_count += 1;
            }
        }
        
        if contact_count == 0 {
            // No wheel contacts, return default up
            Vec3::new(0.0, 0.0, 1.0)
        } else {
            // Average normal of contacts
            (sum_contact_dir / contact_count as f32).normalized()
        }
    }
}


#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::CarConfig;
    
    #[test]
    fn test_vehicle_tuning_default() {
        let tuning = VehicleTuning::default();
        assert_eq!(tuning.suspension_stiffness, 5.88);
        assert_eq!(tuning.suspension_compression, 0.83);
        assert_eq!(tuning.suspension_damping, 0.88);
        assert_eq!(tuning.max_suspension_travel_cm, 500.0);
        assert_eq!(tuning.friction_slip, 10.5);
        assert_eq!(tuning.max_suspension_force, 6000.0);
    }
    
    #[test]
    fn test_vehicle_dynamics_creation() {
        let config = CarConfig::octane();
        let dynamics = VehicleDynamics::new(&config);
        
        assert_eq!(dynamics.wheels.len(), 4);
        assert_eq!(dynamics.index_right_axis, 0);
        assert_eq!(dynamics.index_up_axis, 2);
        assert_eq!(dynamics.index_forward_axis, 1);
    }
    
    #[test]
    fn test_wheel_info_creation() {
        let tuning = VehicleTuning::default();
        let wheel = WheelInfo::new(
            Vec3::new(1.0, 2.0, 0.0),
            Vec3::new(0.0, 0.0, -1.0),
            Vec3::new(-1.0, 0.0, 0.0),
            0.3,
            0.15,
            &tuning,
            true,
        );
        
        assert_eq!(wheel.chassis_connection_cs, Vec3::new(1.0, 2.0, 0.0));
        assert_eq!(wheel.wheel_direction_cs, Vec3::new(0.0, 0.0, -1.0));
        assert_eq!(wheel.wheel_axle_cs, Vec3::new(-1.0, 0.0, 0.0));
        assert_eq!(wheel.suspension_rest_length, 0.3);
        assert_eq!(wheel.wheel_radius, 0.15);
        assert!(wheel.is_front_wheel);
    }
}