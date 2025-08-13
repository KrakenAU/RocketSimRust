//! Collision mesh file structure and loading functionality.
//! 
//! Based on the C++ CollisionMeshFile implementation, this module provides
//! basic collision mesh loading and structure support for RocketSim.

use crate::data_stream::DataStreamIn;
use crate::math::Vec3;
use std::path::Path;
use thiserror::Error;
use log::{info, debug, warn, error};

/// Base path for collision mesh files
pub const COLLISION_MESH_BASE_PATH: &str = "./collision_meshes/";

/// File extension for collision mesh files
pub const COLLISION_MESH_FILE_EXTENSION: &str = ".cmf";

/// Errors that can occur during collision mesh operations
#[derive(Error, Debug)]
pub enum CollisionMeshError {
    #[error("Failed to read collision mesh file: {0}")]
    ReadError(String),
    #[error("Invalid collision mesh data: {0}")]
    InvalidData(String),
    #[error("File not found: {0}")]
    FileNotFound(String),
}

/// A triangle in the collision mesh, defined by three vertex indices
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Triangle {
    pub vertex_indices: [i32; 3],
}

impl Triangle {
    /// Create a new triangle with the given vertex indices
    pub fn new(v0: i32, v1: i32, v2: i32) -> Self {
        Self {
            vertex_indices: [v0, v1, v2],
        }
    }
}

/// A vertex in 3D space
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Vertex {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vertex {
    /// Create a new vertex with the given coordinates
    pub fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }

    /// Convert to Vec3
    pub fn to_vec3(&self) -> Vec3 {
        Vec3::new(self.x, self.y, self.z)
    }

    /// Create from Vec3
    pub fn from_vec3(vec: Vec3) -> Self {
        Self::new(vec.x, vec.y, vec.z)
    }
}

impl std::ops::Index<usize> for Vertex {
    type Output = f32;

    fn index(&self, index: usize) -> &Self::Output {
        match index {
            0 => &self.x,
            1 => &self.y,
            2 => &self.z,
            _ => panic!("Vertex index out of bounds: {}", index),
        }
    }
}

impl std::ops::IndexMut<usize> for Vertex {
    fn index_mut(&mut self, index: usize) -> &mut Self::Output {
        match index {
            0 => &mut self.x,
            1 => &mut self.y,
            2 => &mut self.z,
            _ => panic!("Vertex index out of bounds: {}", index),
        }
    }
}

/// Collision mesh file structure
/// 
/// This represents a collision mesh loaded from a .cmf file, containing
/// triangles and vertices that define the collision geometry.
#[derive(Debug, Clone)]
pub struct CollisionMesh {
    /// Triangle data defining the mesh faces
    pub triangles: Vec<Triangle>,
    
    /// Vertex data defining the mesh points
    pub vertices: Vec<Vertex>,
    
    /// Hash value for the mesh data
    pub hash: u32,
}

impl CollisionMesh {
    /// Create a new empty collision mesh
    pub fn new() -> Self {
        Self {
            triangles: Vec::new(),
            vertices: Vec::new(),
            hash: 0,
        }
    }

    /// Read collision mesh from a data stream
    /// 
    /// # Arguments
    /// * `stream` - The data stream to read from
    /// * `silent` - Whether to suppress output during reading
    /// * `file_path` - Optional file path for error reporting
    pub fn read_from_stream(
        &mut self,
        stream: &mut DataStreamIn,
        silent: bool,
        file_path: Option<&str>,
    ) -> Result<(), CollisionMeshError> {
        let path_str = file_path.unwrap_or("<NO FILE PATH>");
        
        if !silent {
            info!("Reading collision mesh from: {}", path_str);
        }

        // Read number of triangles
        let num_triangles = stream.read::<u32>()
            .map_err(|e| CollisionMeshError::ReadError(format!("Failed to read triangle count: {}", e)))?;
        
        // Read number of vertices
        let num_vertices = stream.read::<u32>()
            .map_err(|e| CollisionMeshError::ReadError(format!("Failed to read vertex count: {}", e)))?;

        if !silent {
            debug!("Loading {} triangles and {} vertices", num_triangles, num_vertices);
        }

        // Read triangles
        self.triangles.clear();
        self.triangles.reserve(num_triangles as usize);
        
        for i in 0..num_triangles {
            let v0 = stream.read::<i32>()
                .map_err(|e| CollisionMeshError::ReadError(format!("Failed to read triangle {} vertex 0: {}", i, e)))?;
            let v1 = stream.read::<i32>()
                .map_err(|e| CollisionMeshError::ReadError(format!("Failed to read triangle {} vertex 1: {}", i, e)))?;
            let v2 = stream.read::<i32>()
                .map_err(|e| CollisionMeshError::ReadError(format!("Failed to read triangle {} vertex 2: {}", i, e)))?;
            
            self.triangles.push(Triangle::new(v0, v1, v2));
        }

        // Read vertices
        self.vertices.clear();
        self.vertices.reserve(num_vertices as usize);
        
        for i in 0..num_vertices {
            let x = stream.read::<f32>()
                .map_err(|e| CollisionMeshError::ReadError(format!("Failed to read vertex {} x: {}", i, e)))?;
            let y = stream.read::<f32>()
                .map_err(|e| CollisionMeshError::ReadError(format!("Failed to read vertex {} y: {}", i, e)))?;
            let z = stream.read::<f32>()
                .map_err(|e| CollisionMeshError::ReadError(format!("Failed to read vertex {} z: {}", i, e)))?;
            
            self.vertices.push(Vertex::new(x, y, z));
        }

        // Update hash based on the loaded data
        self.update_hash();

        if !silent {
            info!("Successfully loaded collision mesh: {} triangles, {} vertices, hash: {:x}", 
                  self.triangles.len(), self.vertices.len(), self.hash);
        }
        
        Ok(())
    }

    /// Load collision mesh from a file
    /// 
    /// # Arguments
    /// * `file_path` - Path to the collision mesh file
    /// * `silent` - Whether to suppress output during loading
    pub fn load_from_file<P: AsRef<Path>>(
        file_path: P,
        silent: bool,
    ) -> Result<Self, CollisionMeshError> {
        let path = file_path.as_ref();
        let path_str = path.to_string_lossy();
        
        let mut stream = DataStreamIn::from_file(path, true)
            .map_err(|e| CollisionMeshError::FileNotFound(format!("{}: {}", path_str, e)))?;
        
        let mut mesh = Self::new();
        mesh.read_from_stream(&mut stream, silent, Some(&path_str))?;
        
        Ok(mesh)
    }

    /// Update the hash value based on current mesh data
    /// 
    /// This creates a simple hash of the mesh data for validation purposes.
    pub fn update_hash(&mut self) {
        use std::collections::hash_map::DefaultHasher;
        use std::hash::{Hash, Hasher};

        let mut hasher = DefaultHasher::new();
        
        // Hash triangles
        for triangle in &self.triangles {
            triangle.vertex_indices.hash(&mut hasher);
        }
        
        // Hash vertices (as byte representation for consistency)
        for vertex in &self.vertices {
            vertex.x.to_bits().hash(&mut hasher);
            vertex.y.to_bits().hash(&mut hasher);
            vertex.z.to_bits().hash(&mut hasher);
        }
        
        self.hash = hasher.finish() as u32;
    }

    /// Get the number of triangles in the mesh
    pub fn triangle_count(&self) -> usize {
        self.triangles.len()
    }

    /// Get the number of vertices in the mesh
    pub fn vertex_count(&self) -> usize {
        self.vertices.len()
    }

    /// Validate the mesh data
    /// 
    /// Ensures that all triangle vertex indices are valid.
    pub fn validate(&self) -> Result<(), CollisionMeshError> {
        let vertex_count = self.vertices.len() as i32;
        
        for (i, triangle) in self.triangles.iter().enumerate() {
            for (j, &vertex_idx) in triangle.vertex_indices.iter().enumerate() {
                if vertex_idx < 0 || vertex_idx >= vertex_count {
                    return Err(CollisionMeshError::InvalidData(
                        format!("Triangle {} vertex {} index {} is out of bounds (vertex count: {})", 
                                i, j, vertex_idx, vertex_count)
                    ));
                }
            }
        }
        
        Ok(())
    }
}

impl Default for CollisionMesh {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_triangle_creation() {
        let triangle = Triangle::new(0, 1, 2);
        assert_eq!(triangle.vertex_indices, [0, 1, 2]);
    }

    #[test]
    fn test_vertex_creation() {
        let vertex = Vertex::new(1.0, 2.0, 3.0);
        assert_eq!(vertex.x, 1.0);
        assert_eq!(vertex.y, 2.0);
        assert_eq!(vertex.z, 3.0);
    }

    #[test]
    fn test_vertex_indexing() {
        let vertex = Vertex::new(1.0, 2.0, 3.0);
        assert_eq!(vertex[0], 1.0);
        assert_eq!(vertex[1], 2.0);
        assert_eq!(vertex[2], 3.0);
    }

    #[test]
    #[should_panic(expected = "Vertex index out of bounds: 3")]
    fn test_vertex_index_out_of_bounds() {
        let vertex = Vertex::new(1.0, 2.0, 3.0);
        let _ = vertex[3];
    }

    #[test]
    fn test_collision_mesh_creation() {
        let mesh = CollisionMesh::new();
        assert_eq!(mesh.triangle_count(), 0);
        assert_eq!(mesh.vertex_count(), 0);
        assert_eq!(mesh.hash, 0);
    }

    #[test]
    fn test_collision_mesh_validation() {
        let mut mesh = CollisionMesh::new();
        
        // Add vertices
        mesh.vertices.push(Vertex::new(0.0, 0.0, 0.0));
        mesh.vertices.push(Vertex::new(1.0, 0.0, 0.0));
        mesh.vertices.push(Vertex::new(0.0, 1.0, 0.0));
        
        // Add valid triangle
        mesh.triangles.push(Triangle::new(0, 1, 2));
        
        assert!(mesh.validate().is_ok());
        
        // Add invalid triangle
        mesh.triangles.push(Triangle::new(0, 1, 5)); // Index 5 doesn't exist
        
        assert!(mesh.validate().is_err());
    }

    #[test]
    fn test_vertex_vec3_conversion() {
        let vec = Vec3::new(1.0, 2.0, 3.0);
        let vertex = Vertex::from_vec3(vec);
        assert_eq!(vertex.to_vec3(), vec);
    }
}