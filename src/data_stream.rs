//! Data stream utilities for binary serialization and deserialization.
//! 
//! This module provides functionality for reading and writing binary data,
//! matching the behavior of the C++ DataStreamIn and DataStreamOut classes.

use crate::math::{Vec3, RotMat};
use std::fs::File;
use std::io::{self, Read, Write, BufReader, BufWriter};
use std::path::Path;
use thiserror::Error;

/// Version ID for RocketSim data format compatibility
pub const RS_VERSION_ID: u32 = 0x12345678; // Placeholder - should match C++ version

/// Errors that can occur during data stream operations
#[derive(Error, Debug)]
pub enum DataStreamError {
    #[error("IO error: {0}")]
    Io(#[from] io::Error),
    #[error("Buffer overflow: tried to read {requested} bytes but only {available} available")]
    BufferOverflow { requested: usize, available: usize },
    #[error("Version check failed: expected {expected:x}, got {actual:x}")]
    VersionMismatch { expected: u32, actual: u32 },
    #[error("Unexpected end of stream")]
    UnexpectedEof,
}

/// A data stream for reading binary data from memory or files
pub struct DataStreamIn {
    /// Raw data buffer
    data: Vec<u8>,
    /// Current read position
    pos: usize,
}

impl DataStreamIn {
    /// Create a new empty data stream
    pub fn new() -> Self {
        Self {
            data: Vec::new(),
            pos: 0,
        }
    }

    /// Create a data stream from a byte buffer
    pub fn from_bytes(data: Vec<u8>) -> Self {
        Self { data, pos: 0 }
    }

    /// Create a data stream from a file
    /// 
    /// # Arguments
    /// * `file_path` - Path to the file to read
    /// * `version_check` - Whether to perform version validation
    pub fn from_file<P: AsRef<Path>>(file_path: P, version_check: bool) -> Result<Self, DataStreamError> {
        let file = File::open(file_path)?;
        let mut reader = BufReader::new(file);
        let mut data = Vec::new();
        reader.read_to_end(&mut data)?;

        let mut stream = Self::from_bytes(data);
        
        if version_check {
            stream.do_version_check()?;
        }
        
        Ok(stream)
    }

    /// Perform version check by reading and validating the version ID
    pub fn do_version_check(&mut self) -> Result<(), DataStreamError> {
        let version_id = self.read::<u32>()?;
        if version_id != RS_VERSION_ID {
            return Err(DataStreamError::VersionMismatch {
                expected: RS_VERSION_ID,
                actual: version_id,
            });
        }
        Ok(())
    }

    /// Check if all data has been read
    pub fn is_done(&self) -> bool {
        self.pos >= self.data.len()
    }

    /// Check if the read position has overflowed
    pub fn is_overflown(&self) -> bool {
        self.pos > self.data.len()
    }

    /// Get the number of bytes remaining to be read
    pub fn get_num_bytes_left(&self) -> usize {
        if self.is_done() {
            0
        } else {
            self.data.len() - self.pos
        }
    }

    /// Read raw bytes from the stream
    /// 
    /// # Arguments
    /// * `amount` - Number of bytes to read
    pub fn read_bytes(&mut self, amount: usize) -> Result<Vec<u8>, DataStreamError> {
        let available = self.get_num_bytes_left();
        if available < amount {
            return Err(DataStreamError::BufferOverflow {
                requested: amount,
                available,
            });
        }

        let start = self.pos;
        let end = start + amount;
        let bytes = self.data[start..end].to_vec();
        self.pos = end;

        // Handle endianness if needed (for now assume little endian)
        Ok(bytes)
    }

    /// Read a value of type T from the stream
    pub fn read<T>(&mut self) -> Result<T, DataStreamError>
    where
        T: bytemuck::Pod,
    {
        let size = std::mem::size_of::<T>();
        let bytes = self.read_bytes(size)?;
        
        if bytes.len() != size {
            return Err(DataStreamError::UnexpectedEof);
        }

        Ok(*bytemuck::from_bytes(&bytes))
    }

    /// Read multiple values from the stream
    /// 
    /// This reads a count followed by that many values of type T.
    pub fn read_multiple<T>(&mut self) -> Result<Vec<T>, DataStreamError>
    where
        T: bytemuck::Pod,
    {
        let count = self.read::<u32>()? as usize;
        let mut result = Vec::with_capacity(count);
        
        for _ in 0..count {
            result.push(self.read::<T>()?);
        }
        
        Ok(result)
    }

    /// Get the current position in the stream
    pub fn position(&self) -> usize {
        self.pos
    }

    /// Set the position in the stream
    pub fn set_position(&mut self, pos: usize) -> Result<(), DataStreamError> {
        if pos > self.data.len() {
            return Err(DataStreamError::BufferOverflow {
                requested: pos,
                available: self.data.len(),
            });
        }
        self.pos = pos;
        Ok(())
    }

    /// Skip a number of bytes in the stream
    pub fn skip(&mut self, amount: usize) -> Result<(), DataStreamError> {
        let new_pos = self.pos + amount;
        self.set_position(new_pos)
    }
}

impl Default for DataStreamIn {
    fn default() -> Self {
        Self::new()
    }
}

/// A data stream for writing binary data to memory
pub struct DataStreamOut {
    /// Raw data buffer
    data: Vec<u8>,
}

impl DataStreamOut {
    /// Create a new empty data stream
    pub fn new() -> Self {
        Self {
            data: Vec::new(),
        }
    }

    /// Write raw bytes to the stream
    pub fn write_bytes(&mut self, bytes: &[u8]) {
        self.data.extend_from_slice(bytes);
    }

    /// Write a value of type T to the stream
    pub fn write<T>(&mut self, value: &T)
    where
        T: bytemuck::Pod,
    {
        let bytes = bytemuck::bytes_of(value);
        self.write_bytes(bytes);
    }

    /// Write multiple values to the stream
    /// 
    /// This writes a count followed by all the values.
    pub fn write_multiple<T>(&mut self, values: &[T])
    where
        T: bytemuck::Pod,
    {
        self.write(&(values.len() as u32));
        for value in values {
            self.write(value);
        }
    }

    /// Write the data to a file
    /// 
    /// # Arguments
    /// * `file_path` - Path to write the file to
    /// * `write_version_check` - Whether to write version information
    pub fn write_to_file<P: AsRef<Path>>(
        &self,
        file_path: P,
        write_version_check: bool,
    ) -> Result<(), DataStreamError> {
        let file = File::create(file_path)?;
        let mut writer = BufWriter::new(file);

        if write_version_check {
            let version_bytes = bytemuck::bytes_of(&RS_VERSION_ID);
            writer.write_all(version_bytes)?;
        }

        if !self.data.is_empty() {
            writer.write_all(&self.data)?;
        }

        Ok(())
    }

    /// Get the raw data as a byte slice
    pub fn data(&self) -> &[u8] {
        &self.data
    }

    /// Get the size of the data in bytes
    pub fn size(&self) -> usize {
        self.data.len()
    }

    /// Clear all data from the stream
    pub fn clear(&mut self) {
        self.data.clear();
    }

    /// Reserve space for additional bytes
    pub fn reserve(&mut self, additional: usize) {
        self.data.reserve(additional);
    }
}

impl Default for DataStreamOut {
    fn default() -> Self {
        Self::new()
    }
}

// Specialized implementations for RocketSim types

/// Extensions for reading RocketSim-specific types
impl DataStreamIn {
    /// Read a Vec3 from the stream
    pub fn read_vec3(&mut self) -> Result<Vec3, DataStreamError> {
        let x = self.read::<f32>()?;
        let y = self.read::<f32>()?;
        let z = self.read::<f32>()?;
        Ok(Vec3::new(x, y, z))
    }

    /// Read a RotMat from the stream
    pub fn read_rotmat(&mut self) -> Result<RotMat, DataStreamError> {
        let forward = self.read_vec3()?;
        let right = self.read_vec3()?;
        let up = self.read_vec3()?;
        Ok(RotMat::new(forward, right, up))
    }
}

/// Extensions for writing RocketSim-specific types
impl DataStreamOut {
    /// Write a Vec3 to the stream
    pub fn write_vec3(&mut self, vec: &Vec3) {
        self.write(&vec.x);
        self.write(&vec.y);
        self.write(&vec.z);
    }

    /// Write a RotMat to the stream
    pub fn write_rotmat(&mut self, rotmat: &RotMat) {
        self.write_vec3(&rotmat.forward);
        self.write_vec3(&rotmat.right);
        self.write_vec3(&rotmat.up);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tempfile::NamedTempFile;

    #[test]
    fn test_data_stream_in_basic() {
        let data = vec![0x01, 0x02, 0x03, 0x04];
        let mut stream = DataStreamIn::from_bytes(data);
        
        assert_eq!(stream.get_num_bytes_left(), 4);
        assert!(!stream.is_done());
        assert!(!stream.is_overflown());
        
        let value = stream.read::<u32>().unwrap();
        assert_eq!(value, 0x04030201); // Little endian
        
        assert!(stream.is_done());
        assert_eq!(stream.get_num_bytes_left(), 0);
    }

    #[test]
    fn test_data_stream_in_overflow() {
        let data = vec![0x01, 0x02];
        let mut stream = DataStreamIn::from_bytes(data);
        
        let result = stream.read::<u32>();
        assert!(matches!(result, Err(DataStreamError::BufferOverflow { .. })));
    }

    #[test]
    fn test_data_stream_out_basic() {
        let mut stream = DataStreamOut::new();
        
        stream.write(&0x04030201u32);
        
        let data = stream.data();
        assert_eq!(data, &[0x01, 0x02, 0x03, 0x04]);
        assert_eq!(stream.size(), 4);
    }

    #[test]
    fn test_data_stream_file_roundtrip() -> Result<(), Box<dyn std::error::Error>> {
        let temp_file = NamedTempFile::new()?;
        let file_path = temp_file.path();
        
        // Write data
        let mut out_stream = DataStreamOut::new();
        out_stream.write(&42u32);
        out_stream.write(&3.14f32);
        out_stream.write_to_file(file_path, true)?;
        
        // Read data back
        let mut in_stream = DataStreamIn::from_file(file_path, true)?;
        let int_val = in_stream.read::<u32>()?;
        let float_val = in_stream.read::<f32>()?;
        
        assert_eq!(int_val, 42);
        assert!((float_val - 3.14).abs() < f32::EPSILON);
        
        Ok(())
    }

    #[test]
    fn test_vec3_serialization() {
        let original = Vec3::new(1.0, 2.0, 3.0);
        
        let mut out_stream = DataStreamOut::new();
        out_stream.write_vec3(&original);
        
        let mut in_stream = DataStreamIn::from_bytes(out_stream.data().to_vec());
        let deserialized = in_stream.read_vec3().unwrap();
        
        assert_eq!(original, deserialized);
    }

    #[test]
    fn test_multiple_values() {
        let values = vec![1u32, 2, 3, 4, 5];
        
        let mut out_stream = DataStreamOut::new();
        out_stream.write_multiple(&values);
        
        let mut in_stream = DataStreamIn::from_bytes(out_stream.data().to_vec());
        let deserialized = in_stream.read_multiple::<u32>().unwrap();
        
        assert_eq!(values, deserialized);
    }

    #[test]
    fn test_position_operations() {
        let data = vec![0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08];
        let mut stream = DataStreamIn::from_bytes(data);
        
        assert_eq!(stream.position(), 0);
        
        let _ = stream.read::<u32>().unwrap();
        assert_eq!(stream.position(), 4);
        
        stream.set_position(2).unwrap();
        assert_eq!(stream.position(), 2);
        
        stream.skip(2).unwrap();
        assert_eq!(stream.position(), 4);
    }
}