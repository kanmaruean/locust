use thiserror::Error;

#[derive(Debug, Error)]
pub enum CoreError {
    #[error("invalid geometry parameter: {0}")]
    InvalidParameter(String),

    #[error("mesh index out of bounds: face {face_index} references vertex {vertex_index}, but mesh only has {vertex_count} vertices")]
    MeshIndexOutOfBounds {
        face_index: usize,
        vertex_index: usize,
        vertex_count: usize,
    },

    #[error("non-finite coordinate detected in {context}")]
    NonFiniteCoordinate { context: &'static str },

    #[error("mesh vertex count exceeded u32::MAX")]
    VertexOverflow,

    #[error("type mismatch: expected {expected}, got {actual}")]
    TypeMismatch { expected: String, actual: String },

    #[error("script error: {0}")]
    Script(String),

    #[error("I/O error during export: {0}")]
    Io(#[from] std::io::Error),
}

pub type Result<T> = std::result::Result<T, CoreError>;
