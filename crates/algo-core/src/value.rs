use std::fmt;

use glam::DVec3;
use serde::{Deserialize, Serialize};

use crate::brep::Brep;
use crate::building::Building;
use crate::drawing::Drawing;
use crate::error::{CoreError, Result};
use crate::geometry::{Mesh, Polyline};
use crate::load_case::LoadCase;
use crate::plane::Plane;

/// Static port/value type used for graph validation and catalog introspection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ValueType {
    Number,
    Int,
    Bool,
    Point,
    Vector,
    /// An origin and three square axes, for placing and measuring geometry.
    Plane,
    Curve,
    Mesh,
    Brep,
    /// Flat geometry on named layers, for DXF, SVG and PDF export.
    Drawing,
    /// Beams, columns, braces, walls and slabs with their materials, for IFC export.
    Building,
    /// A named set of loads for a structural analysis.
    LoadCase,
    /// A UTF-8 string, e.g. a script's source code or its printed log.
    Text,
    Any,
}

impl ValueType {
    /// Returns true if a wire outputting `self` can connect to an input expecting `target`.
    pub fn is_compatible_with(self, target: ValueType) -> bool {
        self == target
            || self == ValueType::Any
            || target == ValueType::Any
            || (self == ValueType::Int && target == ValueType::Number)
    }
}

impl fmt::Display for ValueType {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let s = match self {
            ValueType::Number => "number",
            ValueType::Int => "int",
            ValueType::Bool => "bool",
            ValueType::Point => "point",
            ValueType::Vector => "vector",
            ValueType::Plane => "plane",
            ValueType::Curve => "curve",
            ValueType::Mesh => "mesh",
            ValueType::Brep => "brep",
            ValueType::Drawing => "drawing",
            ValueType::Building => "building",
            ValueType::LoadCase => "load_case",
            ValueType::Text => "text",
            ValueType::Any => "any",
        };
        f.write_str(s)
    }
}

/// Runtime typed payload flowing through `DataTree<Value>` wires.
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    Number(f64),
    Int(i64),
    Bool(bool),
    Point(DVec3),
    Vector(DVec3),
    Plane(Plane),
    Curve(Polyline),
    Mesh(Mesh),
    Brep(Brep),
    Drawing(Drawing),
    Building(Building),
    LoadCase(LoadCase),
    Text(String),
}

impl Value {
    pub fn value_type(&self) -> ValueType {
        match self {
            Value::Number(_) => ValueType::Number,
            Value::Int(_) => ValueType::Int,
            Value::Bool(_) => ValueType::Bool,
            Value::Point(_) => ValueType::Point,
            Value::Vector(_) => ValueType::Vector,
            Value::Plane(_) => ValueType::Plane,
            Value::Curve(_) => ValueType::Curve,
            Value::Mesh(_) => ValueType::Mesh,
            Value::Brep(_) => ValueType::Brep,
            Value::Drawing(_) => ValueType::Drawing,
            Value::Building(_) => ValueType::Building,
            Value::LoadCase(_) => ValueType::LoadCase,
            Value::Text(_) => ValueType::Text,
        }
    }

    pub fn as_number(&self) -> Result<f64> {
        match self {
            Value::Number(n) => Ok(*n),
            Value::Int(i) => Ok(*i as f64),
            other => Err(CoreError::TypeMismatch {
                expected: "number".into(),
                actual: other.value_type().to_string(),
            }),
        }
    }

    pub fn as_int(&self) -> Result<i64> {
        match self {
            Value::Int(i) => Ok(*i),
            other => Err(CoreError::TypeMismatch {
                expected: "int".into(),
                actual: other.value_type().to_string(),
            }),
        }
    }

    pub fn as_bool(&self) -> Result<bool> {
        match self {
            Value::Bool(b) => Ok(*b),
            other => Err(CoreError::TypeMismatch {
                expected: "bool".into(),
                actual: other.value_type().to_string(),
            }),
        }
    }

    pub fn as_point(&self) -> Result<DVec3> {
        match self {
            Value::Point(p) => Ok(*p),
            other => Err(CoreError::TypeMismatch {
                expected: "point".into(),
                actual: other.value_type().to_string(),
            }),
        }
    }

    pub fn as_vector(&self) -> Result<DVec3> {
        match self {
            Value::Vector(v) => Ok(*v),
            other => Err(CoreError::TypeMismatch {
                expected: "vector".into(),
                actual: other.value_type().to_string(),
            }),
        }
    }

    pub fn as_plane(&self) -> Result<&Plane> {
        match self {
            Value::Plane(p) => Ok(p),
            other => Err(CoreError::TypeMismatch {
                expected: "plane".into(),
                actual: other.value_type().to_string(),
            }),
        }
    }

    pub fn as_curve(&self) -> Result<&Polyline> {
        match self {
            Value::Curve(c) => Ok(c),
            other => Err(CoreError::TypeMismatch {
                expected: "curve".into(),
                actual: other.value_type().to_string(),
            }),
        }
    }

    pub fn as_mesh(&self) -> Result<&Mesh> {
        match self {
            Value::Mesh(m) => Ok(m),
            other => Err(CoreError::TypeMismatch {
                expected: "mesh".into(),
                actual: other.value_type().to_string(),
            }),
        }
    }

    pub fn as_brep(&self) -> Result<&Brep> {
        match self {
            Value::Brep(b) => Ok(b),
            other => Err(CoreError::TypeMismatch {
                expected: "brep".into(),
                actual: other.value_type().to_string(),
            }),
        }
    }

    pub fn as_drawing(&self) -> Result<&Drawing> {
        match self {
            Value::Drawing(d) => Ok(d),
            other => Err(CoreError::TypeMismatch {
                expected: "drawing".into(),
                actual: other.value_type().to_string(),
            }),
        }
    }

    pub fn as_building(&self) -> Result<&Building> {
        match self {
            Value::Building(b) => Ok(b),
            other => Err(CoreError::TypeMismatch {
                expected: "building".into(),
                actual: other.value_type().to_string(),
            }),
        }
    }

    pub fn as_load_case(&self) -> Result<&LoadCase> {
        match self {
            Value::LoadCase(c) => Ok(c),
            other => Err(CoreError::TypeMismatch {
                expected: "load_case".into(),
                actual: other.value_type().to_string(),
            }),
        }
    }

    pub fn as_text(&self) -> Result<&str> {
        match self {
            Value::Text(t) => Ok(t),
            other => Err(CoreError::TypeMismatch {
                expected: "text".into(),
                actual: other.value_type().to_string(),
            }),
        }
    }
}
