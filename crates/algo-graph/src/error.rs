use thiserror::Error;

#[derive(Debug, Error)]
pub enum GraphError {
    #[error("JSON parse error: {0}")]
    Parse(#[from] serde_json::Error),

    #[error("validation failed with {0} error(s)")]
    Validation(ValidationReport),

    #[error("evaluation error in node '{node_id}' (op '{op}'): {message}")]
    Eval {
        node_id: String,
        op: String,
        message: String,
    },
}

#[derive(Debug, Clone, serde::Serialize)]
pub struct ValidationIssue {
    pub code: &'static str,
    pub node_id: Option<String>,
    pub port: Option<String>,
    pub message: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub suggestion: Option<String>,
}

#[derive(Debug, Clone, Default, serde::Serialize)]
pub struct ValidationReport {
    pub valid: bool,
    pub issues: Vec<ValidationIssue>,
}

impl std::fmt::Display for ValidationReport {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.issues.len())?;
        for issue in &self.issues {
            write!(f, "\n  - [{}] {}", issue.code, issue.message)?;
            if let Some(hint) = &issue.suggestion {
                write!(f, " (hint: {hint})")?;
            }
        }
        Ok(())
    }
}

pub type Result<T> = std::result::Result<T, GraphError>;
