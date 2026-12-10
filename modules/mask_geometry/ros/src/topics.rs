use std::fmt;
use std::sync::Arc;

use rclrs::{DeclarationError, MandatoryParameter, Node};

pub struct Topic {
    name: Arc<str>,
    _param: MandatoryParameter<Arc<str>>,
}

impl Topic {
    pub fn as_str(&self) -> &str {
        &self.name
    }
}

impl fmt::Display for Topic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.name)
    }
}

impl fmt::Debug for Topic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Topic").field(&self.name).finish()
    }
}

#[derive(Debug)]
pub struct TopicError {
    param: String,
    source: DeclarationError,
}

impl TopicError {
    pub fn param(&self) -> &str {
        &self.param
    }
}

impl fmt::Display for TopicError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "topic parameter '{}': {}", self.param, self.source)
    }
}

impl std::error::Error for TopicError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        Some(&self.source)
    }
}

pub fn input(node: &Node, port: &str) -> Result<Topic, TopicError> {
    declare(node, "input", port)
}

pub fn output(node: &Node, port: &str) -> Result<Topic, TopicError> {
    declare(node, "output", port)
}

fn declare(node: &Node, dir: &str, port: &str) -> Result<Topic, TopicError> {
    let param = format!("topics.{dir}.{port}");
    match node
        .declare_parameter::<Arc<str>>(param.as_str())
        .mandatory()
    {
        Ok(p) => Ok(Topic {
            name: p.get(),
            _param: p,
        }),
        Err(source) => Err(TopicError { param, source }),
    }
}
