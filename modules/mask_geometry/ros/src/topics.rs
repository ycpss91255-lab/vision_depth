//! Topic names of a node's ports, taken from parameters (doc/node-spec.md,
//! "topic 名稱覆蓋").
//!
//! The name of port `<port>` is the mandatory parameter
//! `topics.<input|output>.<port>`; its default (`~/input/<port>`,
//! `~/output/<port>`) lives in the repo parameter file, never in code. The
//! value is handed to rcl as is, so rcl expands `~`, and a remap rule
//! `-r ~/input/<port>:=...` only matches while the parameter keeps that
//! default: `-p` wins over `-r` without any merge logic here.

use std::fmt;
use std::sync::Arc;

use rclrs::{DeclarationError, MandatoryParameter, Node};

/// The topic name of one port, plus the parameter it was read from.
///
/// Keeps the parameter declared: rclrs undeclares a parameter when its
/// handle is dropped, so hold the `Topic` as long as the node uses it.
pub struct Topic {
    name: Arc<str>,
    _param: MandatoryParameter<Arc<str>>,
}

impl Topic {
    /// The parameter value, e.g. `~/input/data`, to pass to rcl unchanged.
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

/// The topic parameter could not be declared (e.g. no value in any
/// parameter file nor on the command line).
#[derive(Debug)]
pub struct TopicError {
    param: String,
    source: DeclarationError,
}

impl TopicError {
    /// Full parameter name, e.g. `topics.input.data`.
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

/// Topic of input port `port`, from parameter `topics.input.<port>`.
pub fn input(node: &Node, port: &str) -> Result<Topic, TopicError> {
    declare(node, "input", port)
}

/// Topic of output port `port`, from parameter `topics.output.<port>`.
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
