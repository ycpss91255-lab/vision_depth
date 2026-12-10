use std::fmt;
use std::sync::Arc;

use rclrs::{MandatoryParameter, Node, ParameterVariant, QoSProfile};

pub struct PortQos {
    profile: QoSProfile,
    _reliability: MandatoryParameter<Arc<str>>,
    _durability: MandatoryParameter<Arc<str>>,
    _history: MandatoryParameter<Arc<str>>,
    _depth: MandatoryParameter<i64>,
}

impl PortQos {
    pub fn profile(&self) -> QoSProfile {
        self.profile
    }
}

impl fmt::Debug for PortQos {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("PortQos").field(&self.profile).finish()
    }
}

#[derive(Debug)]
pub struct QosError {
    param: String,
    reason: String,
}

impl QosError {
    pub fn param(&self) -> &str {
        &self.param
    }
}

impl fmt::Display for QosError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "QoS parameter '{}': {}", self.param, self.reason)
    }
}

impl std::error::Error for QosError {}

pub fn input(node: &Node, port: &str) -> Result<PortQos, QosError> {
    declare(node, "input", port)
}

pub fn output(node: &Node, port: &str) -> Result<PortQos, QosError> {
    declare(node, "output", port)
}

fn declare(node: &Node, dir: &str, port: &str) -> Result<PortQos, QosError> {
    let base = format!("qos.{dir}.{port}");
    let reliability = mandatory::<Arc<str>>(node, format!("{base}.reliability"))?;
    let durability = mandatory::<Arc<str>>(node, format!("{base}.durability"))?;
    let history = mandatory::<Arc<str>>(node, format!("{base}.history"))?;
    let depth = mandatory::<i64>(node, format!("{base}.depth"))?;

    let mut profile = QoSProfile::topics_default();
    profile = match &*reliability.param.get() {
        "reliable" => profile.reliable(),
        "best_effort" => profile.best_effort(),
        v => return Err(reliability.invalid(v, "reliable | best_effort")),
    };
    profile = match &*durability.param.get() {
        "volatile" => profile.volatile(),
        "transient_local" => profile.transient_local(),
        v => return Err(durability.invalid(v, "volatile | transient_local")),
    };
    let depth_value = depth.param.get();
    let depth_u32 = u32::try_from(depth_value)
        .ok()
        .filter(|d| *d >= 1)
        .ok_or_else(|| QosError {
            param: depth.name.clone(),
            reason: format!("invalid value {depth_value} (expected an integer >= 1)"),
        })?;
    profile = match &*history.param.get() {
        "keep_last" => profile.keep_last(depth_u32),
        "keep_all" => profile.keep_all(),
        v => return Err(history.invalid(v, "keep_last | keep_all")),
    };

    Ok(PortQos {
        profile,
        _reliability: reliability.param,
        _durability: durability.param,
        _history: history.param,
        _depth: depth.param,
    })
}

struct Named<T: ParameterVariant> {
    name: String,
    param: MandatoryParameter<T>,
}

impl<T: ParameterVariant> Named<T> {
    fn invalid(&self, value: &str, expected: &str) -> QosError {
        QosError {
            param: self.name.clone(),
            reason: format!("invalid value '{value}' (expected {expected})"),
        }
    }
}

fn mandatory<T: ParameterVariant + 'static>(
    node: &Node,
    name: String,
) -> Result<Named<T>, QosError> {
    match node.declare_parameter::<T>(name.as_str()).mandatory() {
        Ok(param) => Ok(Named { name, param }),
        Err(e) => Err(QosError {
            param: name,
            reason: e.to_string(),
        }),
    }
}
