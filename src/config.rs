//! Daemon configuration (design §8): TOML at /etc/wattsupdog/config.toml.

use serde::Deserialize;
use std::net::SocketAddr;
use std::path::Path;
use std::time::Duration;

#[derive(Debug, thiserror::Error)]
pub enum ConfigError {
    #[error("reading {path}: {source}")]
    Read {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("parsing {path}: {source}")]
    Parse {
        path: String,
        #[source]
        source: toml::de::Error,
    },
    #[error("poll intervals must be non-zero")]
    ZeroInterval,
    #[error("control.token must not be empty when [control] is present")]
    EmptyToken,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    #[serde(default = "default_device")]
    pub device: String,
    #[serde(default = "default_listen")]
    pub listen: SocketAddr,
    #[serde(default)]
    pub poll: PollConfig,
    /// Absent table → the control surface is disabled entirely.
    pub control: Option<ControlConfig>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PollConfig {
    #[serde(default = "default_fast")]
    pub fast_seconds: u64,
    #[serde(default = "default_slow")]
    pub slow_seconds: u64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ControlConfig {
    pub token: String,
    #[serde(default)]
    pub allow_dangerous: bool,
}

fn default_device() -> String {
    "/dev/ttyGenerac".into()
}

fn default_listen() -> SocketAddr {
    ([0, 0, 0, 0], 9127).into()
}

fn default_fast() -> u64 {
    2
}

fn default_slow() -> u64 {
    60
}

impl Default for PollConfig {
    fn default() -> Self {
        Self {
            fast_seconds: default_fast(),
            slow_seconds: default_slow(),
        }
    }
}

impl Config {
    pub fn load(path: &Path) -> Result<Self, ConfigError> {
        let text = std::fs::read_to_string(path).map_err(|source| ConfigError::Read {
            path: path.display().to_string(),
            source,
        })?;
        let config: Self = toml::from_str(&text).map_err(|source| ConfigError::Parse {
            path: path.display().to_string(),
            source,
        })?;
        config.validate()
    }

    fn validate(self) -> Result<Self, ConfigError> {
        if self.poll.fast_seconds == 0 || self.poll.slow_seconds == 0 {
            return Err(ConfigError::ZeroInterval);
        }
        if self.control.as_ref().is_some_and(|c| c.token.is_empty()) {
            return Err(ConfigError::EmptyToken);
        }
        Ok(self)
    }

    pub fn fast_interval(&self) -> Duration {
        Duration::from_secs(self.poll.fast_seconds)
    }

    pub fn slow_interval(&self) -> Duration {
        Duration::from_secs(self.poll.slow_seconds)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn minimal_config_gets_defaults() {
        let config: Config = toml::from_str("").expect("empty config is valid");
        let config = config.validate().expect("defaults validate");
        assert_eq!(config.device, "/dev/ttyGenerac");
        assert_eq!(config.listen.port(), 9127);
        assert_eq!(config.poll.fast_seconds, 2);
        assert!(config.control.is_none());
    }

    #[test]
    fn control_requires_token() {
        let config: Config = toml::from_str("[control]\ntoken = \"\"\n").expect("parses");
        assert!(matches!(config.validate(), Err(ConfigError::EmptyToken)));
    }

    #[test]
    fn unknown_keys_are_rejected() {
        assert!(toml::from_str::<Config>("devcie = \"/dev/x\"\n").is_err());
    }
}
