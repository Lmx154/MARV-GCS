mod endpoint;
mod serial;
mod tcp;
mod udp;

use std::io;
use std::time::Duration;

pub use endpoint::{DEFAULT_BAUD, Endpoint, ParseEndpointError};
pub use serial::{PortInfo, UsbInfo, list_serial_ports};

pub const READ_TIMEOUT: Duration = Duration::from_millis(100);

pub struct Link {
    pub reader: Box<dyn io::Read + Send>,
    pub writer: Box<dyn io::Write + Send>,
}

#[derive(Debug)]
pub struct OpenError {
    endpoint: String,
    source: Box<dyn std::error::Error + Send + Sync>,
}

impl OpenError {
    pub(crate) fn new(
        endpoint: &Endpoint,
        source: impl Into<Box<dyn std::error::Error + Send + Sync>>,
    ) -> Self {
        OpenError {
            endpoint: endpoint.to_string(),
            source: source.into(),
        }
    }

    pub fn endpoint(&self) -> &str {
        &self.endpoint
    }
}

impl std::fmt::Display for OpenError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "cannot open {}: {}", self.endpoint, self.source)
    }
}

impl std::error::Error for OpenError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        Some(self.source.as_ref())
    }
}

pub fn open(endpoint: &Endpoint) -> Result<Link, OpenError> {
    match endpoint {
        Endpoint::Serial { path, baud } => serial::open(endpoint, path, *baud),
        Endpoint::Tcp { addr } => tcp::open(endpoint, addr),
        Endpoint::Udp { bind } => udp::open(endpoint, *bind),
    }
}

pub(crate) struct Reader<R>(pub(crate) R);

impl<R: io::Read> io::Read for Reader<R> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        loop {
            match self.0.read(buf) {
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                    return Err(io::Error::new(io::ErrorKind::TimedOut, "read timed out"));
                }
                other => return other,
            }
        }
    }
}
