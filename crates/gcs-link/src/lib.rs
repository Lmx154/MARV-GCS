pub mod session_folder;

use gcs_mavlink::{Access, Session, SessionConfig};
use gcs_transport::{Endpoint, OpenError};

pub fn access_of(endpoint: &Endpoint) -> Access {
    match endpoint {
        Endpoint::Serial { .. } => Access::Configure,
        Endpoint::Tcp { .. } => Access::Configure,
        Endpoint::Udp { .. } => Access::Operate,
    }
}

pub fn start_session(
    endpoint: &Endpoint,
    access: Access,
    wake: Box<dyn Fn() + Send + Sync>,
) -> Result<Session, OpenError> {
    let link = gcs_transport::open(endpoint)?;
    Ok(Session::start(
        link.reader,
        link.writer,
        SessionConfig {
            access,
            ..SessionConfig::default()
        },
        wake,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_endpoint_has_its_role() {
        let cases = [
            ("serial:/dev/ttyACM0:115200", Access::Configure),
            ("tcp:127.0.0.1:5760", Access::Configure),
            ("udp:0.0.0.0:14550", Access::Operate),
        ];
        for (text, access) in cases {
            let endpoint: Endpoint = text.parse().expect("endpoint");
            assert_eq!(access_of(&endpoint), access, "{text}");
        }
    }

    #[test]
    fn the_mission_commands_are_allowed_on_every_link_and_a_configure_command_is_not_on_udp() {
        use gcs_mavlink::Command;
        let udp: Endpoint = "udp:0.0.0.0:14550".parse().expect("endpoint");
        let operate = access_of(&udp);
        assert_eq!(operate, Access::Operate);
        for command in [
            Command::UploadMission {
                items: Vec::new(),
                return_height_m: 20.0,
            },
            Command::DownloadMission,
            Command::ClearMission,
        ] {
            assert!(operate.allows(command.access()), "{}", command.name());
        }
        assert!(!operate.allows(Command::CancelLogDownload.access()));
    }
}
