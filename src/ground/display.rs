use crate::telemetry::TelemetryMessage;

pub fn format_state(msg: &TelemetryMessage) -> String {
    format!(
        "pos=({:.2},{:.2},{:.2}) vel=({:.2},{:.2},{:.2}) seq={}",
        msg.position[0],
        msg.position[1],
        msg.position[2],
        msg.velocity[0],
        msg.velocity[1],
        msg.velocity[2],
        msg.seq
    )
}
