use crate::telemetry::TelemetryMessage;

pub fn format_state(m: &TelemetryMessage) -> String {
    format!(
        "pos=({:.2},{:.2},{:.2}) vel=({:.2},{:.2},{:.2}) seq={}",
        m.position[0], m.position[1], m.position[2],
        m.velocity[0], m.velocity[1], m.velocity[2],
        m.seq
    )
}
