//! CAN controller state and error counters shared by the transports.

/// State of the CAN controller (ISO 11898 fault confinement).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub enum BusState {
    /// The transport cannot tell (e.g. a serial dongle that hides error frames).
    #[default]
    Unknown,
    /// Normal operation.
    ErrorActive,
    /// An error counter reached the warning level (96).
    ErrorWarning,
    /// An error counter reached 128: frames are still sent, but typically
    /// nobody acknowledges them (motor unpowered / disconnected) or the bus is
    /// very noisy.
    ErrorPassive,
    /// The controller disconnected itself from the bus; nothing can be sent or
    /// received until it is restarted.
    BusOff,
}

/// Error and drop counters of a transport.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct TransportStats {
    /// Received frames dropped because their DLC was not 8.
    pub dropped_frames: u64,
    /// Data frames discarded while the controller was bus-off.
    pub discarded_while_bus_off: u64,
    /// Error frames received.
    pub error_frames: u64,
    /// Transmissions not acknowledged by any node.
    pub ack_errors: u64,
    /// Transmit timeouts reported by the driver.
    pub tx_timeouts: u64,
    /// Transitions into bus-off.
    pub bus_off_events: u64,
    /// Controller restarts (bus-off recovery).
    pub restarts: u64,
}
