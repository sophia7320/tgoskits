//! ESP32-S31 ESP-Hosted shared-memory transport and HCI helpers.
//!
//! This module is hardware-independent Rust protocol code. The OS maps the
//! shared SRAM block and doorbell window and drives the transport from a
//! kernel worker; the HCI character device in Starry exposes the H4 stream to
//! userspace.

pub mod hci;
pub mod shm;
