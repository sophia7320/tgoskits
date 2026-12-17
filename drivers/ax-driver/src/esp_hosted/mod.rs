//! ESP32-S31 ESP-Hosted platform glue for the shared transport and HCI codec.
//!
//! The single shared-memory transport and CLIC input 35 owner is the Wi-Fi
//! network device probed from the `esp,esp32s31-hosted-shm` node. That probe
//! publishes a cloned [`HciHandle`] here; the `/dev/hci0` worker submits H4
//! packets and drains `IF_HCI` frames through the same transport instead of
//! mapping the shared block or claiming the doorbell IRQ a second time.

pub mod hci;

use ax_lazyinit::OnceLock;
pub use esp32s31_hosted::{HciHandle, HciSendError};

static HCI0: OnceLock<HciHandle> = OnceLock::new();

/// Publishes the probed device's HCI endpoint once for `/dev/hci0`.
pub fn publish_hci(handle: HciHandle) {
    let _ = HCI0.call_once(|| handle);
}

/// Returns the shared HCI endpoint after the ESP-Hosted device has probed.
pub fn hci_device() -> Option<HciHandle> {
    HCI0.get().cloned()
}
