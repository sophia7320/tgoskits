//! ESP32-S31 ESP-Hosted HCI endpoint exposed as `/dev/hci0`.
//!
//! The `/dev/hci0` worker owns only the H4 character-device queues and the
//! HCI self-test. The shared-memory transport, boot event and CLIC input 35
//! stay owned by the probed Wi-Fi device; this endpoint reaches them through
//! the shared `HciHandle` and dispatches frames by `if_type`.

use alloc::{collections::VecDeque, string::String, sync::Arc, vec::Vec};
use core::time::Duration;

use ax_atomic::{AtomicBool, Ordering};

use ax_driver::esp_hosted::{
    HciHandle, HciSendError,
    hci::{
        self, H4_ACL, H4_COMMAND, H4_EVENT, HciEvent, OPC_LE_READ_BUFFER_SIZE, OPC_READ_BD_ADDR,
        OPC_READ_LOCAL_VERSION, OPC_RESET,
    },
};
use axfs_ng_vfs::{NodeFlags, VfsError, VfsResult};
use axpoll::{ExclusiveRegistrationSink, IoEvents, Pollable, SharedRegistrationSink};
use axpoll_set::PollSet;

use crate::{device::DeviceDriver, sync::RawSpinLock};

const TX_QUEUE_MAX: usize = 64;
const RX_QUEUE_MAX: usize = 256;
const SELF_TEST_TIMEOUT_MS: u64 = 1_000;
const STATS_INTERVAL_MS: u64 = 30_000;

static DEVICE: ax_lazyinit::OnceLock<Arc<HciDevice>> = ax_lazyinit::OnceLock::new();

struct HciState {
    ready: bool,
    tx: VecDeque<Vec<u8>>,
    rx: VecDeque<Vec<u8>>,
}

/// `/dev/hci0` character device and HCI packet queues.
pub(crate) struct HciDevice {
    state: RawSpinLock<HciState>,
    waiters: PollSet,
    present: AtomicBool,
}

impl HciDevice {
    fn new() -> Self {
        Self {
            state: RawSpinLock::new(HciState {
                ready: false,
                tx: VecDeque::new(),
                rx: VecDeque::new(),
            }),
            waiters: PollSet::new(),
            present: AtomicBool::new(false),
        }
    }

    fn set_present(&self) {
        self.present.store(true, Ordering::Release);
    }

    fn set_ready(&self) {
        let changed = {
            let mut state = self.state.lock_irqsave();
            let changed = !state.ready;
            state.ready = true;
            changed
        };
        if changed {
            // SAFETY: worker runs in task context after publishing `ready`.
            unsafe { self.waiters.wake(IoEvents::OUT) };
        }
    }

    fn push_rx(&self, packet: Vec<u8>) -> bool {
        let accepted = {
            let mut state = self.state.lock_irqsave();
            if state.rx.len() < RX_QUEUE_MAX {
                state.rx.push_back(packet);
                true
            } else {
                false
            }
        };
        if accepted {
            // SAFETY: worker runs in task context after queueing the packet.
            unsafe { self.waiters.wake(IoEvents::IN) };
        }
        accepted
    }

    fn pop_tx(&self) -> Option<Vec<u8>> {
        let packet = self.state.lock_irqsave().tx.pop_front();
        if packet.is_some() {
            // SAFETY: worker runs in task context after freeing queue space.
            unsafe { self.waiters.wake(IoEvents::OUT) };
        }
        packet
    }

    fn push_tx_front(&self, packet: Vec<u8>) {
        self.state.lock_irqsave().tx.push_front(packet);
    }

    fn push_tx(&self, packet: Vec<u8>) -> bool {
        let mut state = self.state.lock_irqsave();
        if !state.ready || state.tx.len() >= TX_QUEUE_MAX {
            return false;
        }
        state.tx.push_back(packet);
        true
    }

    fn wake_io(&self, events: IoEvents) {
        // SAFETY: called from the worker thread after publishing queue state.
        unsafe { self.waiters.wake(events) };
    }
}

/// Returns the shared `/dev/hci0` device instance.
pub(crate) fn device() -> Arc<HciDevice> {
    DEVICE.call_once(|| Arc::new(HciDevice::new())).clone()
}

/// Returns true when the running board is an ESP32-S31.
pub(crate) fn supported() -> bool {
    rdrive::with_fdt(|fdt| {
        fdt.node(fdt.root_id())
            .is_some_and(|node| node.compatibles().any(|name| name == "espressif,esp32s31"))
    })
    .unwrap_or(false)
}

/// Starts the `/dev/hci0` worker once the shared ESP-Hosted device probed.
pub(crate) fn start() {
    if !supported() {
        return;
    }
    let Some(shared) = ax_driver::esp_hosted::hci_device() else {
        warn!("ESP32-S31 HCI: ESP-Hosted shared transport has not probed");
        return;
    };
    let dev = device();
    dev.set_present();
    match crate::task::kernel_thread_builder(String::from("esp32s31-hci")).spawn(move || {
        run_worker(dev, shared);
    }) {
        Ok(_) => info!("ESP32-S31 HCI worker started"),
        Err(error) => warn!("failed to spawn ESP32-S31 HCI worker: {error}"),
    }
}

impl DeviceDriver for HciDevice {
    fn open(&self, _exclusive: bool) -> VfsResult<()> {
        if self.present.load(Ordering::Acquire)
            || ax_driver::esp_hosted::hci_device().is_some()
        {
            Ok(())
        } else {
            Err(VfsError::NoSuchDevice)
        }
    }

    fn read_at(&self, buf: &mut [u8], _offset: u64) -> VfsResult<usize> {
        let mut state = self.state.lock_irqsave();
        let Some(front) = state.rx.front() else {
            return Err(VfsError::WouldBlock);
        };
        if buf.len() < front.len() {
            return Err(VfsError::InvalidInput);
        }
        let len = front.len();
        buf[..len].copy_from_slice(front);
        state.rx.pop_front();
        Ok(len)
    }

    fn write_at(&self, buf: &[u8], _offset: u64) -> VfsResult<usize> {
        let Some((h4, total)) = hci::packet_len(buf) else {
            return Err(VfsError::InvalidInput);
        };
        if h4 != H4_COMMAND && h4 != H4_ACL {
            return Err(VfsError::InvalidInput);
        }
        if self.push_tx(buf[..total].to_vec()) {
            Ok(total)
        } else {
            Err(VfsError::WouldBlock)
        }
    }

    fn as_pollable(&self) -> Option<&dyn Pollable> {
        Some(self)
    }

    fn flags(&self) -> NodeFlags {
        // Each read/write carries one H4 packet.  Without PACKET the generic
        // stream reader concatenates queued HCI frames into one read.
        NodeFlags::NON_CACHEABLE | NodeFlags::STREAM | NodeFlags::PACKET
    }
}

impl Pollable for HciDevice {
    fn poll(&self) -> IoEvents {
        let state = self.state.lock_irqsave();
        let mut events = IoEvents::empty();
        if state.ready {
            events.set(IoEvents::IN, !state.rx.is_empty());
            events.set(IoEvents::OUT, state.tx.len() < TX_QUEUE_MAX);
        }
        events
    }

    unsafe fn register_shared(&self, sink: &mut dyn SharedRegistrationSink, events: IoEvents) {
        let watch = events & (IoEvents::IN | IoEvents::OUT);
        if watch.is_empty() {
            return;
        }
        // SAFETY: forwarding the caller's registration interests verbatim.
        unsafe { sink.register_shared(&self.waiters, watch) };
        let ready = self.poll() & watch;
        if !ready.is_empty() {
            // SAFETY: called from task context while arming the poll waiter.
            unsafe { self.waiters.wake(ready) };
        }
    }

    unsafe fn register_exclusive(
        &self,
        sink: &mut dyn ExclusiveRegistrationSink,
        events: IoEvents,
    ) {
        let watch = events & (IoEvents::IN | IoEvents::OUT);
        if watch.is_empty() {
            return;
        }
        // SAFETY: forwarding the caller's registration interests verbatim.
        unsafe { sink.register_exclusive(&self.waiters, watch) };
        let ready = self.poll() & watch;
        if !ready.is_empty() {
            // SAFETY: called from task context while arming the poll waiter.
            unsafe { self.waiters.wake(ready) };
        }
    }
}

fn monotonic_ms() -> u64 {
    ax_runtime::hal::time::monotonic_time_nanos() / 1_000_000
}

#[derive(Debug)]
struct CommandReply {
    status: u8,
    return_params: Vec<u8>,
}

fn send_command(
    shared: &HciHandle,
    opcode: u16,
    params: &[u8],
) -> Result<(), HciSendError> {
    let packet = hci::command(opcode, params);
    let mut h4 = Vec::with_capacity(1 + packet.data.len());
    h4.push(packet.h4_type);
    h4.extend_from_slice(&packet.data);
    shared.send_h4(&h4)
}

fn poll_event(shared: &HciHandle) -> Option<Vec<u8>> {
    shared.pump(32);
    while let Some(packet) = shared.take_rx() {
        if packet.first() == Some(&H4_EVENT) {
            return Some(packet[1..].to_vec());
        }
    }
    None
}

fn wait_command_complete(
    shared: &HciHandle,
    opcode: u16,
    timeout_ms: u64,
) -> Option<CommandReply> {
    let start = monotonic_ms();
    loop {
        if let Some(event) = poll_event(shared)
            && let Some(parsed) = hci::parse_event(&event)
        {
            match parsed {
                HciEvent::CommandComplete {
                    opcode: complete_opcode,
                    status,
                    return_params,
                    ..
                } if complete_opcode == opcode => {
                    return Some(CommandReply {
                        status,
                        return_params: return_params.to_vec(),
                    });
                }
                HciEvent::CommandStatus {
                    status,
                    opcode: status_opcode,
                    ..
                } if status_opcode == opcode => {
                    return Some(CommandReply {
                        status,
                        return_params: Vec::new(),
                    });
                }
                _ => {}
            }
        }
        if monotonic_ms().saturating_sub(start) >= timeout_ms {
            return None;
        }
        crate::task::sleep(Duration::from_millis(1));
    }
}

fn hci_self_test(shared: &HciHandle) {
    // Reset
    match send_command(shared, OPC_RESET, &[]) {
        Ok(()) => match wait_command_complete(shared, OPC_RESET, SELF_TEST_TIMEOUT_MS) {
            Some(reply) if reply.status == 0 => info!("ESP32-S31 HCI Reset complete"),
            Some(reply) => warn!("ESP32-S31 HCI Reset status={:#x}", reply.status),
            None => warn!("ESP32-S31 HCI Reset timeout"),
        },
        Err(error) => warn!("ESP32-S31 HCI Reset send failed: {error:?}"),
    }
    // Read Local Version Information
    match send_command(shared, OPC_READ_LOCAL_VERSION, &[]) {
        Ok(()) => match wait_command_complete(
            shared,
            OPC_READ_LOCAL_VERSION,
            SELF_TEST_TIMEOUT_MS,
        ) {
            Some(reply) if reply.status == 0 && reply.return_params.len() >= 8 => {
                let params = &reply.return_params;
                info!(
                    "ESP32-S31 HCI local version: hci={:#x} lmp={:#x} manufacturer={:#06x}",
                    params[0],
                    params[3],
                    u16::from_le_bytes([params[4], params[5]]),
                );
            }
            Some(reply) => warn!(
                "ESP32-S31 HCI Read Local Version status={:#x} len={}",
                reply.status,
                reply.return_params.len()
            ),
            None => warn!("ESP32-S31 HCI Read Local Version timeout"),
        },
        Err(error) => warn!("ESP32-S31 HCI Read Local Version send failed: {error:?}"),
    }
    // Read BD_ADDR
    match send_command(shared, OPC_READ_BD_ADDR, &[]) {
        Ok(()) => match wait_command_complete(shared, OPC_READ_BD_ADDR, SELF_TEST_TIMEOUT_MS) {
            Some(reply) if reply.status == 0 && reply.return_params.len() >= 6 => {
                let addr = &reply.return_params;
                info!(
                    "ESP32-S31 HCI BD_ADDR={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
                    addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]
                );
            }
            Some(reply) => warn!(
                "ESP32-S31 HCI Read BD_ADDR status={:#x} len={}",
                reply.status,
                reply.return_params.len()
            ),
            None => warn!("ESP32-S31 HCI Read BD_ADDR timeout"),
        },
        Err(error) => warn!("ESP32-S31 HCI Read BD_ADDR send failed: {error:?}"),
    }
    // LE Read Buffer Size (reported for the userspace peripheral app).
    match send_command(shared, OPC_LE_READ_BUFFER_SIZE, &[]) {
        Ok(()) => match wait_command_complete(
            shared,
            OPC_LE_READ_BUFFER_SIZE,
            SELF_TEST_TIMEOUT_MS,
        ) {
            Some(reply) if reply.status == 0 && reply.return_params.len() >= 3 => {
                let params = &reply.return_params;
                info!(
                    "ESP32-S31 HCI LE buffers: mtu={} packets={}",
                    u16::from_le_bytes([params[0], params[1]]),
                    params[2]
                );
            }
            Some(reply) => warn!(
                "ESP32-S31 HCI LE Read Buffer Size status={:#x}",
                reply.status
            ),
            None => warn!("ESP32-S31 HCI LE Read Buffer Size timeout"),
        },
        Err(error) => warn!("ESP32-S31 HCI LE Read Buffer Size send failed: {error:?}"),
    }
}

fn run_worker(dev: Arc<HciDevice>, shared: HciHandle) {
    hci_self_test(&shared);
    dev.set_ready();
    info!(
        "ESP32-S31 HCI /dev/hci0 ready (checksum={})",
        shared.checksum_enabled()
    );

    let mut last_stats = monotonic_ms();
    let mut run_tx: u64 = 0;
    let mut run_rx: u64 = 0;
    let mut rx_dropped: u64 = 0;

    loop {
        let mut woke = IoEvents::empty();
        // Move userspace H4 packets into the shared transport ring.
        while let Some(packet) = dev.pop_tx() {
            match shared.send_h4(&packet) {
                Ok(()) => {
                    run_tx += 1;
                    woke |= IoEvents::OUT;
                }
                Err(HciSendError::Full) => {
                    dev.push_tx_front(packet);
                    break;
                }
                Err(error) => {
                    warn!("ESP32-S31 HCI: TX frame error: {error:?}");
                    break;
                }
            }
        }

        // Drain firmware frames through the shared dispatcher and move the
        // `IF_HCI` payloads into `/dev/hci0`.
        shared.pump(64);
        while let Some(packet) = shared.take_rx() {
            run_rx += 1;
            if dev.push_rx(packet) {
                woke |= IoEvents::IN;
            } else {
                rx_dropped += 1;
            }
        }
        if !woke.is_empty() {
            dev.wake_io(woke);
        }

        let now = monotonic_ms();
        if now.saturating_sub(last_stats) >= STATS_INTERVAL_MS {
            info!(
                "ESP32-S31 HCI stats: dev_tx={} dev_rx={} dropped={}",
                run_tx, run_rx, rx_dropped,
            );
            last_stats = now;
        }
        crate::task::sleep(Duration::from_millis(1));
    }
}
