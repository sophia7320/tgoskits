//! ESP32-S31 ESP-Hosted HCI transport and `/dev/hci0`.
//!
//! A single kernel worker owns the shared-memory rings and the doorbell
//! interrupt, runs a short HCI self-test, then moves H4 packets between the
//! firmware transport and the `/dev/hci0` character queues.

use alloc::{collections::VecDeque, string::String, sync::Arc, vec, vec::Vec};
use core::time::Duration;

use ax_atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};

use ax_driver::esp_hosted::{
    hci::{self, H4_EVENT, HciEvent, OPC_LE_READ_BUFFER_SIZE, OPC_READ_BD_ADDR, OPC_READ_LOCAL_VERSION, OPC_RESET},
    shm::{
        self, BootInfo, DOORBELL_BASE, DOORBELL_SIZE, DOORBELL_TO_HOST, FRAME_HEADER_LEN,
        FrameHeader, IF_HCI, IF_INTERNAL, PACKET_TYPE_EVENT, SHM_BASE, SHM_SIZE, ShmError,
        ShmTransport, TO_FW_FRAME_MAX, TO_HOST_FRAME_MAX, parse_header,
    },
};
use ax_runtime::hal::irq::{
    CPU_LOCAL_IRQ_DOMAIN, HwIrq, IrqId, IrqRequest, IrqReturn, request_irq,
};
use axfs_ng_vfs::{NodeFlags, VfsError, VfsResult};
use axpoll::{ExclusiveRegistrationSink, IoEvents, Pollable, SharedRegistrationSink};
use axpoll_set::PollSet;

use crate::{device::DeviceDriver, sync::RawSpinLock};

const TX_QUEUE_MAX: usize = 64;
const RX_QUEUE_MAX: usize = 256;
const HCI_ULP_CLIC_INPUT: usize = 35;
const SELF_TEST_TIMEOUT_MS: u64 = 1_000;
const BOOT_WAIT_MS: u64 = 500;
const STATS_INTERVAL_MS: u64 = 30_000;

static DEVICE: ax_lazyinit::OnceLock<Arc<HciDevice>> = ax_lazyinit::OnceLock::new();
static DOORBELL_ADDR: AtomicUsize = AtomicUsize::new(0);
static IRQ_COUNT: AtomicU64 = AtomicU64::new(0);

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

    fn set_ready(&self) {
        let changed = {
            let mut state = self.state.lock_irqsave();
            let changed = !state.ready;
            state.ready = true;
            changed
        };
        self.present.store(true, Ordering::Release);
        if changed {
            // SAFETY: worker runs in task context after publishing `ready`.
            unsafe { self.waiters.wake(IoEvents::OUT) };
        }
    }

    fn push_rx(&self, packet: &[u8]) -> bool {
        let accepted = {
            let mut state = self.state.lock_irqsave();
            if state.rx.len() >= RX_QUEUE_MAX {
                false
            } else {
                state.rx.push_back(packet.to_vec());
                true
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
    rdrive::fdt_root_compatible("espressif,esp32s31")
}

/// Starts the ESP-Hosted HCI worker on the ESP32-S31 board.
pub(crate) fn start() {
    if !supported() {
        return;
    }
    let dev = device();
    match crate::task::kernel_thread_builder(String::from("esp32s31-hci")).spawn(move || {
        run_worker(dev);
    }) {
        Ok(_) => info!("ESP32-S31 HCI worker started"),
        Err(error) => warn!("failed to spawn ESP32-S31 HCI worker: {error}"),
    }
}

impl DeviceDriver for HciDevice {
    fn open(&self, _exclusive: bool) -> VfsResult<()> {
        if self.present.load(Ordering::Acquire) {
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
        if h4 != 0x01 && h4 != 0x02 {
            return Err(VfsError::InvalidInput);
        }
        // encode_hci_frame prefixes the ESP-Hosted header and stores the H4
        // payload length as u16; reject packets the worker cannot frame.
        let payload_len = total - 1;
        if payload_len > u16::MAX as usize || FRAME_HEADER_LEN + payload_len > TO_FW_FRAME_MAX {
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

enum PolledFrame<'a> {
    Frame {
        header: FrameHeader,
        payload: &'a [u8],
    },
    Malformed(usize),
    Empty,
    BadFrame(usize),
    BufferTooSmall(usize),
    NotReady,
}

fn poll_frame<'a>(transport: &mut ShmTransport, rx_buf: &'a mut [u8]) -> PolledFrame<'a> {
    match transport.recv_frame(rx_buf) {
        Ok(Some(len)) => {
            let frame = &rx_buf[..len];
            let Some(header) = parse_header(frame) else {
                return PolledFrame::Malformed(len);
            };
            let Some(payload) = header.payload(frame) else {
                return PolledFrame::Malformed(len);
            };
            PolledFrame::Frame { header, payload }
        }
        Ok(None) => PolledFrame::Empty,
        Err(ShmError::BadFrame(len)) => PolledFrame::BadFrame(len),
        Err(ShmError::BufferTooSmall(len)) => PolledFrame::BufferTooSmall(len),
        Err(ShmError::NotReady { .. }) => PolledFrame::NotReady,
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum FrameKind {
    Hci,
    Internal,
    Ignored,
}

fn dispatch_frame(
    transport: &mut ShmTransport,
    header: FrameHeader,
    payload: &[u8],
) -> FrameKind {
    match header.if_type {
        IF_HCI if !payload.is_empty() => FrameKind::Hci,
        IF_INTERNAL if header.packet_type == PACKET_TYPE_EVENT => {
            handle_internal(transport, header, payload);
            FrameKind::Internal
        }
        _ => FrameKind::Ignored,
    }
}

fn drain_frames(transport: &mut ShmTransport, rx_buf: &mut [u8]) -> Vec<u8> {
    // Returns one HCI event payload (starting at event code) if found.
    let mut event = Vec::new();
    loop {
        match poll_frame(transport, rx_buf) {
            PolledFrame::Frame { header, payload } => {
                if dispatch_frame(transport, header, payload) == FrameKind::Hci
                    && payload[0] == H4_EVENT
                {
                    event = payload[1..].to_vec();
                    break;
                }
            }
            PolledFrame::Malformed(len) => {
                warn!("ESP32-S31 HCI: malformed transport frame dropped (len={len})");
            }
            PolledFrame::Empty | PolledFrame::NotReady => break,
            PolledFrame::BadFrame(len) => {
                warn!("ESP32-S31 HCI: bad ring record length {len}");
                break;
            }
            PolledFrame::BufferTooSmall(len) => {
                warn!("ESP32-S31 HCI: RX frame too large ({len})");
            }
        }
    }
    event
}

fn handle_internal(transport: &mut ShmTransport, header: FrameHeader, payload: &[u8]) {
    if header.if_type != IF_INTERNAL || header.packet_type != PACKET_TYPE_EVENT {
        return;
    }
    let Some(info) = BootInfo::parse(payload) else {
        return;
    };
    transport.set_checksum_enabled(info.checksum_enabled());
    let mac = info.base_mac.unwrap_or([0; 6]);
    info!(
        "ESP32-S31 ESP-Hosted boot: chip={:#x} caps={:#x} ext_caps={:#x} rx_buf={:?} mac={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
        info.chip_id,
        info.capabilities,
        info.ext_capabilities,
        info.rx_buf_size,
        mac[5], mac[4], mac[3], mac[2], mac[1], mac[0],
    );
    if !info.mandatory_tags_present() {
        warn!("ESP32-S31 ESP-Hosted boot event missing mandatory TLVs");
    }
    if info.capabilities & shm::CAP_BT_USB_SUPPORT == 0 {
        warn!(
            "ESP32-S31 firmware boot capability lacks BT_USB_SUPPORT (caps={:#x})",
            info.capabilities
        );
    }
}

fn send_command(
    transport: &mut ShmTransport,
    frame_buf: &mut Vec<u8>,
    opcode: u16,
    params: &[u8],
) -> bool {
    let packet = hci::command(opcode, params);
    shm::encode_hci_frame(
        packet.h4_type,
        &packet.data,
        transport.checksum_enabled(),
        frame_buf,
    );
    match transport.send_frame(frame_buf) {
        Ok(true) => true,
        Ok(false) => false,
        Err(error) => {
            warn!("ESP32-S31 HCI: command {opcode:#06x} frame encode failed: {error:?}");
            false
        }
    }
}

fn wait_command_complete(
    transport: &mut ShmTransport,
    rx_buf: &mut [u8],
    opcode: u16,
    timeout_ms: u64,
) -> Option<CommandReply> {
    let start = monotonic_ms();
    loop {
        let event = drain_frames(transport, rx_buf);
        if !event.is_empty()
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

fn hci_self_test(transport: &mut ShmTransport, rx_buf: &mut [u8], frame_buf: &mut Vec<u8>) {
    // Reset
    if send_command(transport, frame_buf, OPC_RESET, &[]) {
        match wait_command_complete(transport, rx_buf, OPC_RESET, SELF_TEST_TIMEOUT_MS) {
            Some(reply) if reply.status == 0 => info!("ESP32-S31 HCI Reset complete"),
            Some(reply) => warn!("ESP32-S31 HCI Reset status={:#x}", reply.status),
            None => warn!("ESP32-S31 HCI Reset timeout"),
        }
    }
    // Read Local Version Information
    if send_command(transport, frame_buf, OPC_READ_LOCAL_VERSION, &[]) {
        match wait_command_complete(transport, rx_buf, OPC_READ_LOCAL_VERSION, SELF_TEST_TIMEOUT_MS) {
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
        }
    }
    // Read BD_ADDR
    if send_command(transport, frame_buf, OPC_READ_BD_ADDR, &[]) {
        match wait_command_complete(transport, rx_buf, OPC_READ_BD_ADDR, SELF_TEST_TIMEOUT_MS) {
            Some(reply) if reply.status == 0 && reply.return_params.len() >= 6 => {
                let a = &reply.return_params;
                info!(
                    "ESP32-S31 HCI BD_ADDR={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
                    a[5], a[4], a[3], a[2], a[1], a[0]
                );
            }
            Some(reply) => warn!(
                "ESP32-S31 HCI Read BD_ADDR status={:#x} len={}",
                reply.status,
                reply.return_params.len()
            ),
            None => warn!("ESP32-S31 HCI Read BD_ADDR timeout"),
        }
    }
    // LE Read Buffer Size (reported for the userspace peripheral app).
    if send_command(transport, frame_buf, OPC_LE_READ_BUFFER_SIZE, &[]) {
        match wait_command_complete(transport, rx_buf, OPC_LE_READ_BUFFER_SIZE, SELF_TEST_TIMEOUT_MS) {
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
        }
    }
}

fn run_worker(dev: Arc<HciDevice>) {
    run_worker_inner(&dev);
    // An early worker exit leaves /dev/hci0 unavailable (ENODEV).
    dev.present.store(false, Ordering::Release);
}

fn run_worker_inner(dev: &HciDevice) {
    let Some(shm) = map_window(SHM_BASE, SHM_SIZE, "shared memory") else {
        return;
    };
    let Some(doorbell) = map_window(DOORBELL_BASE, DOORBELL_SIZE, "doorbell") else {
        return;
    };
    let mut transport = ShmTransport::new(shm, doorbell);

    // The firmware publishes MAGIC last during its init; give it a window.
    let mut ready = false;
    for _ in 0..200 {
        if transport.ready().is_ok() {
            ready = true;
            break;
        }
        crate::task::sleep(Duration::from_millis(5));
    }
    if !ready {
        warn!(
            "ESP32-S31 HCI: shared block not ready: {:?}",
            transport.ready()
        );
        return;
    }

    DOORBELL_ADDR.store(doorbell, Ordering::Release);
    let request = IrqRequest::new(|_context| {
        let base = DOORBELL_ADDR.load(Ordering::Acquire);
        if base != 0 {
            // SAFETY: the doorbell window is mapped for the worker lifetime.
            unsafe { core::ptr::write_volatile((base + DOORBELL_TO_HOST) as *mut u32, 0) };
        }
        IRQ_COUNT.fetch_add(1, Ordering::Relaxed);
        IrqReturn::Handled
    });
    let irq = IrqId::new(CPU_LOCAL_IRQ_DOMAIN, HwIrq(HCI_ULP_CLIC_INPUT as u32));
    match request_irq(irq, request) {
        Ok(handle) => {
            let _ = handle;
            info!("ESP32-S31 HCI doorbell IRQ {HCI_ULP_CLIC_INPUT} enabled");
        }
        Err(error) => warn!("ESP32-S31 HCI doorbell IRQ request failed: {error:?}"),
    }

    let mut rx_buf = vec![0u8; TO_HOST_FRAME_MAX];
    let mut frame_buf = Vec::with_capacity(1024);

    // Poll the ring once: the boot event is usually already published before
    // hart 1 starts. If not, ask firmware to replay it.
    let boot_start = monotonic_ms();
    let mut boot_seen = false;
    let mut replay_requested = false;
    while monotonic_ms().saturating_sub(boot_start) < BOOT_WAIT_MS {
        loop {
            match poll_frame(&mut transport, &mut rx_buf) {
                PolledFrame::Frame { header, payload } => {
                    if dispatch_frame(&mut transport, header, payload) == FrameKind::Internal {
                        boot_seen = true;
                    }
                }
                PolledFrame::Malformed(_) => continue,
                PolledFrame::Empty | PolledFrame::NotReady => break,
                PolledFrame::BadFrame(len) => {
                    warn!("ESP32-S31 HCI: boot ring frame length {len}");
                    break;
                }
                PolledFrame::BufferTooSmall(len) => {
                    warn!("ESP32-S31 HCI: boot frame exceeds buffer ({len})");
                    break;
                }
            }
        }
        if boot_seen {
            break;
        }
        if !replay_requested && monotonic_ms().saturating_sub(boot_start) >= BOOT_WAIT_MS / 2 {
            transport.request_ready_replay();
            replay_requested = true;
        }
        crate::task::sleep(Duration::from_millis(5));
    }
    if !boot_seen {
        warn!("ESP32-S31 HCI: no boot event yet; continuing");
    }

    hci_self_test(&mut transport, &mut rx_buf, &mut frame_buf);
    dev.set_ready();
    info!(
        "ESP32-S31 HCI /dev/hci0 ready (checksum={})",
        transport.checksum_enabled()
    );

    let mut last_stats = monotonic_ms();
    let mut run_tx: u64 = 0;
    let mut run_rx: u64 = 0;
    let mut bad_frames: u64 = 0;
    let mut rx_dropped: u64 = 0;
    let mut tx_errors: u64 = 0;
    let mut ignored_frames: u64 = 0;

    loop {
        let mut woke = IoEvents::empty();
        // Move userspace H4 packets into the shared ring.
        while let Some(packet) = dev.pop_tx() {
            let h4 = packet[0];
            shm::encode_hci_frame(
                h4,
                &packet[1..],
                transport.checksum_enabled(),
                &mut frame_buf,
            );
            match transport.send_frame(&frame_buf) {
                Ok(true) => {
                    run_tx += 1;
                    woke |= IoEvents::OUT;
                }
                Ok(false) => {
                    dev.push_tx_front(packet);
                    break;
                }
                Err(error) => {
                    tx_errors += 1;
                    warn!("ESP32-S31 HCI: TX frame error: {error:?}");
                    dev.push_tx_front(packet);
                    break;
                }
            }
        }

        // Drain firmware frames into `/dev/hci0`.
        let mut processed = 0usize;
        while processed < 64 {
            match poll_frame(&mut transport, &mut rx_buf) {
                PolledFrame::Frame { header, payload } => {
                    processed += 1;
                    match dispatch_frame(&mut transport, header, payload) {
                        FrameKind::Hci => {
                            run_rx += 1;
                            if dev.push_rx(payload) {
                                woke |= IoEvents::IN;
                            } else {
                                rx_dropped += 1;
                            }
                        }
                        FrameKind::Internal => {}
                        FrameKind::Ignored => ignored_frames += 1,
                    }
                }
                PolledFrame::Empty | PolledFrame::NotReady => break,
                PolledFrame::Malformed(_) => bad_frames += 1,
                PolledFrame::BadFrame(len) => {
                    bad_frames += 1;
                    warn!("ESP32-S31 HCI: bad ring frame length {len}");
                    break;
                }
                PolledFrame::BufferTooSmall(len) => {
                    rx_dropped += 1;
                    warn!("ESP32-S31 HCI: RX frame exceeds buffer ({len})");
                }
            }
        }
        if !woke.is_empty() {
            dev.wake_io(woke);
        }

        let now = monotonic_ms();
        if now.saturating_sub(last_stats) >= STATS_INTERVAL_MS {
            info!(
                "ESP32-S31 HCI stats: irq={} shm_tx={} shm_rx={} dev_tx={} dev_rx={} bad={} dropped={} tx_err={} ignored={}",
                IRQ_COUNT.load(Ordering::Relaxed),
                transport.tx_frames,
                transport.rx_frames,
                run_tx,
                run_rx,
                bad_frames,
                rx_dropped,
                tx_errors,
                ignored_frames,
            );
            last_stats = now;
        }
        crate::task::sleep(Duration::from_millis(1));
    }
}

fn map_window(addr: usize, size: usize, name: &str) -> Option<usize> {
    match ax_driver::mmio::iomap(addr, size) {
        Ok(ptr) => Some(ptr.as_ptr() as usize),
        Err(error) => {
            warn!("ESP32-S31 HCI: failed to map {name} window: {error:?}");
            None
        }
    }
}
