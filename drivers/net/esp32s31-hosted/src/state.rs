//! ESP-Hosted Wi-Fi control and data state.

use alloc::{
    boxed::Box,
    collections::VecDeque,
    string::{String, ToString},
    vec::Vec,
};

use wifi_wpa2::{HandshakeAction, HandshakeKeys, Wpa2Handshake, WpaError};

use crate::{
    protocol::{
        ApInfo, AssocEvent, AuthEvent, BootError, BootInfo, CAPABILITY_CHECKSUM_ENABLED,
        CMD_ADD_KEY, CMD_AP_CONFIG, CMD_DEINIT_INTERFACE, CMD_DISCONNECT, CMD_INIT_INTERFACE,
        CMD_RESPONSE_BUSY, CMD_RESPONSE_SUCCESS, CMD_SCAN_REQUEST, CMD_SET_DEFAULT_KEY,
        CMD_STA_ASSOC, CMD_STA_AUTH, CMD_STA_SET_AUTHORIZED, CommandResponse,
        DISCONNECT_TYPE_DEAUTH, DisconnectEvent, ETH_HEADER_LEN, EVENT_ASSOC_RX, EVENT_AUTH_RX,
        EVENT_SCAN_RESULT, EVENT_STA_DISCONNECT, IF_AP, IF_HCI, IF_INTERNAL, IF_STA,
        PKT_CMD_RESPONSE, PKT_DATA, PKT_EAPOL, PKT_EVENT, ParseError, PayloadHeader,
        RSN_IE_CCMP_PSK, ScanResult, WIFI_WPA_ALG_CCMP, build_command_frame_with_reserved,
        build_frame, build_hci_frame, cmd_add_key_data, cmd_ap_config_data, cmd_disconnect_data,
        cmd_init_interface_data, cmd_scan_data, cmd_set_default_key_data, cmd_sta_assoc_data,
        cmd_sta_auth_data, cmd_sta_set_authorized_data, extract_eapol_ethernet, frame_checksum,
        parse_assoc_event, parse_auth_event, parse_boot_event, parse_command_response,
        parse_disconnect_event, parse_event_header, parse_scan_event, wrap_eapol_ethernet,
    },
    shm::{PushResult, ShmError, ShmTransport},
};

pub const RX_DATA_QUEUE_LIMIT: usize = 64;
pub const HCI_RX_QUEUE_LIMIT: usize = 256;
pub const CONTROL_TX_LIMIT: usize = 8;
pub const RETRY_DELAY_NANOS: u64 = 20_000_000;

/// Outcome of submitting one H4 packet to the shared ESP-Hosted transport.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HciSendError {
    /// The H4 packet carried no type byte.
    EmptyPacket,
    /// The resulting ESP-Hosted frame exceeds the to-firmware ring limit.
    TooLarge,
    /// The to-firmware ring has no room for the frame; retry after rearm.
    Full,
}

#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum EspError {
    #[error("invalid Wi-Fi configuration: {0}")]
    InvalidConfig(&'static str),
    #[error("shared-memory transport error: {0:?}")]
    Shm(ShmError),
    #[error("firmware boot event rejected: {0}")]
    Boot(BootError),
    #[error("protocol parse error: {0}")]
    Parse(ParseError),
    #[error("WPA2 handshake failed: {0}")]
    Wpa(WpaError),
    #[error("firmware command {cmd} failed with status {status}")]
    Command { cmd: u8, status: u8 },
    #[error("access point not found for requested SSID")]
    AccessPointNotFound,
    #[error("requested security does not match the scanned access point")]
    SecurityMismatch,
    #[error("access point requires a WPA2-PSK passphrase")]
    PassphraseRequired,
    #[error("authentication rejected with status {0}")]
    AuthRejected(u16),
    #[error("association rejected with status {0}")]
    AssocRejected(u16),
    #[error("station disconnected (reason {0})")]
    Disconnected(u8),
    #[error("operation timed out")]
    Timeout,
    #[error("requested operation is not valid in the current state")]
    InvalidState,
    #[error("frame exceeds the shared-memory ring limit")]
    FrameTooLarge,
    #[error("missing connection entropy for WPA2")]
    MissingEntropy,
}

impl From<ParseError> for EspError {
    fn from(value: ParseError) -> Self {
        Self::Parse(value)
    }
}

impl From<ShmError> for EspError {
    fn from(value: ShmError) -> Self {
        Self::Shm(value)
    }
}

impl From<WpaError> for EspError {
    fn from(value: WpaError) -> Self {
        Self::Wpa(value)
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DriverStats {
    pub irq_count: u64,
    pub rx_data_frames: u64,
    pub rx_data_dropped: u64,
    pub rx_events: u64,
    pub rx_responses: u64,
    pub rx_eapol: u64,
    pub tx_eapol: u64,
    pub disconnects: u64,
    pub last_disconnect_reason: u8,
    pub bad_frames: u64,
    pub hci_tx_frames: u64,
    pub hci_rx_frames: u64,
    pub hci_rx_dropped: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Unknown,
    Station,
    AccessPoint,
}

enum Op {
    Connect(Box<ConnectOp>),
    AccessPoint(Box<AccessPointOp>),
    Disconnect(DisconnectOp),
}

struct ConnectOp {
    ssid: Vec<u8>,
    secured: bool,
    pmk: Option<[u8; 32]>,
    entropy: Option<[u8; 32]>,
    stage: ConnectStage,
    expected_seq: u16,
    scan_best: Option<ApInfo>,
    scan_done: bool,
    scan_collecting: bool,
    ap: Option<ApInfo>,
    auth_event: Option<AuthEvent>,
    assoc_event: Option<AssocEvent>,
    handshake: Option<Wpa2Handshake>,
    keys: Option<HandshakeKeys>,
    assoc_ok: bool,
    teardown: Option<DisconnectOp>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ConnectStage {
    SendInit,
    WaitInitResp,
    SendScan,
    WaitScanResp,
    WaitScanDone,
    SendAuth,
    WaitAuthResp,
    WaitAuthEvent,
    SendAssoc,
    WaitAssocResp,
    WaitAssocEvent,
    WaitHandshake,
    SendM4,
    AddPairwiseKey,
    WaitPairwiseKeyResp,
    AddGroupKey,
    WaitGroupKeyResp,
    SendDefaultKey,
    WaitDefaultKeyResp,
    SendAuthorize,
    WaitAuthorizeResp,
}

#[derive(Debug)]
struct AccessPointOp {
    ssid: Vec<u8>,
    channel: u8,
    stage: AccessPointStage,
    expected_seq: u16,
    teardown: Option<DisconnectOp>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum AccessPointStage {
    SendInit,
    WaitInitResp,
    SendConfig,
    WaitConfigResp,
    WaitReady,
}

#[derive(Debug)]
struct DisconnectOp {
    if_type: u8,
    command: u8,
    data: Vec<u8>,
    reserved: u8,
    stage: DisconnectStage,
    expected_seq: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DisconnectStage {
    Send,
    WaitResp,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StepAction {
    Complete,
    Wait { retry_at: Option<u64> },
}

pub struct CoreState {
    pub transport: ShmTransport,
    pub boot: Option<BootInfo>,
    pub boot_error: Option<BootError>,
    pub started: bool,
    pub mode: Mode,
    pub connected: bool,
    pub current_ssid: Option<Vec<u8>>,
    pub current_bssid: Option<[u8; 6]>,
    pub last_error: Option<String>,
    pub stats: DriverStats,
    pub rx_data: VecDeque<Vec<u8>>,
    pub control_tx: VecDeque<Vec<u8>>,
    /// Complete H4 packets received on `IF_HCI`; each starts with its H4 type
    /// byte and is bounded by [`HCI_RX_QUEUE_LIMIT`].
    pub hci_rx: VecDeque<Vec<u8>>,
    op: Option<Op>,
    deadline_nanos: u64,
    retry_at: Option<u64>,
    op_error: Option<EspError>,
    response: Option<CommandResponse>,
    next_seq: u16,
    control_timeout_nanos: u64,
    ap_ready_delay_nanos: u64,
}

impl CoreState {
    pub fn new(
        transport: ShmTransport,
        control_timeout_nanos: u64,
        ap_ready_delay_nanos: u64,
    ) -> Self {
        Self {
            transport,
            boot: None,
            boot_error: None,
            started: false,
            mode: Mode::Unknown,
            connected: false,
            current_ssid: None,
            current_bssid: None,
            last_error: None,
            stats: DriverStats::default(),
            rx_data: VecDeque::new(),
            control_tx: VecDeque::new(),
            hci_rx: VecDeque::new(),
            op: None,
            deadline_nanos: 0,
            retry_at: None,
            op_error: None,
            response: None,
            next_seq: 1,
            control_timeout_nanos,
            ap_ready_delay_nanos,
        }
    }

    pub fn active_deadline_nanos(&self) -> u64 {
        self.deadline_nanos
    }

    pub fn mac_address(&self) -> [u8; 6] {
        self.boot
            .as_ref()
            .map(|boot| boot.base_mac)
            .unwrap_or([0x02, 0, 0, 0, 0, 1])
    }

    /// Reads frames already queued in the host ring and parses the boot event.
    pub fn poll_boot_once(&mut self) {
        self.pump(64);
        if self.boot.is_none() && self.boot_error.is_none() {
            self.transport.request_ready_replay();
            for _ in 0..64_000_000 {
                self.pump(64);
                if self.boot.is_some() || self.boot_error.is_some() {
                    return;
                }
                core::hint::spin_loop();
            }
        }
    }

    pub fn boot_result(&mut self) -> Result<(), EspError> {
        if let Some(error) = self.boot_error {
            return Err(EspError::Boot(error));
        }
        if self.boot.is_none() {
            return Err(EspError::Boot(BootError::Malformed(
                "boot event was not received",
            )));
        }
        Ok(())
    }

    /// Consumes up to `max_frames` frames from the host ring.
    pub fn pump(&mut self, max_frames: usize) {
        for _ in 0..max_frames {
            match self.transport.pop_frame() {
                Ok(Some(frame)) => self.dispatch_frame(frame),
                Ok(None) => break,
                Err(error) => {
                    self.stats.bad_frames += 1;
                    log::warn!("[wifi] shared-memory ring corruption: {error:?}");
                    break;
                }
            }
        }
        self.flush_control_tx();
    }

    fn flush_control_tx(&mut self) {
        while let Some(frame) = self.control_tx.front() {
            match self.transport.push_frame(frame) {
                PushResult::Pushed { .. } => {
                    self.control_tx.pop_front();
                }
                PushResult::Full => break,
                PushResult::TooLarge => {
                    self.control_tx.pop_front();
                    self.stats.bad_frames += 1;
                }
            }
        }
    }

    fn dispatch_frame(&mut self, frame: Vec<u8>) {
        let (header, payload) = match PayloadHeader::parse(&frame) {
            Ok(parts) => parts,
            Err(error) => {
                self.stats.bad_frames += 1;
                log::warn!("[esp-hosted] dropping malformed payload header: {error:?}");
                return;
            }
        };
        let checksum_valid = frame_checksum(&frame) == header.checksum;
        if self.transport.checksum_enabled() && !checksum_valid {
            self.stats.bad_frames += 1;
            log::warn!("[esp-hosted] dropping frame with invalid checksum");
            return;
        }
        match header.if_type {
            IF_INTERNAL => {
                self.handle_internal(header.packet_type, payload, header.checksum, checksum_valid);
            }
            IF_HCI => self.handle_hci(payload),
            _ => match header.packet_type {
                PKT_EVENT => self.handle_event(payload),
                PKT_CMD_RESPONSE => match parse_command_response(payload) {
                    Ok(response) => {
                        self.stats.rx_responses += 1;
                        if let Some(previous) = self.response.replace(response) {
                            log::warn!(
                                "[wifi] replacing unread command response {} seq {} with {} seq {}",
                                previous.cmd_code,
                                previous.seq,
                                self.response.as_ref().map_or(0, |r| r.cmd_code),
                                self.response.as_ref().map_or(0, |r| r.seq)
                            );
                        }
                    }
                    Err(error) => {
                        self.stats.bad_frames += 1;
                        log::warn!("[wifi] invalid command response: {error:?}");
                    }
                },
                PKT_DATA => self.handle_data(header, payload),
                PKT_EAPOL if header.if_type == IF_STA => {
                    self.stats.rx_eapol += 1;
                    if let Some(eapol) = extract_eapol_ethernet(payload) {
                        self.handle_eapol(eapol);
                    } else {
                        self.stats.bad_frames += 1;
                    }
                }
                _ => {}
            },
        }
    }

    /// Handles `IF_INTERNAL` frames: firmware boot events configure the shared
    /// transport once (and refresh checksum policy on a READY replay).
    fn handle_internal(
        &mut self,
        packet_type: u8,
        payload: &[u8],
        header_checksum: u16,
        checksum_valid: bool,
    ) {
        if packet_type != PKT_EVENT {
            return;
        }
        let event = match parse_event_header(payload) {
            Ok(event) => event,
            Err(_) => {
                self.stats.bad_frames += 1;
                return;
            }
        };
        if event.event_code != crate::protocol::ESP_INTERNAL_BOOTUP_EVENT {
            return;
        }
        match parse_boot_event(payload) {
            Ok(boot) => {
                let checksum_enabled = boot.capabilities & CAPABILITY_CHECKSUM_ENABLED != 0;
                if (checksum_enabled || header_checksum != 0) && !checksum_valid {
                    let error = BootError::Malformed("checksum mismatch");
                    log::error!("[esp-hosted] rejected firmware boot event: {error}");
                    self.boot = None;
                    self.boot_error = Some(error);
                    return;
                }
                self.transport.set_checksum_enabled(checksum_enabled);
                log::info!(
                    "[esp-hosted] firmware {} caps={:#x} ext={:#x} mac={:02x?} checksum={}",
                    boot.firmware.display(),
                    boot.capabilities,
                    boot.ext_capabilities.unwrap_or(0),
                    boot.base_mac,
                    checksum_enabled
                );
                self.boot_error = None;
                self.boot = Some(boot);
            }
            Err(error) => {
                log::error!("[esp-hosted] rejected firmware boot event: {error}");
                self.boot = None;
                self.boot_error = Some(error);
            }
        }
    }

    fn handle_hci(&mut self, payload: &[u8]) {
        if payload.is_empty() {
            self.stats.bad_frames += 1;
            return;
        }
        if self.hci_rx.len() >= HCI_RX_QUEUE_LIMIT {
            self.stats.hci_rx_dropped += 1;
            return;
        }
        self.hci_rx.push_back(payload.to_vec());
        self.stats.hci_rx_frames += 1;
    }

    /// Sends one complete H4 packet through the shared transport TX path.
    ///
    /// `h4_packet` starts with the H4 type byte, matching `/dev/hci0`.
    pub fn send_hci_h4(&mut self, h4_packet: &[u8]) -> Result<(), HciSendError> {
        let Some((&h4_type, payload)) = h4_packet.split_first() else {
            return Err(HciSendError::EmptyPacket);
        };
        let frame = build_hci_frame(h4_type, payload);
        match self.transport.push_frame(&frame) {
            PushResult::Pushed { .. } => {
                self.stats.hci_tx_frames += 1;
                Ok(())
            }
            PushResult::Full => Err(HciSendError::Full),
            PushResult::TooLarge => Err(HciSendError::TooLarge),
        }
    }

    /// Removes the oldest queued H4 packet received on `IF_HCI`.
    pub fn take_hci_rx(&mut self) -> Option<Vec<u8>> {
        self.hci_rx.pop_front()
    }

    fn handle_event(&mut self, payload: &[u8]) {
        let event = match parse_event_header(payload) {
            Ok(event) => event,
            Err(_) => {
                self.stats.bad_frames += 1;
                return;
            }
        };
        self.stats.rx_events += 1;
        match event.event_code {
            EVENT_SCAN_RESULT => self.handle_scan_event(payload),
            EVENT_AUTH_RX => match parse_auth_event(payload) {
                Ok(auth) => {
                    if let Some(Op::Connect(connect)) = self.op.as_mut()
                        && connect.ap.as_ref().is_some_and(|ap| ap.bssid == auth.bssid)
                    {
                        connect.auth_event = Some(auth);
                    }
                }
                Err(error) => {
                    self.stats.bad_frames += 1;
                    log::warn!("[wifi] invalid auth event: {error:?}");
                }
            },
            EVENT_ASSOC_RX => match parse_assoc_event(payload) {
                Ok(assoc) => {
                    if let Some(Op::Connect(connect)) = self.op.as_mut()
                        && connect
                            .ap
                            .as_ref()
                            .is_some_and(|ap| ap.bssid == assoc.bssid)
                    {
                        connect.assoc_event = Some(assoc);
                    }
                }
                Err(error) => {
                    self.stats.bad_frames += 1;
                    log::warn!("[wifi] invalid association event: {error:?}");
                }
            },
            EVENT_STA_DISCONNECT => match parse_disconnect_event(payload) {
                Ok(disconnect) => self.handle_disconnect_event(disconnect),
                Err(error) => {
                    self.stats.bad_frames += 1;
                    log::warn!("[wifi] invalid disconnect event: {error:?}");
                }
            },
            _ => {}
        }
    }

    fn handle_scan_event(&mut self, payload: &[u8]) {
        let result = match parse_scan_event(payload) {
            Ok(result) => result,
            Err(error) => {
                self.stats.bad_frames += 1;
                log::warn!("[wifi] invalid scan event: {error:?}");
                return;
            }
        };
        let Some(Op::Connect(connect)) = self.op.as_mut() else {
            return;
        };
        if !connect.scan_collecting {
            return;
        }
        match result {
            ScanResult::Done => connect.scan_done = true,
            ScanResult::Ap(ap) => {
                if !ap.ssid.is_empty()
                    && ap.ssid == connect.ssid
                    && (1..=14).contains(&ap.channel)
                    && connect
                        .scan_best
                        .as_ref()
                        .is_none_or(|best| ap.rssi > best.rssi)
                {
                    log::info!(
                        "[wifi] scan: ssid={:?} bssid={:02x?} channel={} rssi={} privacy={} rsn={}",
                        String::from_utf8_lossy(&ap.ssid),
                        ap.bssid,
                        ap.channel,
                        ap.rssi,
                        ap.privacy,
                        ap.wpa2_psk_ccmp
                    );
                    connect.scan_best = Some(ap);
                }
            }
        }
    }

    fn handle_disconnect_event(&mut self, event: DisconnectEvent) {
        self.stats.disconnects += 1;
        self.stats.last_disconnect_reason = event.reason;
        self.connected = false;
        self.current_bssid = None;
        log::warn!(
            "[wifi] station disconnected: reason={} subtype={} seq={}",
            event.reason,
            event.subtype,
            event.disconnect_seq
        );
        if matches!(self.op, Some(Op::Connect(_))) {
            self.op_error = Some(EspError::Disconnected(event.reason));
        }
    }

    fn handle_data(&mut self, header: PayloadHeader, payload: &[u8]) {
        if header.if_type != IF_STA && header.if_type != IF_AP {
            return;
        }
        if payload.len() < ETH_HEADER_LEN || payload.len() > 2048 {
            self.stats.bad_frames += 1;
            return;
        }
        if self.rx_data.len() >= RX_DATA_QUEUE_LIMIT {
            self.stats.rx_data_dropped += 1;
            return;
        }
        self.rx_data.push_back(payload.to_vec());
        self.stats.rx_data_frames += 1;
    }

    fn handle_eapol(&mut self, eapol: &[u8]) {
        let local_mac = self.mac_address();
        let Some(Op::Connect(connect)) = self.op.as_mut() else {
            return;
        };
        if connect.keys.is_some() {
            return;
        }
        let Some(handshake) = connect.handshake.as_mut() else {
            return;
        };
        let action = handshake.process(eapol);
        match action {
            Ok(HandshakeAction::SendM2(frame)) => {
                let Some(ap) = connect.ap.as_ref() else {
                    self.op_error = Some(EspError::InvalidState);
                    return;
                };
                let ethernet = wrap_eapol_ethernet(ap.bssid, local_mac, &frame);
                let outer = build_frame(IF_STA, 0, PKT_EAPOL, &ethernet);
                if self.control_tx.len() < CONTROL_TX_LIMIT {
                    self.control_tx.push_back(outer);
                    self.stats.tx_eapol += 1;
                } else {
                    self.op_error = Some(EspError::InvalidState);
                }
            }
            Ok(HandshakeAction::InstallKeys(keys)) => {
                log::info!("[wifi] WPA2 M3 verified; installing PTK and GTK");
                connect.keys = Some(keys);
                connect.handshake = None;
            }
            Err(error) => {
                log::error!("[wifi] WPA2 handshake failed: {error}");
                self.op_error = Some(EspError::Wpa(error));
            }
        }
    }

    fn take_response(&mut self, code: u8, seq: u16) -> Option<CommandResponse> {
        let response = self.response.take()?;
        if response.cmd_code == code && response.seq == seq {
            Some(response)
        } else {
            log::warn!(
                "[wifi] ignoring stale command response code={} seq={} while waiting for code={} \
                 seq={}",
                response.cmd_code,
                response.seq,
                code,
                seq
            );
            None
        }
    }

    fn try_send_command(
        &mut self,
        if_type: u8,
        cmd: u8,
        reserved: u8,
        data: &[u8],
    ) -> Result<Option<u16>, EspError> {
        let seq = self.next_seq;
        let frame = build_command_frame_with_reserved(if_type, cmd, seq, reserved, data);
        match self.transport.push_frame(&frame) {
            PushResult::Pushed { .. } => {
                let next = seq.wrapping_add(1);
                self.next_seq = if next == 0 { 1 } else { next };
                Ok(Some(seq))
            }
            PushResult::Full => Ok(None),
            PushResult::TooLarge => Err(EspError::FrameTooLarge),
        }
    }

    fn try_send_eapol(&mut self, if_type: u8, frame: &[u8]) -> Result<bool, EspError> {
        let outer = build_frame(if_type, 0, PKT_EAPOL, frame);
        match self.transport.push_frame(&outer) {
            PushResult::Pushed { .. } => {
                self.stats.tx_eapol += 1;
                Ok(true)
            }
            PushResult::Full => Ok(false),
            PushResult::TooLarge => Err(EspError::FrameTooLarge),
        }
    }

    /// Starts one control transaction and performs its first step.
    pub fn start_operation(
        &mut self,
        op_input: OpInput,
        now_nanos: u64,
    ) -> Result<StepAction, EspError> {
        let timeout = self.control_timeout_nanos;
        self.deadline_nanos = now_nanos.saturating_add(timeout);
        self.retry_at = None;
        self.op_error = None;
        let op = match op_input {
            OpInput::Connect { ssid, pmk, entropy } => {
                let secured = pmk.is_some();
                let teardown = self.begin_teardown();
                Op::Connect(Box::new(ConnectOp {
                    ssid,
                    secured,
                    pmk,
                    entropy,
                    stage: ConnectStage::SendInit,
                    expected_seq: 0,
                    scan_best: None,
                    scan_done: false,
                    scan_collecting: false,
                    ap: None,
                    auth_event: None,
                    assoc_event: None,
                    handshake: None,
                    keys: None,
                    assoc_ok: false,
                    teardown,
                }))
            }
            OpInput::AccessPoint { ssid, channel } => {
                let teardown = self.begin_teardown();
                Op::AccessPoint(Box::new(AccessPointOp {
                    ssid,
                    channel,
                    stage: AccessPointStage::SendInit,
                    expected_seq: 0,
                    teardown,
                }))
            }
            OpInput::Disconnect => {
                if !self.started {
                    return Ok(StepAction::Complete);
                }
                let (if_type, command, reserved, data) = if self.mode == Mode::AccessPoint {
                    (IF_AP, CMD_DEINIT_INTERFACE, 0, Vec::new())
                } else {
                    let mac = self.current_bssid.unwrap_or([0; 6]);
                    (
                        IF_STA,
                        CMD_DISCONNECT,
                        DISCONNECT_TYPE_DEAUTH,
                        cmd_disconnect_data(3, mac),
                    )
                };
                Op::Disconnect(DisconnectOp {
                    if_type,
                    command,
                    data,
                    reserved,
                    stage: DisconnectStage::Send,
                    expected_seq: 0,
                })
            }
        };
        self.op = Some(op);
        match self.step(now_nanos) {
            Step::Complete => Ok(StepAction::Complete),
            Step::Wait { retry_at } => Ok(StepAction::Wait { retry_at }),
            Step::Failed(error) => Err(error),
        }
    }

    pub fn step(&mut self, now_nanos: u64) -> Step {
        if self.op.is_some() && now_nanos >= self.deadline_nanos {
            self.op = None;
            self.retry_at = None;
            self.clear_link();
            let error = EspError::Timeout;
            self.last_error = Some(error.to_string());
            return Step::Failed(error);
        }
        if let Some(error) = self.op_error.take() {
            self.op = None;
            self.retry_at = None;
            self.clear_link();
            self.last_error = Some(error.to_string());
            return Step::Failed(error);
        }
        if let Some(retry_at) = self.retry_at {
            if now_nanos < retry_at {
                return Step::Wait {
                    retry_at: Some(retry_at),
                };
            }
            self.retry_at = None;
        }
        let Some(mut op) = self.op.take() else {
            return Step::Complete;
        };
        match self.advance_op(&mut op, now_nanos) {
            Ok(StepAction::Wait { retry_at }) => {
                self.op = Some(op);
                self.retry_at = retry_at;
                Step::Wait { retry_at }
            }
            Ok(StepAction::Complete) => Step::Complete,
            Err(error) => {
                self.retry_at = None;
                self.clear_link();
                self.last_error = Some(error.to_string());
                Step::Failed(error)
            }
        }
    }

    fn advance_op(&mut self, op: &mut Op, now_nanos: u64) -> Result<StepAction, EspError> {
        match op {
            Op::Connect(connect) => self.advance_connect(connect, now_nanos),
            Op::AccessPoint(ap) => self.advance_access_point(ap, now_nanos),
            Op::Disconnect(disconnect) => self.advance_disconnect(disconnect, now_nanos),
        }
    }

    fn advance_connect(
        &mut self,
        connect: &mut ConnectOp,
        now_nanos: u64,
    ) -> Result<StepAction, EspError> {
        for _ in 0..32 {
            if let Some(teardown) = connect.teardown.as_mut() {
                if let Some(action) = self.advance_teardown(teardown, now_nanos)? {
                    return Ok(action);
                }
                connect.teardown = None;
            }
            match connect.stage {
                ConnectStage::SendInit => {
                    let data = cmd_init_interface_data();
                    match self.try_send_command(IF_STA, CMD_INIT_INTERFACE, 0, &data)? {
                        Some(seq) => {
                            connect.expected_seq = seq;
                            connect.stage = ConnectStage::WaitInitResp;
                        }
                        None => return Ok(StepAction::Wait { retry_at: None }),
                    }
                }
                ConnectStage::WaitInitResp => {
                    let Some(response) =
                        self.take_response(CMD_INIT_INTERFACE, connect.expected_seq)
                    else {
                        return Ok(StepAction::Wait { retry_at: None });
                    };
                    match response.status {
                        CMD_RESPONSE_SUCCESS => {
                            self.started = true;
                            self.mode = Mode::Station;
                            connect.stage = ConnectStage::SendScan;
                        }
                        CMD_RESPONSE_BUSY => {
                            connect.stage = ConnectStage::SendInit;
                            return Ok(StepAction::Wait {
                                retry_at: Some(now_nanos.saturating_add(RETRY_DELAY_NANOS)),
                            });
                        }
                        status => {
                            return Err(EspError::Command {
                                cmd: CMD_INIT_INTERFACE,
                                status,
                            });
                        }
                    }
                }
                ConnectStage::SendScan => {
                    connect.scan_best = None;
                    connect.scan_done = false;
                    connect.scan_collecting = true;
                    let data = cmd_scan_data(&connect.ssid);
                    match self.try_send_command(IF_STA, CMD_SCAN_REQUEST, 0, &data)? {
                        Some(seq) => {
                            connect.expected_seq = seq;
                            connect.stage = ConnectStage::WaitScanResp;
                        }
                        None => return Ok(StepAction::Wait { retry_at: None }),
                    }
                }
                ConnectStage::WaitScanResp => {
                    let Some(response) = self.take_response(CMD_SCAN_REQUEST, connect.expected_seq)
                    else {
                        return Ok(StepAction::Wait { retry_at: None });
                    };
                    match response.status {
                        CMD_RESPONSE_SUCCESS => {
                            connect.stage = ConnectStage::WaitScanDone;
                            if connect.scan_done {
                                continue;
                            }
                            return Ok(StepAction::Wait { retry_at: None });
                        }
                        CMD_RESPONSE_BUSY => {
                            connect.scan_collecting = false;
                            connect.stage = ConnectStage::SendScan;
                            return Ok(StepAction::Wait {
                                retry_at: Some(now_nanos.saturating_add(RETRY_DELAY_NANOS)),
                            });
                        }
                        status => {
                            connect.scan_collecting = false;
                            return Err(EspError::Command {
                                cmd: CMD_SCAN_REQUEST,
                                status,
                            });
                        }
                    }
                }
                ConnectStage::WaitScanDone => {
                    if !connect.scan_done {
                        return Ok(StepAction::Wait { retry_at: None });
                    }
                    connect.scan_collecting = false;
                    let Some(ap) = connect.scan_best.take() else {
                        return Err(EspError::AccessPointNotFound);
                    };
                    let local_mac = self.mac_address();
                    if connect.secured {
                        let pmk = connect.pmk.take().ok_or(EspError::InvalidState)?;
                        if !ap.wpa2_psk_ccmp || ap.rsn_ie.is_none() {
                            return Err(EspError::SecurityMismatch);
                        }
                        let entropy = connect.entropy.take().ok_or(EspError::MissingEntropy)?;
                        connect.handshake =
                            Some(Wpa2Handshake::new(pmk, ap.bssid, local_mac, entropy));
                    } else if ap.privacy || ap.rsn_ie.is_some() {
                        return Err(EspError::PassphraseRequired);
                    }
                    log::info!(
                        "[wifi] connecting to {:?} bssid={:02x?} channel={}",
                        String::from_utf8_lossy(&connect.ssid),
                        ap.bssid,
                        ap.channel
                    );
                    connect.ap = Some(ap);
                    connect.stage = ConnectStage::SendAuth;
                }
                ConnectStage::SendAuth => {
                    let ap = connect.ap.as_ref().ok_or(EspError::InvalidState)?;
                    let data = cmd_sta_auth_data(ap.bssid, ap.channel, &connect.ssid);
                    match self.try_send_command(IF_STA, CMD_STA_AUTH, 0, &data)? {
                        Some(seq) => {
                            connect.expected_seq = seq;
                            connect.stage = ConnectStage::WaitAuthResp;
                        }
                        None => return Ok(StepAction::Wait { retry_at: None }),
                    }
                }
                ConnectStage::WaitAuthResp => {
                    let Some(response) = self.take_response(CMD_STA_AUTH, connect.expected_seq)
                    else {
                        return Ok(StepAction::Wait { retry_at: None });
                    };
                    match response.status {
                        CMD_RESPONSE_SUCCESS => connect.stage = ConnectStage::WaitAuthEvent,
                        CMD_RESPONSE_BUSY => {
                            connect.stage = ConnectStage::SendAuth;
                            return Ok(StepAction::Wait {
                                retry_at: Some(now_nanos.saturating_add(RETRY_DELAY_NANOS)),
                            });
                        }
                        status => {
                            return Err(EspError::Command {
                                cmd: CMD_STA_AUTH,
                                status,
                            });
                        }
                    }
                }
                ConnectStage::WaitAuthEvent => {
                    let Some(event) = connect.auth_event.take() else {
                        return Ok(StepAction::Wait { retry_at: None });
                    };
                    if event.auth_seq != connect.expected_seq {
                        log::warn!(
                            "[wifi] dropping auth event for seq {} (expected {})",
                            event.auth_seq,
                            connect.expected_seq
                        );
                        return Ok(StepAction::Wait { retry_at: None });
                    }
                    if event.status != 0 {
                        return Err(EspError::AuthRejected(event.status));
                    }
                    connect.stage = ConnectStage::SendAssoc;
                }
                ConnectStage::SendAssoc => {
                    let secured = connect.secured;
                    let ie = secured.then_some(RSN_IE_CCMP_PSK.as_slice());
                    let data = cmd_sta_assoc_data(ie, secured);
                    match self.try_send_command(IF_STA, CMD_STA_ASSOC, 0, &data)? {
                        Some(seq) => {
                            connect.expected_seq = seq;
                            connect.stage = ConnectStage::WaitAssocResp;
                        }
                        None => return Ok(StepAction::Wait { retry_at: None }),
                    }
                }
                ConnectStage::WaitAssocResp => {
                    let Some(response) = self.take_response(CMD_STA_ASSOC, connect.expected_seq)
                    else {
                        return Ok(StepAction::Wait { retry_at: None });
                    };
                    match response.status {
                        CMD_RESPONSE_SUCCESS => connect.stage = ConnectStage::WaitAssocEvent,
                        CMD_RESPONSE_BUSY => {
                            connect.stage = ConnectStage::SendAssoc;
                            return Ok(StepAction::Wait {
                                retry_at: Some(now_nanos.saturating_add(RETRY_DELAY_NANOS)),
                            });
                        }
                        status => {
                            return Err(EspError::Command {
                                cmd: CMD_STA_ASSOC,
                                status,
                            });
                        }
                    }
                }
                ConnectStage::WaitAssocEvent => {
                    let Some(event) = connect.assoc_event.take() else {
                        return Ok(StepAction::Wait { retry_at: None });
                    };
                    if event.assoc_seq != connect.expected_seq {
                        log::warn!(
                            "[wifi] dropping assoc event for seq {} (expected {})",
                            event.assoc_seq,
                            connect.expected_seq
                        );
                        return Ok(StepAction::Wait { retry_at: None });
                    }
                    if event.status != 0 {
                        return Err(EspError::AssocRejected(event.status));
                    }
                    connect.assoc_ok = true;
                    if !connect.secured {
                        let ap = connect.ap.as_ref().ok_or(EspError::InvalidState)?;
                        self.finish_station_connect(connect.ssid.clone(), ap.bssid, Mode::Station);
                        return Ok(StepAction::Complete);
                    }
                    connect.stage = ConnectStage::WaitHandshake;
                }
                ConnectStage::WaitHandshake => {
                    if !connect.assoc_ok || connect.keys.is_none() {
                        return Ok(StepAction::Wait { retry_at: None });
                    }
                    connect.stage = ConnectStage::SendM4;
                }
                ConnectStage::SendM4 => {
                    self.flush_control_tx();
                    if !self.control_tx.is_empty() {
                        return Ok(StepAction::Wait { retry_at: None });
                    }
                    let ap = connect.ap.as_ref().ok_or(EspError::InvalidState)?;
                    let keys = connect.keys.as_ref().ok_or(EspError::InvalidState)?;
                    let local_mac = self.mac_address();
                    let ethernet = wrap_eapol_ethernet(ap.bssid, local_mac, &keys.m4);
                    if !self.try_send_eapol(IF_STA, &ethernet)? {
                        return Ok(StepAction::Wait { retry_at: None });
                    }
                    log::info!("[wifi] WPA2 M4 sent to bssid={:02x?}", ap.bssid);
                    connect.stage = ConnectStage::AddPairwiseKey;
                }
                ConnectStage::AddPairwiseKey => {
                    let ap = connect.ap.as_ref().ok_or(EspError::InvalidState)?;
                    let keys = connect.keys.as_ref().ok_or(EspError::InvalidState)?;
                    let data =
                        cmd_add_key_data(WIFI_WPA_ALG_CCMP, 0, &keys.temporal_key, ap.bssid, &[]);
                    match self.try_send_command(IF_STA, CMD_ADD_KEY, 0, &data)? {
                        Some(seq) => {
                            connect.expected_seq = seq;
                            connect.stage = ConnectStage::WaitPairwiseKeyResp;
                        }
                        None => return Ok(StepAction::Wait { retry_at: None }),
                    }
                }
                ConnectStage::WaitPairwiseKeyResp => {
                    let Some(response) = self.take_response(CMD_ADD_KEY, connect.expected_seq)
                    else {
                        return Ok(StepAction::Wait { retry_at: None });
                    };
                    match response.status {
                        CMD_RESPONSE_SUCCESS => connect.stage = ConnectStage::AddGroupKey,
                        CMD_RESPONSE_BUSY => {
                            connect.stage = ConnectStage::AddPairwiseKey;
                            return Ok(StepAction::Wait {
                                retry_at: Some(now_nanos.saturating_add(RETRY_DELAY_NANOS)),
                            });
                        }
                        status => {
                            return Err(EspError::Command {
                                cmd: CMD_ADD_KEY,
                                status,
                            });
                        }
                    }
                }
                ConnectStage::AddGroupKey => {
                    let keys = connect.keys.as_ref().ok_or(EspError::InvalidState)?;
                    let data = cmd_add_key_data(
                        WIFI_WPA_ALG_CCMP,
                        u32::from(keys.group_key_index),
                        &keys.group_key,
                        [0; 6],
                        &[],
                    );
                    match self.try_send_command(IF_STA, CMD_ADD_KEY, 0, &data)? {
                        Some(seq) => {
                            connect.expected_seq = seq;
                            connect.stage = ConnectStage::WaitGroupKeyResp;
                        }
                        None => return Ok(StepAction::Wait { retry_at: None }),
                    }
                }
                ConnectStage::WaitGroupKeyResp => {
                    let Some(response) = self.take_response(CMD_ADD_KEY, connect.expected_seq)
                    else {
                        return Ok(StepAction::Wait { retry_at: None });
                    };
                    match response.status {
                        CMD_RESPONSE_SUCCESS => connect.stage = ConnectStage::SendDefaultKey,
                        CMD_RESPONSE_BUSY => {
                            connect.stage = ConnectStage::AddGroupKey;
                            return Ok(StepAction::Wait {
                                retry_at: Some(now_nanos.saturating_add(RETRY_DELAY_NANOS)),
                            });
                        }
                        status => {
                            return Err(EspError::Command {
                                cmd: CMD_ADD_KEY,
                                status,
                            });
                        }
                    }
                }
                ConnectStage::SendDefaultKey => {
                    let keys = connect.keys.as_ref().ok_or(EspError::InvalidState)?;
                    let data = cmd_set_default_key_data(u32::from(keys.group_key_index));
                    match self.try_send_command(IF_STA, CMD_SET_DEFAULT_KEY, 0, &data)? {
                        Some(seq) => {
                            connect.expected_seq = seq;
                            connect.stage = ConnectStage::WaitDefaultKeyResp;
                        }
                        None => return Ok(StepAction::Wait { retry_at: None }),
                    }
                }
                ConnectStage::WaitDefaultKeyResp => {
                    let Some(response) =
                        self.take_response(CMD_SET_DEFAULT_KEY, connect.expected_seq)
                    else {
                        return Ok(StepAction::Wait { retry_at: None });
                    };
                    match response.status {
                        CMD_RESPONSE_SUCCESS => connect.stage = ConnectStage::SendAuthorize,
                        CMD_RESPONSE_BUSY => {
                            connect.stage = ConnectStage::SendDefaultKey;
                            return Ok(StepAction::Wait {
                                retry_at: Some(now_nanos.saturating_add(RETRY_DELAY_NANOS)),
                            });
                        }
                        status => {
                            return Err(EspError::Command {
                                cmd: CMD_SET_DEFAULT_KEY,
                                status,
                            });
                        }
                    }
                }
                ConnectStage::SendAuthorize => {
                    let ap = connect.ap.as_ref().ok_or(EspError::InvalidState)?;
                    let data = cmd_sta_set_authorized_data(ap.bssid, true);
                    match self.try_send_command(IF_STA, CMD_STA_SET_AUTHORIZED, 0, &data)? {
                        Some(seq) => {
                            connect.expected_seq = seq;
                            connect.stage = ConnectStage::WaitAuthorizeResp;
                        }
                        None => return Ok(StepAction::Wait { retry_at: None }),
                    }
                }
                ConnectStage::WaitAuthorizeResp => {
                    let Some(response) =
                        self.take_response(CMD_STA_SET_AUTHORIZED, connect.expected_seq)
                    else {
                        return Ok(StepAction::Wait { retry_at: None });
                    };
                    match response.status {
                        CMD_RESPONSE_SUCCESS => {
                            let ap = connect.ap.as_ref().ok_or(EspError::InvalidState)?;
                            self.finish_station_connect(
                                connect.ssid.clone(),
                                ap.bssid,
                                Mode::Station,
                            );
                            return Ok(StepAction::Complete);
                        }
                        CMD_RESPONSE_BUSY => {
                            connect.stage = ConnectStage::SendAuthorize;
                            return Ok(StepAction::Wait {
                                retry_at: Some(now_nanos.saturating_add(RETRY_DELAY_NANOS)),
                            });
                        }
                        status => {
                            return Err(EspError::Command {
                                cmd: CMD_STA_SET_AUTHORIZED,
                                status,
                            });
                        }
                    }
                }
            }
        }
        Err(EspError::InvalidState)
    }

    fn finish_station_connect(&mut self, ssid: Vec<u8>, bssid: [u8; 6], mode: Mode) {
        self.mode = mode;
        self.connected = true;
        self.current_ssid = Some(ssid);
        self.current_bssid = Some(bssid);
        self.started = true;
        log::info!("[wifi] station connected bssid={bssid:02x?}");
    }

    fn advance_access_point(
        &mut self,
        ap: &mut AccessPointOp,
        now_nanos: u64,
    ) -> Result<StepAction, EspError> {
        for _ in 0..8 {
            if let Some(teardown) = ap.teardown.as_mut() {
                if let Some(action) = self.advance_teardown(teardown, now_nanos)? {
                    return Ok(action);
                }
                ap.teardown = None;
            }
            match ap.stage {
                AccessPointStage::SendInit => {
                    let data = cmd_init_interface_data();
                    match self.try_send_command(IF_AP, CMD_INIT_INTERFACE, 0, &data)? {
                        Some(seq) => {
                            ap.expected_seq = seq;
                            ap.stage = AccessPointStage::WaitInitResp;
                        }
                        None => return Ok(StepAction::Wait { retry_at: None }),
                    }
                }
                AccessPointStage::WaitInitResp => {
                    let Some(response) = self.take_response(CMD_INIT_INTERFACE, ap.expected_seq)
                    else {
                        return Ok(StepAction::Wait { retry_at: None });
                    };
                    match response.status {
                        CMD_RESPONSE_SUCCESS => {
                            self.started = true;
                            self.mode = Mode::AccessPoint;
                            ap.stage = AccessPointStage::SendConfig;
                        }
                        CMD_RESPONSE_BUSY => {
                            ap.stage = AccessPointStage::SendInit;
                            return Ok(StepAction::Wait {
                                retry_at: Some(now_nanos.saturating_add(RETRY_DELAY_NANOS)),
                            });
                        }
                        status => {
                            return Err(EspError::Command {
                                cmd: CMD_INIT_INTERFACE,
                                status,
                            });
                        }
                    }
                }
                AccessPointStage::SendConfig => {
                    let data = cmd_ap_config_data(&ap.ssid, ap.channel);
                    match self.try_send_command(IF_AP, CMD_AP_CONFIG, 0, &data)? {
                        Some(seq) => {
                            ap.expected_seq = seq;
                            ap.stage = AccessPointStage::WaitConfigResp;
                        }
                        None => return Ok(StepAction::Wait { retry_at: None }),
                    }
                }
                AccessPointStage::WaitConfigResp => {
                    let Some(response) = self.take_response(CMD_AP_CONFIG, ap.expected_seq) else {
                        return Ok(StepAction::Wait { retry_at: None });
                    };
                    match response.status {
                        CMD_RESPONSE_SUCCESS => {
                            ap.stage = AccessPointStage::WaitReady;
                            return Ok(StepAction::Wait {
                                retry_at: Some(now_nanos.saturating_add(self.ap_ready_delay_nanos)),
                            });
                        }
                        CMD_RESPONSE_BUSY => {
                            ap.stage = AccessPointStage::SendConfig;
                            return Ok(StepAction::Wait {
                                retry_at: Some(now_nanos.saturating_add(RETRY_DELAY_NANOS)),
                            });
                        }
                        status => {
                            return Err(EspError::Command {
                                cmd: CMD_AP_CONFIG,
                                status,
                            });
                        }
                    }
                }
                AccessPointStage::WaitReady => {
                    self.mode = Mode::AccessPoint;
                    self.connected = true;
                    self.current_ssid = Some(ap.ssid.clone());
                    self.current_bssid = None;
                    self.started = true;
                    log::info!(
                        "[wifi] open access point ready ssid={:?} channel={}",
                        String::from_utf8_lossy(&ap.ssid),
                        ap.channel
                    );
                    return Ok(StepAction::Complete);
                }
            }
        }
        Err(EspError::InvalidState)
    }

    fn advance_disconnect(
        &mut self,
        disconnect: &mut DisconnectOp,
        now_nanos: u64,
    ) -> Result<StepAction, EspError> {
        for _ in 0..4 {
            match disconnect.stage {
                DisconnectStage::Send => {
                    match self.try_send_command(
                        disconnect.if_type,
                        disconnect.command,
                        disconnect.reserved,
                        &disconnect.data,
                    )? {
                        Some(seq) => {
                            disconnect.expected_seq = seq;
                            disconnect.stage = DisconnectStage::WaitResp;
                        }
                        None => return Ok(StepAction::Wait { retry_at: None }),
                    }
                }
                DisconnectStage::WaitResp => {
                    let Some(response) =
                        self.take_response(disconnect.command, disconnect.expected_seq)
                    else {
                        return Ok(StepAction::Wait { retry_at: None });
                    };
                    match response.status {
                        CMD_RESPONSE_SUCCESS | 1 => {
                            if disconnect.if_type == IF_AP {
                                self.reset_interface();
                            } else {
                                self.clear_link();
                            }
                            return Ok(StepAction::Complete);
                        }
                        CMD_RESPONSE_BUSY => {
                            disconnect.stage = DisconnectStage::Send;
                            return Ok(StepAction::Wait {
                                retry_at: Some(now_nanos.saturating_add(RETRY_DELAY_NANOS)),
                            });
                        }
                        status => {
                            return Err(EspError::Command {
                                cmd: disconnect.command,
                                status,
                            });
                        }
                    }
                }
            }
        }
        Err(EspError::InvalidState)
    }

    fn clear_link(&mut self) {
        // Keep started/mode while the firmware interface is still initialized
        // so later teardown and Disconnect target the right interface.
        self.connected = false;
        self.current_ssid = None;
        self.current_bssid = None;
        if !self.started {
            self.mode = Mode::Unknown;
        }
    }

    fn reset_interface(&mut self) {
        self.started = false;
        self.mode = Mode::Unknown;
        self.clear_link();
    }

    fn begin_teardown(&mut self) -> Option<DisconnectOp> {
        if !self.started {
            return None;
        }
        let (if_type, command, reserved, data) = match self.mode {
            Mode::AccessPoint => (IF_AP, CMD_DEINIT_INTERFACE, 0, Vec::new()),
            Mode::Station | Mode::Unknown => {
                let mac = self.current_bssid.unwrap_or([0; 6]);
                (
                    IF_STA,
                    CMD_DISCONNECT,
                    DISCONNECT_TYPE_DEAUTH,
                    cmd_disconnect_data(3, mac),
                )
            }
        };
        self.clear_link();
        Some(DisconnectOp {
            if_type,
            command,
            data,
            reserved,
            stage: DisconnectStage::Send,
            expected_seq: 0,
        })
    }

    fn advance_teardown(
        &mut self,
        teardown: &mut DisconnectOp,
        now_nanos: u64,
    ) -> Result<Option<StepAction>, EspError> {
        for _ in 0..4 {
            match teardown.stage {
                DisconnectStage::Send => {
                    match self.try_send_command(
                        teardown.if_type,
                        teardown.command,
                        teardown.reserved,
                        &teardown.data,
                    )? {
                        Some(seq) => {
                            teardown.expected_seq = seq;
                            teardown.stage = DisconnectStage::WaitResp;
                        }
                        None => return Ok(Some(StepAction::Wait { retry_at: None })),
                    }
                }
                DisconnectStage::WaitResp => {
                    let Some(response) =
                        self.take_response(teardown.command, teardown.expected_seq)
                    else {
                        return Ok(Some(StepAction::Wait { retry_at: None }));
                    };
                    match response.status {
                        CMD_RESPONSE_SUCCESS | 1 => {
                            self.reset_interface();
                            return Ok(None);
                        }
                        CMD_RESPONSE_BUSY => {
                            teardown.stage = DisconnectStage::Send;
                            return Ok(Some(StepAction::Wait {
                                retry_at: Some(now_nanos.saturating_add(RETRY_DELAY_NANOS)),
                            }));
                        }
                        status => {
                            return Err(EspError::Command {
                                cmd: teardown.command,
                                status,
                            });
                        }
                    }
                }
            }
        }
        Err(EspError::InvalidState)
    }

    pub fn clear_op(&mut self) {
        self.op = None;
        self.retry_at = None;
        self.op_error = None;
        self.clear_link();
    }
}

pub enum OpInput {
    Connect {
        ssid: Vec<u8>,
        pmk: Option<[u8; 32]>,
        entropy: Option<[u8; 32]>,
    },
    AccessPoint {
        ssid: Vec<u8>,
        channel: u8,
    },
    Disconnect,
}

#[derive(Debug)]
pub enum Step {
    Complete,
    Wait { retry_at: Option<u64> },
    Failed(EspError),
}

#[cfg(test)]
mod tests {
    use alloc::{boxed::Box, vec, vec::Vec};

    use super::*;
    use crate::{
        protocol::{
            DOORBELL_FROM_CPU_1, ESP_INTERNAL_BOOTUP_EVENT, PKT_CMD_REQUEST, PKT_CMD_RESPONSE,
            SHM_CTRL, SHM_HEAD_OFF, SHM_MAGIC, SHM_MAGIC_OFF, SHM_SIZE, SHM_TAIL_OFF,
            SHM_TO_FW_CTRL, SHM_TO_FW_DATA, SHM_TO_FW_SIZE, SHM_TO_HOST_CTRL, SHM_TO_HOST_DATA,
            SHM_TO_HOST_SIZE, SHM_VERSION, SHM_VERSION_OFF, frame_checksum,
        },
        shm::record_len,
    };

    #[repr(align(16))]
    struct AlignedShm([u8; SHM_SIZE]);

    struct Harness {
        _shm: Box<AlignedShm>,
        _doorbell: Box<[u32; 2]>,
        base: usize,
        doorbell_base: usize,
        state: CoreState,
    }

    impl Harness {
        fn new() -> Self {
            let mut shm = Box::new(AlignedShm([0; SHM_SIZE]));
            let base = shm.0.as_mut_ptr() as usize;
            let doorbell = Box::new([0u32; 2]);
            let doorbell_base = doorbell.as_ptr() as usize;
            unsafe {
                write32_raw(base + SHM_CTRL + SHM_MAGIC_OFF, SHM_MAGIC);
                write32_raw(base + SHM_CTRL + SHM_VERSION_OFF, SHM_VERSION);
            }
            let transport = unsafe { ShmTransport::new(base, doorbell_base) }.unwrap();
            let state = CoreState::new(transport, 30_000_000_000, 100_000_000);
            Self {
                _shm: shm,
                _doorbell: doorbell,
                base,
                doorbell_base,
                state,
            }
        }

        fn ring_write(&self, offset: usize, size: usize, pos: u32, bytes: &[u8]) {
            let off = pos as usize & (size - 1);
            let first = bytes.len().min(size - off);
            unsafe {
                core::ptr::copy_nonoverlapping(
                    bytes.as_ptr(),
                    (self.base + offset + off) as *mut u8,
                    first,
                );
                if first < bytes.len() {
                    core::ptr::copy_nonoverlapping(
                        bytes[first..].as_ptr(),
                        (self.base + offset) as *mut u8,
                        bytes.len() - first,
                    );
                }
            }
        }

        fn ring_read(&self, offset: usize, size: usize, pos: u32, out: &mut [u8]) {
            let off = pos as usize & (size - 1);
            let first = out.len().min(size - off);
            unsafe {
                core::ptr::copy_nonoverlapping(
                    (self.base + offset + off) as *const u8,
                    out.as_mut_ptr(),
                    first,
                );
                if first < out.len() {
                    core::ptr::copy_nonoverlapping(
                        (self.base + offset) as *const u8,
                        out[first..].as_mut_ptr(),
                        out.len() - first,
                    );
                }
            }
        }

        fn queue_host_frame(&mut self, frame: &[u8]) {
            let head = unsafe { read32_raw(self.base + SHM_TO_HOST_CTRL + SHM_HEAD_OFF) };
            let need = record_len(frame.len()) as u32;
            self.ring_write(
                SHM_TO_HOST_DATA,
                SHM_TO_HOST_SIZE,
                head,
                &(frame.len() as u32).to_le_bytes(),
            );
            self.ring_write(
                SHM_TO_HOST_DATA,
                SHM_TO_HOST_SIZE,
                head.wrapping_add(4),
                frame,
            );
            unsafe {
                write32_raw(
                    self.base + SHM_TO_HOST_CTRL + SHM_HEAD_OFF,
                    head.wrapping_add(need),
                );
            }
        }

        fn first_fw_frame(&self) -> Vec<u8> {
            let mut len_bytes = [0u8; 4];
            self.ring_read(SHM_TO_FW_DATA, SHM_TO_FW_SIZE, 0, &mut len_bytes);
            let len = u32::from_le_bytes(len_bytes) as usize;
            let mut frame = vec![0u8; len];
            self.ring_read(SHM_TO_FW_DATA, SHM_TO_FW_SIZE, 4, &mut frame);
            frame
        }

        fn read_doorbell(&self) -> u32 {
            unsafe { read32_raw(self.doorbell_base + DOORBELL_FROM_CPU_1) }
        }

        fn set_fw_head(&mut self, value: u32) {
            unsafe { write32_raw(self.base + SHM_TO_FW_CTRL + SHM_HEAD_OFF, value) };
        }

        fn take_commands(&mut self) -> Vec<Command> {
            let head = unsafe { read32_raw(self.base + SHM_TO_FW_CTRL + SHM_HEAD_OFF) };
            let mut tail = unsafe { read32_raw(self.base + SHM_TO_FW_CTRL + SHM_TAIL_OFF) };
            let mut commands = Vec::new();
            while tail != head {
                let mut len_bytes = [0u8; 4];
                self.ring_read(SHM_TO_FW_DATA, SHM_TO_FW_SIZE, tail, &mut len_bytes);
                let len = u32::from_le_bytes(len_bytes) as usize;
                let mut frame = vec![0u8; len];
                self.ring_read(
                    SHM_TO_FW_DATA,
                    SHM_TO_FW_SIZE,
                    tail.wrapping_add(4),
                    &mut frame,
                );
                tail = tail.wrapping_add(record_len(len) as u32);
                commands.push(parse_command(frame));
            }
            unsafe { write32_raw(self.base + SHM_TO_FW_CTRL + SHM_TAIL_OFF, head) };
            commands
        }

        fn respond(&mut self, cmd: u8, status: u8, seq: u16) {
            let mut payload = Vec::from([cmd, status, 0, 0]);
            payload.extend_from_slice(&seq.to_le_bytes());
            payload.extend_from_slice(&[0, 0]);
            let frame = build_frame(IF_STA, 0, PKT_CMD_RESPONSE, &payload);
            self.queue_host_frame(&frame);
            self.state.pump(8);
        }
    }

    #[derive(Debug)]
    struct Command {
        if_type: u8,
        cmd: u8,
        seq: u16,
        reserved: u8,
        data: Vec<u8>,
    }

    fn parse_command(frame: Vec<u8>) -> Command {
        assert_eq!(frame[2], PKT_CMD_REQUEST);
        let payload = &frame[crate::protocol::PAYLOAD_HEADER_LEN..];
        let data_len = usize::from(u16::from_le_bytes([payload[2], payload[3]]));
        Command {
            if_type: frame[0] & 0x0f,
            cmd: payload[0],
            seq: u16::from_le_bytes([payload[4], payload[5]]),
            reserved: payload[6],
            data: payload[8..8 + data_len].to_vec(),
        }
    }

    fn boot_payload(capabilities: u32) -> Vec<u8> {
        let mut tlvs = Vec::new();
        tlvs.extend_from_slice(&[0, 4]);
        tlvs.extend_from_slice(&capabilities.to_le_bytes());
        tlvs.extend_from_slice(&[1, 12, b'A', b'P', b'P', 0, 0, 1, 0, 0, 0, 0, 0, 0]);
        tlvs.extend_from_slice(&[3, 1, 0x20]);
        tlvs.extend_from_slice(&[5, 4]);
        tlvs.extend_from_slice(&0x4000u32.to_le_bytes());
        tlvs.extend_from_slice(&[8, 7, 0x02, 0, 0, 0, 0, 1, 1]);
        let tlv_len = u8::try_from(tlvs.len()).unwrap();
        let mut payload = Vec::new();
        payload.push(ESP_INTERNAL_BOOTUP_EVENT);
        payload.push(0);
        payload.extend_from_slice(&(tlvs.len() as u16 + 1).to_le_bytes());
        payload.push(tlv_len);
        payload.extend_from_slice(&[0, 0, 0]);
        payload.extend_from_slice(&tlvs);
        payload
    }

    fn seal_checksum(frame: &mut [u8]) {
        let sum = frame_checksum(frame).to_le_bytes();
        frame[8..10].copy_from_slice(&sum);
    }

    #[test]
    fn dispatch_routes_hci_and_wifi_frames_by_if_type() {
        let mut h = Harness::new();
        let boot = build_frame(IF_INTERNAL, 0, PKT_EVENT, &boot_payload(0x200));
        h.queue_host_frame(&boot);
        h.state.pump(8);
        assert!(h.state.boot.is_some());

        let hci_payload = [0x04, 0x0e, 0x04, 0x01, 0x03, 0x0c, 0x00];
        let hci = build_frame(IF_HCI, 0, PKT_DATA, &hci_payload);
        let wifi_payload = [0u8; 14];
        let wifi = build_frame(IF_STA, 0, PKT_DATA, &wifi_payload);
        h.queue_host_frame(&hci);
        h.queue_host_frame(&wifi);
        h.state.pump(8);

        assert_eq!(h.state.hci_rx.len(), 1);
        assert_eq!(h.state.hci_rx.front().unwrap(), &hci_payload);
        assert_eq!(h.state.rx_data.len(), 1);
        assert_eq!(h.state.rx_data.front().unwrap(), &wifi_payload);
        assert_eq!(h.state.stats.hci_rx_frames, 1);
        assert_eq!(h.state.stats.rx_data_frames, 1);
        assert_eq!(h.state.take_hci_rx().unwrap(), hci_payload);
        assert!(h.state.take_hci_rx().is_none());
        assert_eq!(h.state.rx_data.len(), 1);
    }

    #[test]
    fn shared_checksum_policy_gates_boot_and_hci_frames() {
        let mut h = Harness::new();
        let mut boot = build_frame(
            IF_INTERNAL,
            0,
            PKT_EVENT,
            &boot_payload(0x200 | CAPABILITY_CHECKSUM_ENABLED),
        );
        seal_checksum(&mut boot);
        h.queue_host_frame(&boot);
        h.state.pump(8);
        assert!(h.state.boot.is_some());
        assert!(h.state.transport.checksum_enabled());

        let payload = [0x04, 0x0e, 0x04, 0x01, 0x03, 0x0c, 0x00];
        let bad = build_frame(IF_HCI, 0, PKT_DATA, &payload);
        h.queue_host_frame(&bad);
        h.state.pump(8);
        assert!(h.state.hci_rx.is_empty());
        assert_eq!(h.state.stats.bad_frames, 1);

        let mut good = build_frame(IF_HCI, 0, PKT_DATA, &payload);
        seal_checksum(&mut good);
        h.queue_host_frame(&good);
        h.state.pump(8);
        assert_eq!(h.state.take_hci_rx().unwrap(), payload);
        assert_eq!(h.state.stats.bad_frames, 1);
    }

    #[test]
    fn hci_tx_shares_transport_header_checksum_and_doorbell() {
        let mut h = Harness::new();
        h.state.transport.set_checksum_enabled(true);
        assert_eq!(h.state.send_hci_h4(&[0x01, 0x03, 0x0c, 0x00]), Ok(()));
        let frame = h.first_fw_frame();
        assert_eq!(frame.len(), 12 + 3);
        assert_eq!(frame[0], IF_HCI);
        assert_eq!(frame[2], PKT_DATA);
        assert_eq!(frame[11], 0x01);
        assert_eq!(u16::from_le_bytes([frame[4], frame[5]]), 3);
        assert_eq!(&frame[12..], &[0x03, 0x0c, 0x00]);
        let stored = u16::from_le_bytes([frame[8], frame[9]]);
        assert_ne!(stored, 0);
        assert_eq!(stored, frame_checksum(&frame));
        assert_eq!(h.read_doorbell(), 1);
        assert_eq!(h.state.stats.hci_tx_frames, 1);
        assert_eq!(h.state.send_hci_h4(&[]), Err(HciSendError::EmptyPacket));

        h.set_fw_head(SHM_TO_FW_SIZE as u32);
        unsafe { write32_raw(h.base + SHM_TO_FW_CTRL + SHM_TAIL_OFF, 0) };
        assert_eq!(
            h.state.send_hci_h4(&[0x01, 0x03, 0x0c, 0x00]),
            Err(HciSendError::Full)
        );
    }

    unsafe fn read32_raw(address: usize) -> u32 {
        // SAFETY: test harness passes aligned mapped storage addresses.
        unsafe { core::ptr::read_volatile(address as *const u32) }
    }

    unsafe fn write32_raw(address: usize, value: u32) {
        // SAFETY: test harness passes aligned mapped storage addresses.
        unsafe { core::ptr::write_volatile(address as *mut u32, value) };
    }
    fn station_link(state: &mut CoreState) {
        state.started = true;
        state.mode = Mode::Station;
        state.connected = true;
        state.current_ssid = Some(b"old".to_vec());
        state.current_bssid = Some([1, 2, 3, 4, 5, 6]);
    }

    #[test]
    fn switch_access_point_to_station_tears_down_ap_before_init() {
        let mut h = Harness::new();
        h.state.started = true;
        h.state.mode = Mode::AccessPoint;
        h.state.connected = true;
        h.state.current_ssid = Some(b"ap".to_vec());

        let action = h
            .state
            .start_operation(
                OpInput::Connect {
                    ssid: b"esp".to_vec(),
                    pmk: None,
                    entropy: None,
                },
                0,
            )
            .unwrap();
        assert!(matches!(action, StepAction::Wait { .. }));
        let commands = h.take_commands();
        assert_eq!(commands.len(), 1);
        assert_eq!(commands[0].if_type, IF_AP);
        assert_eq!(commands[0].cmd, CMD_DEINIT_INTERFACE);
        assert!(!h.state.connected);
        assert_eq!(h.state.current_ssid, None);

        h.respond(commands[0].cmd, CMD_RESPONSE_SUCCESS, commands[0].seq);
        assert!(matches!(h.state.step(1), Step::Wait { .. }));
        let commands = h.take_commands();
        assert_eq!(commands.len(), 1);
        assert_eq!(commands[0].if_type, IF_STA);
        assert_eq!(commands[0].cmd, CMD_INIT_INTERFACE);

        h.respond(commands[0].cmd, 0x7f, commands[0].seq);
        assert!(matches!(
            h.state.step(2),
            Step::Failed(EspError::Command {
                cmd: CMD_INIT_INTERFACE,
                status: 0x7f
            })
        ));
        assert!(!h.state.connected);
        assert!(!h.state.started);
        assert_eq!(h.state.mode, Mode::Unknown);
        assert_eq!(h.state.current_ssid, None);
        assert_eq!(h.state.current_bssid, None);
    }

    #[test]
    fn switch_station_to_access_point_tears_down_old_interface() {
        let mut h = Harness::new();
        station_link(&mut h.state);

        let action = h
            .state
            .start_operation(
                OpInput::AccessPoint {
                    ssid: b"esp".to_vec(),
                    channel: 6,
                },
                0,
            )
            .unwrap();
        assert!(matches!(action, StepAction::Wait { .. }));
        let commands = h.take_commands();
        assert_eq!(commands.len(), 1);
        assert_eq!(commands[0].if_type, IF_STA);
        assert_eq!(commands[0].cmd, CMD_DISCONNECT);
        assert_eq!(commands[0].reserved, DISCONNECT_TYPE_DEAUTH);
        assert_eq!(commands[0].data, cmd_disconnect_data(3, [1, 2, 3, 4, 5, 6]));
        assert!(!h.state.connected);
        assert_eq!(h.state.current_ssid, None);
        assert_eq!(h.state.current_bssid, None);
        assert_eq!(h.state.mode, Mode::Station);

        h.respond(commands[0].cmd, CMD_RESPONSE_SUCCESS, commands[0].seq);
        assert!(matches!(h.state.step(1), Step::Wait { .. }));
        let commands = h.take_commands();
        assert_eq!(commands.len(), 1);
        assert_eq!(commands[0].if_type, IF_AP);
        assert_eq!(commands[0].cmd, CMD_INIT_INTERFACE);

        h.respond(commands[0].cmd, CMD_RESPONSE_SUCCESS, commands[0].seq);
        assert!(matches!(h.state.step(2), Step::Wait { .. }));
        assert!(h.state.started);
        assert_eq!(h.state.mode, Mode::AccessPoint);
        let commands = h.take_commands();
        assert_eq!(commands.len(), 1);
        assert_eq!(commands[0].if_type, IF_AP);
        assert_eq!(commands[0].cmd, CMD_AP_CONFIG);

        h.respond(commands[0].cmd, CMD_RESPONSE_SUCCESS, commands[0].seq);
        assert!(matches!(h.state.step(3), Step::Wait { retry_at: Some(_) }));
        assert!(matches!(
            h.state.step(3 + h.state.ap_ready_delay_nanos),
            Step::Complete
        ));
        assert!(h.state.connected);
        assert_eq!(h.state.mode, Mode::AccessPoint);
    }

    #[test]
    fn access_point_config_failure_keeps_interface_for_deinit() {
        let mut h = Harness::new();
        let action = h
            .state
            .start_operation(
                OpInput::AccessPoint {
                    ssid: b"esp".to_vec(),
                    channel: 6,
                },
                0,
            )
            .unwrap();
        assert!(matches!(action, StepAction::Wait { .. }));
        let commands = h.take_commands();
        assert_eq!(commands.len(), 1);
        assert_eq!(commands[0].if_type, IF_AP);
        assert_eq!(commands[0].cmd, CMD_INIT_INTERFACE);

        h.respond(commands[0].cmd, CMD_RESPONSE_SUCCESS, commands[0].seq);
        assert!(matches!(h.state.step(1), Step::Wait { .. }));
        assert!(h.state.started);
        assert_eq!(h.state.mode, Mode::AccessPoint);
        let commands = h.take_commands();
        assert_eq!(commands.len(), 1);
        assert_eq!(commands[0].cmd, CMD_AP_CONFIG);

        h.respond(commands[0].cmd, 1, commands[0].seq);
        assert!(matches!(
            h.state.step(2),
            Step::Failed(EspError::Command {
                cmd: CMD_AP_CONFIG,
                status: 1
            })
        ));
        assert!(!h.state.connected);
        assert!(h.state.started);
        assert_eq!(h.state.mode, Mode::AccessPoint);
        assert_eq!(h.state.current_ssid, None);

        let action = h.state.start_operation(OpInput::Disconnect, 3).unwrap();
        assert!(matches!(action, StepAction::Wait { .. }));
        let commands = h.take_commands();
        assert_eq!(commands.len(), 1);
        assert_eq!(commands[0].if_type, IF_AP);
        assert_eq!(commands[0].cmd, CMD_DEINIT_INTERFACE);

        h.respond(commands[0].cmd, CMD_RESPONSE_SUCCESS, commands[0].seq);
        assert!(matches!(h.state.step(4), Step::Complete));
        assert!(!h.state.started);
        assert_eq!(h.state.mode, Mode::Unknown);
        assert!(!h.state.connected);
    }

    #[test]
    fn failed_teardown_and_timeout_clear_link_state() {
        let mut h = Harness::new();
        station_link(&mut h.state);
        let action = h
            .state
            .start_operation(
                OpInput::Connect {
                    ssid: b"esp".to_vec(),
                    pmk: None,
                    entropy: None,
                },
                0,
            )
            .unwrap();
        assert!(matches!(action, StepAction::Wait { .. }));
        let commands = h.take_commands();
        assert_eq!(commands.len(), 1);
        assert_eq!(commands[0].cmd, CMD_DISCONNECT);
        assert!(!h.state.connected);
        assert_eq!(h.state.current_ssid, None);

        let mut h = {
            // Rebuild a fresh harness to exercise an independent timeout path.
            let mut timeout = Harness::new();
            let action = timeout
                .state
                .start_operation(
                    OpInput::AccessPoint {
                        ssid: b"esp".to_vec(),
                        channel: 1,
                    },
                    0,
                )
                .unwrap();
            assert!(matches!(action, StepAction::Wait { .. }));
            let mut init = timeout.take_commands();
            assert_eq!(init.len(), 1);
            let init = init.remove(0);
            timeout.respond(init.cmd, CMD_RESPONSE_SUCCESS, init.seq);
            assert!(matches!(timeout.state.step(1), Step::Wait { .. }));
            assert!(timeout.state.started);
            assert_eq!(timeout.state.mode, Mode::AccessPoint);
            timeout.take_commands();
            let deadline = timeout.state.control_timeout_nanos + 2;
            assert!(matches!(
                timeout.state.step(deadline),
                Step::Failed(EspError::Timeout)
            ));
            assert!(!timeout.state.connected);
            assert_eq!(timeout.state.current_ssid, None);
            assert!(timeout.state.started);
            assert_eq!(timeout.state.mode, Mode::AccessPoint);
            timeout
        };

        let action = h.state.start_operation(OpInput::Disconnect, 0).unwrap();
        assert!(matches!(action, StepAction::Wait { .. }));
        let commands = h.take_commands();
        assert_eq!(commands.len(), 1);
        assert_eq!(commands[0].cmd, CMD_DEINIT_INTERFACE);
        h.state.clear_op();
        assert!(!h.state.connected);
        assert_eq!(h.state.current_ssid, None);
        assert_eq!(h.state.current_bssid, None);
    }

    #[test]
    fn failed_teardown_command_clears_link() {
        let mut h = Harness::new();
        station_link(&mut h.state);
        let action = h
            .state
            .start_operation(
                OpInput::AccessPoint {
                    ssid: b"esp".to_vec(),
                    channel: 6,
                },
                0,
            )
            .unwrap();
        assert!(matches!(action, StepAction::Wait { .. }));
        let commands = h.take_commands();
        assert_eq!(commands.len(), 1);
        h.respond(commands[0].cmd, 0x7f, commands[0].seq);
        assert!(matches!(
            h.state.step(1),
            Step::Failed(EspError::Command {
                cmd: CMD_DISCONNECT,
                status: 0x7f
            })
        ));
        assert!(!h.state.connected);
        assert_eq!(h.state.current_ssid, None);
        assert_eq!(h.state.current_bssid, None);
        assert!(h.state.started);
        assert_eq!(h.state.mode, Mode::Station);
    }
}
