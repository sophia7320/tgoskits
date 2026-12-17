//! ESP-Hosted shared-memory transport for the ESP32-S31.
//!
//! The firmware runs on hart 0 and this kernel on hart 1.  Frames travel
//! through two byte rings in internal SRAM at [`SHM_BASE`]; each record is a
//! little-endian 32-bit frame length followed by one USB-style ESP-Hosted
//! frame padded to four bytes.  The cross-core doorbell pair sits at
//! [`DOORBELL_BASE`]: offset 0 notifies the firmware, offset 4 notifies this
//! host.  The firmware's source lives in the vendor tree, and the register
//! semantics are the ones documented for the ESP32-S31 hosted shared-memory
//! transport.

use alloc::vec::Vec;
use core::sync::atomic::{Ordering, fence};

/// Shared block in internal SRAM.
pub const SHM_BASE: usize = 0x2f05_0000;
/// Total mapped shared block.
pub const SHM_SIZE: usize = 0xd000;
/// Doorbell register pair: `+0` FROM_CPU_1 (to firmware), `+4` FROM_CPU_2 (to host).
pub const DOORBELL_BASE: usize = 0x2058_6014;
/// Doorbell window length.
pub const DOORBELL_SIZE: usize = 8;

pub const DOORBELL_TO_FW: usize = 0x0;
pub const DOORBELL_TO_HOST: usize = 0x4;

pub const SHM_MAGIC: u32 = 0x4d48_5345; // "ESHM"
pub const SHM_VERSION: u32 = 2;

/// Host request bits in the shared control word.
pub const REQ_READY_REPLAY: u32 = 1 << 0;
pub const REQ_POWEROFF: u32 = 1 << 1;

/// Wire frame header size (the packed `esp_payload_header`).
pub const FRAME_HEADER_LEN: usize = 12;
/// Largest frame the firmware ring accepts.
pub const TO_FW_FRAME_MAX: usize = 8 * 1024;
/// Largest frame the host ring accepts.
pub const TO_HOST_FRAME_MAX: usize = 16 * 1024;

/// Interface types used by ESP-Hosted frames.
pub const IF_STA: u8 = 0;
pub const IF_AP: u8 = 1;
pub const IF_HCI: u8 = 2;
pub const IF_INTERNAL: u8 = 3;
pub const IF_TEST: u8 = 4;
pub const IF_RCP: u8 = 5;
pub const IF_MONITOR: u8 = 6;

/// Frame packet types.
pub const PACKET_TYPE_DATA: u8 = 0;
pub const PACKET_TYPE_COMMAND_REQUEST: u8 = 1;
pub const PACKET_TYPE_COMMAND_RESPONSE: u8 = 2;
pub const PACKET_TYPE_EVENT: u8 = 3;
pub const PACKET_TYPE_EAPOL: u8 = 4;
pub const PACKET_TYPE_RCP_SESSION: u8 = 5;
pub const PACKET_TYPE_MONITOR: u8 = 6;

/// Firmware capability bits advertised in the boot event.
pub const CAP_CHECKSUM_ENABLED: u32 = 1 << 7;
pub const CAP_BT_USB_SUPPORT: u32 = 1 << 10;

const CTRL: usize = 0x0000;
const MAGIC_OFF: usize = 0x00;
const VERSION_OFF: usize = 0x04;
const HOST_REQ_OFF: usize = 0x08;
const HEAD_OFF: usize = 0x00;
const TAIL_OFF: usize = 0x40;
const WAIT_OFF: usize = 0x80;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct Ring {
    ctrl: usize,
    data: usize,
    size: usize,
}

const TO_HOST: Ring = Ring {
    ctrl: 0x0100,
    data: 0x5000,
    size: 0x8000,
};
const TO_FW: Ring = Ring {
    ctrl: 0x0200,
    data: 0x1000,
    size: 0x4000,
};

/// Length of one ring record (4-byte length plus the frame padded to 4 bytes).
pub const fn record_len(frame_len: usize) -> usize {
    4 + ((frame_len + 3) & !3)
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ShmError {
    /// Record length is outside the ring or frame bounds.
    BadFrame(usize),
    /// Caller-provided buffer is smaller than the frame.
    BufferTooSmall(usize),
    /// Shared block does not carry the ESP-Hosted magic/version.
    NotReady { magic: u32, version: u32 },
}

/// Host end of the ESP32-S31 shared-memory transport.
///
/// The caller maps the two windows once and owns all access from one worker
/// thread.  The doorbell IRQ handler only writes zero to [`DOORBELL_TO_HOST`]
/// through a separate raw address, so this object never needs a lock.
#[derive(Debug)]
pub struct ShmTransport {
    shm: usize,
    doorbell: usize,
    checksum_enabled: bool,
    /// Frames successfully handed to the firmware.
    pub tx_frames: u64,
    /// Frames consumed from the firmware ring.
    pub rx_frames: u64,
}

impl ShmTransport {
    /// Creates a transport over already mapped windows.
    ///
    /// `shm` must point at `SHM_BASE` for `SHM_SIZE` bytes and `doorbell` at
    /// `DOORBELL_BASE` for `DOORBELL_SIZE` bytes.
    pub const fn new(shm: usize, doorbell: usize) -> Self {
        Self {
            shm,
            doorbell,
            checksum_enabled: false,
            tx_frames: 0,
            rx_frames: 0,
        }
    }

    fn read32(&self, off: usize) -> u32 {
        // SAFETY: offsets are 4-byte aligned inside the mapped shared block.
        unsafe { core::ptr::read_volatile((self.shm + off) as *const u32) }
    }

    fn write32(&self, off: usize, value: u32) {
        // SAFETY: offsets are 4-byte aligned inside the mapped shared block.
        unsafe { core::ptr::write_volatile((self.shm + off) as *mut u32, value) }
    }

    fn read_byte(&self, off: usize) -> u8 {
        // SAFETY: `off` is inside the mapped shared block.
        unsafe { core::ptr::read_volatile((self.shm + off) as *const u8) }
    }

    fn write_byte(&self, off: usize, value: u8) {
        // SAFETY: `off` is inside the mapped shared block.
        unsafe { core::ptr::write_volatile((self.shm + off) as *mut u8, value) }
    }

    fn doorbell_write(&self, off: usize, value: u32) {
        // SAFETY: `doorbell` maps the 8-byte FROM_CPU register pair.
        unsafe { core::ptr::write_volatile((self.doorbell + off) as *mut u32, value) }
    }

    /// Reads the firmware magic word.
    pub fn magic(&self) -> u32 {
        self.read32(CTRL + MAGIC_OFF)
    }

    /// Reads the protocol version word.
    pub fn version(&self) -> u32 {
        self.read32(CTRL + VERSION_OFF)
    }

    /// Checks that the firmware published the shared-memory transport.
    pub fn ready(&self) -> Result<(), ShmError> {
        let magic = self.magic();
        let version = self.version();
        if magic == SHM_MAGIC && version == SHM_VERSION {
            Ok(())
        } else {
            Err(ShmError::NotReady { magic, version })
        }
    }

    /// Enables frame checksums when the firmware's boot capability requires them.
    pub fn set_checksum_enabled(&mut self, enabled: bool) {
        self.checksum_enabled = enabled;
    }

    /// Returns whether outgoing frames carry a checksum.
    pub const fn checksum_enabled(&self) -> bool {
        self.checksum_enabled
    }

    /// Rings the firmware doorbell (`FROM_CPU_1`).
    pub fn ring_firmware(&self) {
        fence(Ordering::SeqCst);
        self.doorbell_write(DOORBELL_TO_FW, 1);
    }

    /// Asks the firmware to replay its boot event.
    pub fn request_ready_replay(&self) {
        let req = self.read32(CTRL + HOST_REQ_OFF);
        self.write32(CTRL + HOST_REQ_OFF, req | REQ_READY_REPLAY);
        self.ring_firmware();
    }

    /// Returns true when the receive ring holds at least one record.
    pub fn has_rx(&self) -> bool {
        self.read32(TO_HOST.ctrl + HEAD_OFF) != self.read32(TO_HOST.ctrl + TAIL_OFF)
    }

    fn ring_copy_in(&self, ring: &Ring, pos: u32, data: &[u8]) {
        let off = (pos as usize) & (ring.size - 1);
        let first = data.len().min(ring.size - off);
        for (i, &b) in data[..first].iter().enumerate() {
            self.write_byte(ring.data + off + i, b);
        }
        for (i, &b) in data[first..].iter().enumerate() {
            self.write_byte(ring.data + i, b);
        }
    }

    fn ring_copy_out(&self, ring: &Ring, pos: u32, data: &mut [u8]) {
        let off = (pos as usize) & (ring.size - 1);
        let first = data.len().min(ring.size - off);
        for (i, b) in data[..first].iter_mut().enumerate() {
            *b = self.read_byte(ring.data + off + i);
        }
        for (i, b) in data[first..].iter_mut().enumerate() {
            *b = self.read_byte(ring.data + i);
        }
    }

    /// Adds one frame to the to-firmware ring.
    ///
    /// Returns `Ok(false)` when the ring has no room; the caller retries later.
    pub fn send_frame(&mut self, frame: &[u8]) -> Result<bool, ShmError> {
        if frame.len() < FRAME_HEADER_LEN || frame.len() > TO_FW_FRAME_MAX {
            return Err(ShmError::BadFrame(frame.len()));
        }
        let head = self.read32(TO_FW.ctrl + HEAD_OFF);
        let tail = self.read32(TO_FW.ctrl + TAIL_OFF);
        let used = head.wrapping_sub(tail);
        let need = record_len(frame.len()) as u32;
        if used > TO_FW.size as u32 || need > TO_FW.size as u32 - used {
            return Ok(false);
        }

        self.ring_copy_in(&TO_FW, head.wrapping_add(4), frame);
        self.ring_copy_in(&TO_FW, head, &(frame.len() as u32).to_le_bytes());
        // The firmware reads head, then the frame.
        fence(Ordering::Release);
        self.write32(TO_FW.ctrl + HEAD_OFF, head.wrapping_add(need));
        fence(Ordering::SeqCst);
        let kick = self.read32(TO_FW.ctrl + TAIL_OFF) == head;
        if kick {
            self.ring_firmware();
        }
        self.tx_frames += 1;
        Ok(true)
    }

    fn release_to_host(&self, tail: u32) {
        fence(Ordering::SeqCst);
        self.write32(TO_HOST.ctrl + TAIL_OFF, tail);
        fence(Ordering::SeqCst);
        if self.read32(TO_HOST.ctrl + WAIT_OFF) != 0 {
            self.write32(TO_HOST.ctrl + WAIT_OFF, 0);
            self.ring_firmware();
        }
    }

    /// Reads one frame from the to-host ring into `buf`.
    pub fn recv_frame(&mut self, buf: &mut [u8]) -> Result<Option<usize>, ShmError> {
        let tail = self.read32(TO_HOST.ctrl + TAIL_OFF);
        let head = self.read32(TO_HOST.ctrl + HEAD_OFF);
        if head == tail {
            return Ok(None);
        }
        // The firmware wrote the frame before publishing head.
        fence(Ordering::Acquire);

        let mut len_bytes = [0u8; 4];
        self.ring_copy_out(&TO_HOST, tail, &mut len_bytes);
        let len = u32::from_le_bytes(len_bytes) as usize;
        let need = record_len(len) as u32;
        let available = head.wrapping_sub(tail);
        if !(FRAME_HEADER_LEN..=TO_HOST.size).contains(&len)
            || len > TO_HOST_FRAME_MAX
            || need > available
        {
            // A broken record drops the rest of the ring; the host recovers.
            self.release_to_host(head);
            return Err(ShmError::BadFrame(len));
        }
        if len > buf.len() {
            self.release_to_host(tail.wrapping_add(need));
            return Err(ShmError::BufferTooSmall(len));
        }
        self.ring_copy_out(&TO_HOST, tail.wrapping_add(4), &mut buf[..len]);
        self.release_to_host(tail.wrapping_add(need));
        self.rx_frames += 1;
        Ok(Some(len))
    }
}

/// Decoded ESP-Hosted frame header.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct FrameHeader {
    pub if_type: u8,
    pub if_num: u8,
    pub flags: u8,
    pub packet_type: u8,
    pub len: u16,
    pub offset: u16,
    pub hci_pkt_type: u8,
}

/// Parses and validates the packed 12-byte frame header.
pub fn parse_header(frame: &[u8]) -> Option<FrameHeader> {
    if frame.len() < FRAME_HEADER_LEN {
        return None;
    }
    let iface = frame[0];
    let len = u16::from_le_bytes([frame[4], frame[5]]);
    let offset = u16::from_le_bytes([frame[6], frame[7]]);
    // The USB transport allows header alignment padding up to 4 bytes.
    let offset_usize = offset as usize;
    if !(FRAME_HEADER_LEN..=FRAME_HEADER_LEN + 4).contains(&offset_usize)
        || len == 0
        || offset_usize + len as usize > frame.len()
    {
        return None;
    }
    Some(FrameHeader {
        if_type: iface & 0x0f,
        if_num: iface >> 4,
        flags: frame[1],
        packet_type: frame[2],
        len,
        offset,
        hci_pkt_type: frame[11],
    })
}

impl FrameHeader {
    /// Returns the payload bytes described by this header.
    pub fn payload<'a>(&self, frame: &'a [u8]) -> Option<&'a [u8]> {
        let start = self.offset as usize;
        let end = start.checked_add(self.len as usize)?;
        frame.get(start..end)
    }
}

/// 16-bit byte-sum checksum with the checksum field zeroed.
pub fn frame_checksum(frame: &[u8]) -> u16 {
    let mut sum = 0u16;
    for (i, &byte) in frame.iter().enumerate() {
        if i == 8 || i == 9 {
            continue;
        }
        sum = sum.wrapping_add(byte as u16);
    }
    sum
}

/// Encodes one HCI payload for the firmware transport.
pub fn encode_hci_frame(h4_type: u8, payload: &[u8], checksum_enabled: bool, out: &mut Vec<u8>) {
    out.clear();
    out.reserve(FRAME_HEADER_LEN + payload.len());
    out.push(IF_HCI);
    out.push(0);
    out.push(PACKET_TYPE_DATA);
    out.push(0);
    out.extend_from_slice(&(payload.len() as u16).to_le_bytes());
    out.extend_from_slice(&(FRAME_HEADER_LEN as u16).to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.push(0);
    out.push(h4_type);
    out.extend_from_slice(payload);
    if checksum_enabled {
        let checksum = frame_checksum(out);
        out[8..10].copy_from_slice(&checksum.to_le_bytes());
    }
}

/// Parsed ESP-Hosted boot event metadata.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct BootInfo {
    pub seen: u32,
    pub capabilities: u32,
    pub ext_capabilities: u32,
    pub chip_id: u8,
    pub rx_buf_size: Option<u32>,
    pub base_mac: Option<[u8; 6]>,
}

impl BootInfo {
    /// Returns true when the mandatory capability, firmware data and chip ID tags were present.
    pub fn mandatory_tags_present(&self) -> bool {
        self.seen & 0b1011 == 0b1011
    }

    /// Returns true when the firmware requires transport checksums.
    pub const fn checksum_enabled(&self) -> bool {
        self.capabilities & CAP_CHECKSUM_ENABLED != 0
    }

    /// Parses the payload of an `ESP_INTERNAL_BOOTUP_EVENT` frame.
    pub fn parse(payload: &[u8]) -> Option<Self> {
        if payload.len() < 8 || payload[0] != 1 || payload[1] != 0 {
            return None;
        }
        let header_len = u16::from_le_bytes([payload[2], payload[3]]) as usize;
        let data_len = payload[4] as usize;
        if header_len != data_len + 1 || 8 + data_len > payload.len() {
            return None;
        }
        let mut info = Self::default();
        let mut offset = 0;
        let data = &payload[8..8 + data_len];
        while offset < data.len() {
            if offset + 2 > data.len() {
                return None;
            }
            let tag = data[offset];
            let len = data[offset + 1] as usize;
            offset += 2;
            if offset + len > data.len() {
                return None;
            }
            let value = &data[offset..offset + len];
            offset += len;
            if tag < 32 {
                let bit = 1u32 << tag;
                if tag <= 8 && tag != 4 && info.seen & bit != 0 {
                    return None;
                }
                info.seen |= bit;
            }
            match tag {
                0 => {
                    info.capabilities = match len {
                        1 => value[0] as u32,
                        2 => u16::from_le_bytes([value[0], value[1]]) as u32,
                        4 => u32::from_le_bytes([value[0], value[1], value[2], value[3]]),
                        _ => return None,
                    };
                }
                3 => {
                    if len != 1 {
                        return None;
                    }
                    info.chip_id = value[0];
                }
                5 => {
                    if len != 4 {
                        return None;
                    }
                    info.rx_buf_size =
                        Some(u32::from_le_bytes([value[0], value[1], value[2], value[3]]));
                }
                6 => {
                    if len != 4 {
                        return None;
                    }
                    info.ext_capabilities =
                        u32::from_le_bytes([value[0], value[1], value[2], value[3]]);
                }
                8 => {
                    if len != 7 {
                        return None;
                    }
                    let mut mac = [0u8; 6];
                    mac.copy_from_slice(&value[..6]);
                    info.base_mac = Some(mac);
                }
                _ => {}
            }
        }
        Some(info)
    }
}

#[cfg(test)]
mod tests {
    use alloc::{boxed::Box, vec};

    use super::*;

    #[repr(align(16))]
    struct TestShm([u8; SHM_SIZE]);

    fn mock_transport() -> (Box<TestShm>, Box<TestShm>) {
        (
            Box::new(TestShm([0; SHM_SIZE])),
            Box::new(TestShm([0; SHM_SIZE])),
        )
    }

    #[test]
    fn record_length_rounds_frame_to_words() {
        assert_eq!(record_len(0), 4);
        assert_eq!(record_len(1), 8);
        assert_eq!(record_len(4), 8);
        assert_eq!(record_len(5), 12);
        assert_eq!(record_len(12), 16);
    }

    #[test]
    fn hci_frame_round_trips_through_ring() {
        let (shm, mut doorbell) = mock_transport();
        let mut transport =
            ShmTransport::new(shm.0.as_ptr() as usize, doorbell.0.as_mut_ptr() as usize);
        transport.write32(CTRL + MAGIC_OFF, SHM_MAGIC);
        transport.write32(CTRL + VERSION_OFF, SHM_VERSION);
        assert_eq!(transport.ready(), Ok(()));

        let mut frame = Vec::new();
        encode_hci_frame(0x01, &[0x03, 0x0c, 0x00], false, &mut frame);
        assert_eq!(transport.send_frame(&frame), Ok(true));
        assert_eq!(transport.tx_frames, 1);
        assert_eq!(
            transport.read32(TO_FW.ctrl + HEAD_OFF) as usize,
            record_len(frame.len())
        );
        // The doorbell was rung because the consumer had drained the ring.
        assert_eq!(
            unsafe {
                core::ptr::read_volatile((transport.doorbell + DOORBELL_TO_FW) as *const u32)
            },
            1
        );

        // Pretend the firmware wrote the same frame into the to-host ring.
        let len = frame.len() as u32;
        let mut copied = [0u8; 64];
        copied[..4].copy_from_slice(&len.to_le_bytes());
        copied[4..4 + frame.len()].copy_from_slice(&frame);
        for (i, &b) in copied[..record_len(frame.len())].iter().enumerate() {
            transport.write_byte(TO_HOST.data + i, b);
        }
        transport.write32(TO_HOST.ctrl + HEAD_OFF, record_len(frame.len()) as u32);
        let mut rx = [0u8; 64];
        let Some(n) = transport.recv_frame(&mut rx).unwrap() else {
            panic!("expected one frame");
        };
        assert_eq!(n, frame.len());
        assert_eq!(&rx[..n], &frame[..]);
        assert_eq!(
            transport.read32(TO_HOST.ctrl + TAIL_OFF) as usize,
            record_len(frame.len())
        );
    }

    #[test]
    fn ring_wraps_at_end_of_buffer() {
        let (shm, mut doorbell) = mock_transport();
        let mut transport =
            ShmTransport::new(shm.0.as_ptr() as usize, doorbell.0.as_mut_ptr() as usize);
        // Position head near the end of the to-firmware ring.
        let start = (TO_FW.size - 8) as u32;
        transport.write32(TO_FW.ctrl + HEAD_OFF, start);
        transport.write32(TO_FW.ctrl + TAIL_OFF, start);

        let mut frame = Vec::new();
        encode_hci_frame(
            0x04,
            &[0x0e, 0x04, 0x01, 0x03, 0x0c, 0x00],
            false,
            &mut frame,
        );
        assert!(frame.len() > 8);
        assert_eq!(transport.send_frame(&frame), Ok(true));
        let head = transport.read32(TO_FW.ctrl + HEAD_OFF);
        // Reconstruct the record across the wrap point.
        let mut record = vec![0u8; record_len(frame.len())];
        for (i, slot) in record.iter_mut().enumerate() {
            *slot = transport.read_byte(TO_FW.data + ((start as usize + i) & (TO_FW.size - 1)));
        }
        let len = u32::from_le_bytes([record[0], record[1], record[2], record[3]]) as usize;
        assert_eq!(len, frame.len());
        assert_eq!(&record[4..4 + len], &frame[..]);
        assert_eq!(head, start.wrapping_add(record_len(frame.len()) as u32));
    }

    #[test]
    fn invalid_frame_length_is_reported_and_ring_is_dropped() {
        let (shm, mut doorbell) = mock_transport();
        let mut transport =
            ShmTransport::new(shm.0.as_ptr() as usize, doorbell.0.as_mut_ptr() as usize);
        transport.write_byte(TO_HOST.data, 4);
        transport.write32(TO_HOST.ctrl + HEAD_OFF, 8);
        let mut buf = [0u8; 32];
        assert_eq!(transport.recv_frame(&mut buf), Err(ShmError::BadFrame(4)));
        // The tail jumps to head so the ring restarts cleanly.
        assert_eq!(transport.read32(TO_HOST.ctrl + TAIL_OFF), 8);
    }

    #[test]
    fn header_rejects_truncated_payload() {
        let mut frame = vec![0u8; FRAME_HEADER_LEN];
        frame[0] = IF_HCI;
        frame[2] = PACKET_TYPE_DATA;
        frame[4..6].copy_from_slice(&8u16.to_le_bytes());
        frame[6..8].copy_from_slice(&(FRAME_HEADER_LEN as u16).to_le_bytes());
        assert!(parse_header(&frame).is_none());
        frame.extend_from_slice(&[0u8; 8]);
        let header = parse_header(&frame).expect("frame should parse");
        assert_eq!(header.if_type, IF_HCI);
        assert_eq!(header.payload(&frame), Some(&[0u8; 8][..]));
    }

    #[test]
    fn checksum_matches_byte_sum_with_zeroed_field() {
        let mut frame = Vec::new();
        encode_hci_frame(0x01, &[0x03, 0x0c, 0x00], true, &mut frame);
        let stored = u16::from_le_bytes([frame[8], frame[9]]);
        assert_ne!(stored, 0);
        assert_eq!(stored, frame_checksum(&frame));
    }

    fn boot_payload() -> Vec<u8> {
        let mut tlvs = Vec::new();
        // capability: 32-bit in this test
        tlvs.extend_from_slice(&[0, 4, 0x80, 0x04, 0x00, 0x00]);
        // firmware data: 12 bytes
        tlvs.extend_from_slice(&[1, 12, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
        tlvs.extend_from_slice(&[3, 1, 0x20]);
        tlvs.extend_from_slice(&[5, 4, 0, 0x20, 0, 0]);
        tlvs.extend_from_slice(&[6, 4, 0x00, 0x40, 0x00, 0x00]);
        tlvs.extend_from_slice(&[8, 7, 1, 2, 3, 4, 5, 6, 2]);
        let mut payload = Vec::new();
        payload.extend_from_slice(&[1, 0]);
        payload.extend_from_slice(&((tlvs.len() + 1) as u16).to_le_bytes());
        payload.push(tlvs.len() as u8);
        payload.extend_from_slice(&[0, 0, 0]);
        payload.extend_from_slice(&tlvs);
        payload
    }

    #[test]
    fn boot_event_parses_tlvs() {
        let info = BootInfo::parse(&boot_payload()).expect("valid boot event");
        assert_eq!(info.chip_id, 0x20);
        assert_eq!(info.capabilities, 0x480);
        assert!(info.checksum_enabled());
        assert_eq!(info.ext_capabilities, 0x4000);
        assert_eq!(info.rx_buf_size, Some(0x2000));
        assert_eq!(info.base_mac, Some([1, 2, 3, 4, 5, 6]));
        assert!(info.mandatory_tags_present());
    }
}
