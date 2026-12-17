//! H4 framing and HCI command/event helpers for the kernel self-test.
//!
//! The full BLE peripheral runs in userspace over `/dev/hci0`; the kernel only
//! needs to frame H4 packets and parse the command-complete/status replies of
//! its boot self-test.

use alloc::vec::Vec;

pub const H4_COMMAND: u8 = 0x01;
pub const H4_ACL: u8 = 0x02;
pub const H4_SCO: u8 = 0x03;
pub const H4_EVENT: u8 = 0x04;

/// HCI command opcodes used by the kernel self-test.
pub const OPC_RESET: u16 = 0x0c03;
pub const OPC_READ_LOCAL_VERSION: u16 = 0x1001;
pub const OPC_READ_BD_ADDR: u16 = 0x1009;
pub const OPC_LE_READ_BUFFER_SIZE: u16 = 0x2002;

pub const EVT_COMMAND_COMPLETE: u8 = 0x0e;
pub const EVT_COMMAND_STATUS: u8 = 0x0f;

/// Returns `(h4_type, total_h4_packet_len)` when `buf` starts with a complete
/// H4 packet (the H4 type byte is included in the total length).
pub fn packet_len(buf: &[u8]) -> Option<(u8, usize)> {
    let h4 = *buf.first()?;
    let total = match h4 {
        H4_COMMAND => {
            if buf.len() < 4 {
                return None;
            }
            4 + buf[3] as usize
        }
        H4_ACL => {
            if buf.len() < 5 {
                return None;
            }
            5 + u16::from_le_bytes([buf[3], buf[4]]) as usize
        }
        H4_SCO => {
            if buf.len() < 4 {
                return None;
            }
            4 + buf[3] as usize
        }
        H4_EVENT => {
            if buf.len() < 3 {
                return None;
            }
            3 + buf[2] as usize
        }
        _ => return None,
    };
    (buf.len() >= total).then_some((h4, total))
}

/// One HCI command packet without the H4 byte.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct HciPacket {
    pub h4_type: u8,
    pub data: Vec<u8>,
}

/// Builds an HCI command packet (payload excludes the H4 byte).
pub fn command(opcode: u16, params: &[u8]) -> HciPacket {
    let mut data = Vec::with_capacity(3 + params.len());
    data.extend_from_slice(&opcode.to_le_bytes());
    data.push(params.len() as u8);
    data.extend_from_slice(params);
    HciPacket {
        h4_type: H4_COMMAND,
        data,
    }
}

/// Decoded HCI event.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum HciEvent<'a> {
    CommandComplete {
        num_cmd_packets: u8,
        opcode: u16,
        status: u8,
        return_params: &'a [u8],
    },
    CommandStatus {
        status: u8,
        num_cmd_packets: u8,
        opcode: u16,
    },
    Other {
        code: u8,
        params: &'a [u8],
    },
}

/// Parses one HCI event payload (starting at the event code, without H4).
pub fn parse_event(payload: &[u8]) -> Option<HciEvent<'_>> {
    if payload.len() < 2 {
        return None;
    }
    let code = payload[0];
    let plen = payload[1] as usize;
    if payload.len() < 2 + plen {
        return None;
    }
    let params = &payload[2..2 + plen];
    match code {
        EVT_COMMAND_COMPLETE => {
            if params.len() < 4 {
                return None;
            }
            Some(HciEvent::CommandComplete {
                num_cmd_packets: params[0],
                opcode: u16::from_le_bytes([params[1], params[2]]),
                status: params[3],
                return_params: &params[4..],
            })
        }
        EVT_COMMAND_STATUS => {
            if params.len() < 4 {
                return None;
            }
            Some(HciEvent::CommandStatus {
                status: params[0],
                num_cmd_packets: params[1],
                opcode: u16::from_le_bytes([params[2], params[3]]),
            })
        }
        _ => Some(HciEvent::Other { code, params }),
    }
}

#[cfg(test)]
mod tests {
    use alloc::vec;

    use super::*;

    #[test]
    fn h4_packet_lengths_include_type_byte_and_headers() {
        let cmd = [0x01, 0x03, 0x0c, 0x02, 0xaa, 0xbb];
        assert_eq!(packet_len(&cmd), Some((H4_COMMAND, 6)));
        let acl = [0x02, 0x01, 0x00, 0x03, 0x00, 0xaa, 0xbb, 0xcc];
        assert_eq!(packet_len(&acl), Some((H4_ACL, 8)));
        let evt = [0x04, 0x0e, 0x04, 0x01, 0x03, 0x0c, 0x00];
        assert_eq!(packet_len(&evt), Some((H4_EVENT, 7)));
        assert!(packet_len(&[0x01, 0x03, 0x0c, 0x02, 0xaa]).is_none());
        assert!(packet_len(&[0x09, 0, 0, 0]).is_none());
    }

    #[test]
    fn command_encodes_opcode_length_and_params() {
        let pkt = command(OPC_RESET, &[]);
        assert_eq!(pkt.h4_type, H4_COMMAND);
        assert_eq!(pkt.data, vec![0x03, 0x0c, 0x00]);
        let pkt = command(OPC_LE_READ_BUFFER_SIZE, &[]);
        assert_eq!(pkt.data, vec![0x02, 0x20, 0x00]);
    }

    #[test]
    fn command_complete_parses_status_and_return_params() {
        let event = [
            0x0e, 0x0a, 0x01, 0x09, 0x10, 0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66,
        ];
        let parsed = parse_event(&event).expect("command complete");
        match parsed {
            HciEvent::CommandComplete {
                num_cmd_packets,
                opcode,
                status,
                return_params,
            } => {
                assert_eq!(num_cmd_packets, 1);
                assert_eq!(opcode, OPC_READ_BD_ADDR);
                assert_eq!(status, 0);
                assert_eq!(return_params, &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);
            }
            other => panic!("unexpected event {other:?}"),
        }
    }

    #[test]
    fn command_status_and_other_events_parse() {
        let status = [0x0f, 0x04, 0x00, 0x01, 0x03, 0x0c];
        match parse_event(&status).unwrap() {
            HciEvent::CommandStatus {
                status,
                num_cmd_packets,
                opcode,
            } => {
                assert_eq!(status, 0);
                assert_eq!(num_cmd_packets, 1);
                assert_eq!(opcode, OPC_RESET);
            }
            other => panic!("unexpected event {other:?}"),
        }
        let other = [0x05, 0x04, 0x00, 0x40, 0x00, 0x13];
        match parse_event(&other).unwrap() {
            HciEvent::Other { code, params } => {
                assert_eq!(code, 0x05);
                assert_eq!(params, &[0x00, 0x40, 0x00, 0x13]);
            }
            unexpected => panic!("unexpected event {unexpected:?}"),
        }
    }

    #[test]
    fn truncated_event_is_rejected() {
        assert!(parse_event(&[0x0e, 0x04, 0x01]).is_none());
    }
}
