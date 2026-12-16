//! Outbound messages and their destinations on the network map.

use std::borrow::Cow;

use crate::error::Error;

/// A destination on the CSP network: which node, and which port on it.
#[derive(Clone, Copy)]
pub struct Dest {
    pub node: u16,
    pub port: u8,
}

/// Where each class of outbound [`Message`] is routed. Supplied by the firmware
/// at link bring-up so a different mission can re-target the payload without
/// editing this crate.
#[derive(Clone, Copy)]
pub struct Routes {
    /// `Available` / `Busy` status.
    pub payload: Dest,
    /// `Booted` firmware-identity announcement.
    pub obc: Dest,
    /// `Error` reports.
    pub uhf_ground: Dest,
    /// Image downlink transfers.
    pub image_ground: Dest,
}

impl Routes {
    /// The MOVE-IIIa network map.
    pub const MOVE_IIIA: Routes = Routes {
        payload: Dest { node: 14, port: 1 },
        obc: Dest { node: 1, port: 1 },
        uhf_ground: Dest { node: 2, port: 1 },
        image_ground: Dest { node: 2, port: 12 },
    };
}

// image downlink wire protocol: first payload byte selects the message, the
// rest is little-endian message data.
const IMAGE_MSG_BEGIN: u8 = 0x00;
const IMAGE_MSG_DATA: u8 = 0x01;
const IMAGE_MSG_END: u8 = 0x02;

/// Messages that can be transmitted via the payload link
pub enum Message {
    /// Message for payload board announcing idle state.
    Available,
    /// Boot announcement carrying the firmware identity (version, ELF SHA256,
    /// and running OTA partition) for ground validation.
    Booted(String),
    /// Message for payload board announcing exit of idle state.
    Busy,
    /// Error report for ground station.
    Error(Error),
    /// Start of an image downlink: a JPEG of `size` bytes and `width`x`height`
    /// pixels follows as [`ImageData`](Self::ImageData) chunks.
    ImageBegin { size: u32, width: u16, height: u16 },
    /// One block of JPEG bytes starting at `offset`.
    ImageData { offset: u32, data: Vec<u8> },
    /// All chunks of the image downlink have been sent.
    ImageEnd,
}

impl Message {
    /// Resolve this message's destination against the firmware's network map.
    pub fn dest(&self, routes: &Routes) -> Dest {
        match self {
            Self::Available | Self::Busy => routes.payload,
            Self::Booted(_) => routes.obc,
            Self::Error(_) => routes.uhf_ground,
            Self::ImageBegin { .. } | Self::ImageData { .. } | Self::ImageEnd => {
                routes.image_ground
            }
        }
    }

    /// Return the raw packet payload bytes.
    pub fn payload(&self) -> Cow<'_, [u8]> {
        match self {
            Self::Available => Cow::Borrowed(b"AVAILABLE".as_slice()),
            Self::Busy => Cow::Borrowed(b"BUSY".as_slice()),
            Self::Booted(fw) => Cow::Owned(format!("STATUS: BOOTED {fw}").into_bytes()),
            Self::Error(e) => Cow::Owned(e.to_string().into_bytes()),
            Self::ImageBegin {
                size,
                width,
                height,
            } => {
                let mut bytes = vec![IMAGE_MSG_BEGIN];
                bytes.extend_from_slice(&size.to_le_bytes());
                bytes.extend_from_slice(&width.to_le_bytes());
                bytes.extend_from_slice(&height.to_le_bytes());
                Cow::Owned(bytes)
            }
            Self::ImageData { offset, data } => {
                let mut bytes = Vec::with_capacity(5 + data.len());
                bytes.push(IMAGE_MSG_DATA);
                bytes.extend_from_slice(&offset.to_le_bytes());
                bytes.extend_from_slice(data);
                Cow::Owned(bytes)
            }
            Self::ImageEnd => Cow::Borrowed(&[IMAGE_MSG_END]),
        }
    }
}
