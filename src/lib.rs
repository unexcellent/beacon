//! Reusable beacon firmware: device drivers and the mission application.
//!
//! The device modules ([`camera`], [`audio`]) are project-agnostic — generic
//! sensor/DAC traits, chip drivers over `embedded-hal`, and ESP32-P4 transports.
//! On top of them sit the mission pieces: the payload [`link`] (CSP over KISS),
//! the crate-wide [`error`] type, firmware [`update`], SSTV [`transmit_sstv`],
//! the JPEG [`downlink_image`] and the [`idle`] command loop. Board bring-up and `main` live in the
//! per-carrier firmware crates (`beacon-on-moveiiia`, `beacon-on-tab5`).

pub mod audio;
pub mod camera;
pub mod downlink_image;
pub mod error;
pub mod idle;
pub mod link;
pub mod transmit_sstv;
#[cfg(target_os = "espidf")]
pub mod update;

#[cfg(test)]
mod test_support;
