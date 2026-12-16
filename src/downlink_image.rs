//! Image downlink: capture a frame, JPEG-encode it small enough to fit a size
//! budget and send it in chunks over the payload link to the ground station.

use std::time::Duration;

use jpeg_encoder::{Encoder, ImageBuffer, JpegColorType, rgb_to_ycbcr};

use crate::camera::{Camera, Image, capture_image};
use crate::error::{Error, Result};
use crate::link::{CommandLink, Message};

/// Resolution the frame is captured at, i.e. the largest image ever downlinked.
const CAPTURE_RESOLUTION: (usize, usize) = (1920, 1080);

/// Integer downscale factors tried in order until the JPEG fits the budget:
/// 1920x1080, 960x540, 640x360, 480x270 and 320x180.
const DOWNSCALE_FACTORS: [usize; 5] = [1, 2, 3, 4, 6];

const JPEG_QUALITY: u8 = 80;

/// JPEG bytes per [`Message::ImageData`]. With the 5-byte chunk header this
/// must fit a libcsp packet buffer (`LIBCSP_BUFFER_SIZE`, 600 on MOVE-IIIa).
const CHUNK_SIZE: usize = 512;

/// Capture a frame from `camera` and downlink it as a JPEG of at most
/// `max_bytes`, downscaling until it fits.
///
/// Sends [`Message::ImageBegin`], the JPEG as [`Message::ImageData`] chunks and
/// [`Message::ImageEnd`]. Nothing is sent if the camera is missing or even the
/// smallest resolution exceeds the budget.
pub fn downlink_image<C: Camera + ?Sized>(
    camera: Option<&mut C>,
    link: &impl CommandLink,
    max_bytes: usize,
) -> Result<()> {
    let image = capture_image(camera, CAPTURE_RESOLUTION).ok_or(Error::ImageCameraMissing)?;
    let (jpeg, width, height) = encode_within(&image, max_bytes)?;
    send_jpeg(link, &jpeg, width, height);
    Ok(())
}

/// Encode `image` at the largest [`DOWNSCALE_FACTORS`] step whose JPEG fits
/// `max_bytes`. Returns the JPEG and its dimensions.
fn encode_within(image: &Image, max_bytes: usize) -> Result<(Vec<u8>, u16, u16)> {
    let mut smallest = 0;
    for factor in DOWNSCALE_FACTORS {
        let scaled = Downscaled { image, factor };
        let (width, height) = (scaled.width(), scaled.height());
        let jpeg = encode_jpeg(scaled)?;
        log::info!(
            "Image: {width}x{height} JPEG is {} bytes (budget {max_bytes})",
            jpeg.len()
        );
        if jpeg.len() <= max_bytes {
            return Ok((jpeg, width, height));
        }
        smallest = jpeg.len();
    }
    Err(Error::ImageTooLarge(smallest as u32, max_bytes as u32))
}

fn encode_jpeg(image: impl ImageBuffer) -> Result<Vec<u8>> {
    let mut jpeg = Vec::new();
    Encoder::new(&mut jpeg, JPEG_QUALITY)
        .encode_image(image)
        .map_err(|_| Error::ImageEncode)?;
    Ok(jpeg)
}

fn send_jpeg(link: &impl CommandLink, jpeg: &[u8], width: u16, height: u16) {
    log::info!(
        "Image: downlinking {width}x{height} JPEG ({} bytes)...",
        jpeg.len()
    );
    link.send(Message::ImageBegin {
        size: jpeg.len() as u32,
        width,
        height,
    });
    for (i, chunk) in jpeg.chunks(CHUNK_SIZE).enumerate() {
        link.send(Message::ImageData {
            offset: (i * CHUNK_SIZE) as u32,
            data: chunk.to_vec(),
        });
    }
    link.send(Message::ImageEnd);
    log::info!("Image: downlink complete");
}

/// `image` box-filtered down by an integer `factor`, fed to the JPEG encoder
/// row by row so no scaled copy is ever held in memory. Edge pixels that do not
/// fill a whole box are dropped.
struct Downscaled<'a> {
    image: &'a Image,
    factor: usize,
}

impl ImageBuffer for Downscaled<'_> {
    fn get_jpeg_color_type(&self) -> JpegColorType {
        JpegColorType::Ycbcr
    }

    fn width(&self) -> u16 {
        (self.image.width() / self.factor) as u16
    }

    fn height(&self) -> u16 {
        (self.image.height() / self.factor) as u16
    }

    fn fill_buffers(&self, y: u16, buffers: &mut [Vec<u8>; 4]) {
        // Yield periodically so encoding a multi-megapixel frame does not
        // starve the scheduler / trip the task watchdog.
        if y.is_multiple_of(40) {
            std::thread::sleep(Duration::from_millis(1));
        }
        let pixels = self.image.pixels();
        let stride = self.image.width();
        let area = (self.factor * self.factor) as u32;
        let top = y as usize * self.factor;
        for x in 0..self.width() as usize {
            let left = x * self.factor;
            let (mut r, mut g, mut b) = (0u32, 0u32, 0u32);
            for row in top..top + self.factor {
                for pixel in &pixels[row * stride + left..row * stride + left + self.factor] {
                    r += pixel.red() as u32;
                    g += pixel.green() as u32;
                    b += pixel.blue() as u32;
                }
            }
            let (luma, cb, cr) = rgb_to_ycbcr((r / area) as u8, (g / area) as u8, (b / area) as u8);
            buffers[0].push(luma);
            buffers[1].push(cb);
            buffers[2].push(cr);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::downlink_image;
    use crate::camera::Camera;
    use crate::error::Error;
    use crate::link::Message;
    use crate::test_support::{FakeCamera, FakeLink};

    /// Downlink from a fresh [`FakeCamera`] with the given budget.
    fn run(max_bytes: usize) -> (crate::error::Result<()>, FakeLink) {
        let (mut camera, _) = FakeCamera::boxed();
        let link = FakeLink::new(Vec::new());
        let result = downlink_image(Some(&mut *camera), &link, max_bytes);
        (result, link)
    }

    /// The `(size, width, height)` announced by the downlink's BEGIN message.
    fn announced(link: &FakeLink) -> (u32, u16, u16) {
        match link.sent().first() {
            Some(&Message::ImageBegin {
                size,
                width,
                height,
            }) => (size, width, height),
            _ => panic!("downlink must start with IMAGE_BEGIN"),
        }
    }

    #[test]
    fn sends_full_resolution_jpeg_in_contiguous_chunks() {
        let (result, link) = run(usize::MAX);
        result.expect("downlink");

        let (size, width, height) = announced(&link);
        assert_eq!((width, height), (1920, 1080));

        let sent = link.sent();
        assert!(matches!(sent.last(), Some(Message::ImageEnd)));
        let mut jpeg = Vec::new();
        for message in &sent[1..sent.len() - 1] {
            let Message::ImageData { offset, data } = message else {
                panic!("only IMAGE_DATA between BEGIN and END");
            };
            assert_eq!(*offset as usize, jpeg.len(), "chunks must be contiguous");
            jpeg.extend_from_slice(data);
        }
        assert_eq!(jpeg.len(), size as usize);
        assert_eq!(jpeg[..2], [0xFF, 0xD8], "JPEG start-of-image marker");
        assert_eq!(
            jpeg[jpeg.len() - 2..],
            [0xFF, 0xD9],
            "JPEG end-of-image marker"
        );
    }

    #[test]
    fn downscales_until_the_jpeg_fits_the_budget() {
        let (_, full) = run(usize::MAX);
        let (full_size, ..) = announced(&full);

        let (result, link) = run(full_size as usize - 1);
        result.expect("downlink");

        let (size, width, height) = announced(&link);
        assert!(size < full_size);
        assert!(width < 1920 && height < 1080);
    }

    #[test]
    fn unreachable_budget_fails_without_sending() {
        let (result, link) = run(1);

        assert!(matches!(result, Err(Error::ImageTooLarge(_, 1))));
        assert!(link.sent_kinds().is_empty());
    }

    #[test]
    fn missing_camera_fails_without_sending() {
        let link = FakeLink::new(Vec::new());

        let result = downlink_image(None::<&mut dyn Camera>, &link, usize::MAX);

        assert!(matches!(result, Err(Error::ImageCameraMissing)));
        assert!(link.sent_kinds().is_empty());
    }
}
