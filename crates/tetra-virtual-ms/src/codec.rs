//! Safe wrapper around libtetra-codec (ETSI EN 300 395-2 ACELP).

use std::ptr::NonNull;

use crate::Speech;

/// PCM samples (8 kHz mono) per TCH/S block: 60 ms.
pub const PCM_BLOCK: usize = 480;
const PCM_FRAME: usize = 240;
const CODED_BITS: usize = 137;

#[repr(C)]
struct Raw {
    _private: [u8; 0],
}

#[link(name = "tetra-codec")]
unsafe extern "C" {
    fn tetra_encoder_create() -> *mut Raw;
    fn tetra_decoder_create() -> *mut Raw;
    fn tetra_codec_destroy(st: *mut Raw);
    fn tetra_encode(st: *mut Raw, pcm: *const i16, coded: *mut u8);
    fn tetra_decode(st: *mut Raw, coded: *const u8, pcm: *mut i16, bfi: i32);
}

pub struct Codec {
    enc: NonNull<Raw>,
    dec: NonNull<Raw>,
}

impl Codec {
    pub fn new() -> Option<Self> {
        // SAFETY: plain constructors; null is handled. A leak on partial failure is harmless.
        unsafe {
            Some(Self {
                enc: NonNull::new(tetra_encoder_create())?,
                dec: NonNull::new(tetra_decoder_create())?,
            })
        }
    }

    pub fn encode(&mut self, pcm: &[i16; PCM_BLOCK]) -> Speech {
        let mut out = [0u8; 274];
        for (pcm, bits) in pcm.chunks_exact(PCM_FRAME).zip(out.chunks_exact_mut(CODED_BITS)) {
            let mut coded = [0u8; CODED_BITS.div_ceil(8)];
            // SAFETY: valid state; the library reads 240 samples and writes 137 packed bits.
            unsafe { tetra_encode(self.enc.as_ptr(), pcm.as_ptr(), coded.as_mut_ptr()) };
            bits.iter_mut().enumerate().for_each(|(i, b)| *b = coded[i / 8] >> (7 - i % 8) & 1);
        }
        out
    }

    pub fn decode(&mut self, speech: &Speech) -> [i16; PCM_BLOCK] {
        let mut out = [0i16; PCM_BLOCK];
        for (bits, pcm) in speech.chunks_exact(CODED_BITS).zip(out.chunks_exact_mut(PCM_FRAME)) {
            let mut coded = [0u8; CODED_BITS.div_ceil(8)];
            bits.iter().enumerate().for_each(|(i, b)| coded[i / 8] |= (b & 1) << (7 - i % 8));
            // SAFETY: valid state; the library reads 137 packed bits and writes 240 samples.
            unsafe { tetra_decode(self.dec.as_ptr(), coded.as_ptr(), pcm.as_mut_ptr(), 0) };
        }
        out
    }
}

impl Drop for Codec {
    fn drop(&mut self) {
        // SAFETY: both pointers came from the matching constructors and are dropped once.
        unsafe {
            tetra_codec_destroy(self.enc.as_ptr());
            tetra_codec_destroy(self.dec.as_ptr());
        }
    }
}
