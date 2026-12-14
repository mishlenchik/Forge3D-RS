//! Direct AV1/ISO BMFF and WebM. No device, shell, subprocess or temporary image files.
//! Single constant-rate progressive video track, 8-bit 4:2:0, no B-frame reordering.
use forge_core::{ForgeError, Result};
use rav1e::prelude::*;
use std::{fs, path::Path};
type Bytes = Vec<u8>;
struct Clip {
    w: u32,
    h: u32,
    fps: u32,
    config: Bytes,
    samples: Vec<Bytes>,
    keys: Vec<u32>,
}
fn invalid(s: impl ToString) -> ForgeError {
    ForgeError(s.to_string())
}
/// RGB24, top down, sRGB. Chroma is averaged on 2x2 blocks before quantization.
/// BT.601 limited-range matrix. The rate and both container timestamps are rational.
pub fn export_video(
    frames: &[Vec<u8>],
    width: u32,
    height: u32,
    fps: u32,
    mp4: &Path,
    webm: &Path,
) -> Result<()> {
    if !(1..=240).contains(&fps)
        || ![width, height]
            .iter()
            .all(|v| (16..=4096).contains(v) && v % 2 == 0)
        || !(1..=21600).contains(&frames.len())
        || frames
            .iter()
            .any(|f| f.len() != (width * height * 3) as usize)
        || mp4 == webm
    {
        return Err(invalid(
            "invalid dimensions, fps, frame count, RGB length or output paths",
        ));
    }
    let (w, h) = (width as usize, height as usize);
    let settings = EncoderConfig {
        width: w,
        height: h,
        time_base: Rational {
            num: 1,
            den: fps as u64,
        },
        low_latency: true,
        quantizer: 80,
        max_key_frame_interval: fps.max(12) as u64,
        ..EncoderConfig::with_speed_preset(10)
    };
    let mut ctx: Context<u8> = Config::new()
        .with_encoder_config(settings)
        .new_context()
        .map_err(invalid)?;
    let mut clip = Clip {
        w: width,
        h: height,
        fps,
        config: ctx.container_sequence_header(),
        samples: vec![],
        keys: vec![],
    };
    let mut count = 0usize;
    for n in 0..=frames.len() {
        if n == frames.len() {
            ctx.flush()
        } else {
            let f = &frames[n];
            let mut frame = ctx.new_frame();
            for (plane, dst) in frame.planes.iter_mut().enumerate() {
                let scale = if plane == 0 { 1 } else { 2 };
                let stride = dst.cfg.stride;
                let data = dst.data_origin_mut();
                for y in 0..h / scale {
                    for x in 0..w / scale {
                        let mut value = 0;
                        for dy in 0..scale {
                            for dx in 0..scale {
                                let index = 3 * ((y * scale + dy) * w + x * scale + dx);
                                let (r, g, b) =
                                    (f[index] as i32, f[index + 1] as i32, f[index + 2] as i32);
                                value += match plane {
                                    0 => 66 * r + 129 * g + 25 * b,
                                    1 => -38 * r - 74 * g + 112 * b,
                                    _ => 112 * r - 94 * g - 18 * b,
                                };
                            }
                        }
                        data[y * stride + x] = (((value / (scale * scale) as i32 + 128) >> 8)
                            + if plane == 0 { 16 } else { 128 })
                        .clamp(0, 255) as u8;
                    }
                }
            }
            ctx.send_frame(frame).map_err(invalid)?;
        }
        loop {
            match ctx.receive_packet() {
                Ok(p) => {
                    if p.input_frameno != clip.samples.len() as u64 {
                        return Err(invalid("AV1 packet order"));
                    }
                    if p.frame_type == FrameType::KEY {
                        clip.keys.push(clip.samples.len() as u32 + 1)
                    }
                    // Remove temporal delimiter OBU: boundaries are conveyed by the sample tables.
                    let bytes = p.data.strip_prefix(&[0x12, 0]).unwrap_or(&p.data);
                    count += bytes.len();
                    if count > 1 << 29 {
                        return Err(invalid("preview exceeds 512 MiB"));
                    }
                    clip.samples.push(bytes.to_vec());
                }
                Err(EncoderStatus::Encoded) => continue,
                Err(EncoderStatus::NeedMoreData | EncoderStatus::LimitReached) => break,
                Err(e) => return Err(invalid(e)),
            }
        }
    }
    if clip.samples.len() != frames.len() || clip.keys.first() != Some(&1) {
        return Err(invalid("truncated AV1 output"));
    }
    fs::write(mp4, clip.mp4())?;
    fs::write(webm, clip.webm())?;
    Ok(())
}
fn words(v: &[u32]) -> Bytes {
    v.iter().flat_map(|x| x.to_be_bytes()).collect()
}
fn atom(kind: &[u8; 4], data: Bytes) -> Bytes {
    [words(&[8 + data.len() as u32]), kind.to_vec(), data].concat()
}
fn eb(id: u32, data: Bytes) -> Bytes {
    let mut b = id
        .to_be_bytes()
        .into_iter()
        .skip_while(|&x| x == 0)
        .collect::<Vec<_>>();
    let n = (1..=8)
        .find(|n| data.len() as u64 + 1 < (1u64 << (7 * n)))
        .unwrap();
    b.extend_from_slice(&((data.len() as u64) | (1u64 << (7 * n))).to_be_bytes()[8 - n..]);
    b.extend(data);
    b
}
fn number(id: u32, val: u64) -> Bytes {
    eb(
        id,
        val.to_be_bytes()[((val.leading_zeros() / 8).min(7)) as usize..].to_vec(),
    )
}
impl Clip {
    fn mp4(&self) -> Bytes {
        let n = self.samples.len() as u32;
        let d = self.fps;
        let header = atom(b"ftyp", b"isom\0\0\x02\0isomiso6av01mp41".to_vec());
        let matrix = [65536, 0, 0, 0, 65536, 0, 0, 0, 0x40000000];
        let mvhd = atom(
            b"mvhd",
            [
                words(&[0, 0, 0, d, n, 65536, 0x1000000, 0, 0]),
                words(&matrix),
                words(&[0, 0, 0, 0, 0, 0, 2]),
            ]
            .concat(),
        );
        let tkhd = atom(
            b"tkhd",
            [
                words(&[7, 0, 0, 1, 0, n, 0, 0, 0, 0]),
                words(&matrix),
                words(&[self.w << 16, self.h << 16]),
            ]
            .concat(),
        );
        let mdhd = atom(b"mdhd", words(&[0, 0, 0, d, n, 0x55c40000]));
        let hdlr = atom(
            b"hdlr",
            [
                words(&[0, 0]),
                b"vide".to_vec(),
                words(&[0, 0, 0]),
                b"Forge3D\0".to_vec(),
            ]
            .concat(),
        );
        let vmhd = atom(b"vmhd", words(&[1, 0, 0]));
        let dinf = atom(
            b"dinf",
            atom(
                b"dref",
                [words(&[0, 1]), atom(b"url ", words(&[1]))].concat(),
            ),
        );
        let sample_entry = atom(
            b"av01",
            [
                words(&[
                    0,
                    1,
                    0,
                    0,
                    0,
                    0,
                    self.w << 16 | self.h,
                    72 << 16,
                    72 << 16,
                    0,
                ]),
                vec![0, 1],
                vec![0; 32],
                vec![0, 24, 255, 255],
                atom(b"av1C", self.config.clone()),
            ]
            .concat(),
        );
        let stsd = atom(b"stsd", [words(&[0, 1]), sample_entry].concat());
        let stts = atom(b"stts", words(&[0, 1, n, 1]));
        let stsc = atom(b"stsc", words(&[0, 1, 1, n, 1]));
        let stco = atom(b"stco", words(&[0, 1, header.len() as u32 + 8]));
        let stsz = atom(
            b"stsz",
            [
                words(&[0, 0, n]),
                words(
                    &self
                        .samples
                        .iter()
                        .map(|s| s.len() as u32)
                        .collect::<Vec<_>>(),
                ),
            ]
            .concat(),
        );
        let stss = atom(
            b"stss",
            [words(&[0, self.keys.len() as u32]), words(&self.keys)].concat(),
        );
        let stbl = atom(b"stbl", [stsd, stts, stsc, stco, stsz, stss].concat());
        let minf = atom(b"minf", [vmhd, dinf, stbl].concat());
        let mdia = atom(b"mdia", [mdhd, hdlr, minf].concat());
        let trak = atom(b"trak", [tkhd, mdia].concat());
        [
            header,
            atom(b"mdat", self.samples.concat()),
            atom(b"moov", [mvhd, trak].concat()),
        ]
        .concat()
    }
    fn webm(&self) -> Bytes {
        let head = eb(
            0x1a45dfa3,
            [
                number(0x4286, 1),
                number(0x42f7, 1),
                number(0x42f2, 4),
                number(0x42f3, 8),
                eb(0x4282, b"webm".to_vec()),
                number(0x4287, 4),
                number(0x4285, 2),
            ]
            .concat(),
        );
        let fps = self.fps as u64;
        let info = eb(
            0x1549a966,
            [
                number(0x2ad7b1, 1000000),
                eb(0x4d80, b"Forge3D".to_vec()),
                eb(0x5741, b"Forge3D".to_vec()),
                eb(
                    0x4489,
                    (self.samples.len() as f64 * 1000. / fps as f64)
                        .to_be_bytes()
                        .to_vec(),
                ),
            ]
            .concat(),
        );
        let video = eb(
            0xe0,
            [number(0xb0, self.w as u64), number(0xba, self.h as u64)].concat(),
        );
        let tracks = eb(
            0x1654ae6b,
            eb(
                0xae,
                [
                    number(0xd7, 1),
                    number(0x73c5, 1),
                    number(0x83, 1),
                    number(0x23e383, 1000000000 / fps),
                    eb(0x86, b"V_AV1".to_vec()),
                    eb(0x63a2, self.config.clone()),
                    video,
                ]
                .concat(),
            ),
        );
        let mut seg = [info, tracks].concat();
        let mut cluster = vec![];
        let mut start = 0;
        for (i, s) in self.samples.iter().enumerate() {
            let t = (i as u64 * 1000 + fps / 2) / fps;
            let key = self.keys.binary_search(&(i as u32 + 1)).is_ok();
            if key || t - start > 30000 {
                if !cluster.is_empty() {
                    seg.extend(eb(0x1f43b675, cluster));
                }
                start = t;
                cluster = number(0xe7, start);
            }
            let dt = ((t - start) as u16).to_be_bytes();
            cluster.extend(eb(
                0xa3,
                [
                    vec![0x81, dt[0], dt[1], if key { 128 } else { 0 }],
                    s.clone(),
                ]
                .concat(),
            ));
        }
        seg.extend(eb(0x1f43b675, cluster));
        [head, eb(0x18538067, seg)].concat()
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn packets_are_muxed_into_both_containers() -> Result<()> {
        let a = std::env::temp_dir().join(format!("forge-motion-{}.mp4", std::process::id()));
        let b = a.with_extension("webm");
        let frames = (0..4)
            .map(|i| vec![i * 40; 32 * 32 * 3])
            .collect::<Vec<_>>();
        assert!(export_video(&frames, 32, 31, 24, &a, &b).is_err());
        export_video(&frames, 32, 32, 24, &a, &b)?;
        assert!(fs::read(&a)?.windows(4).any(|v| v == b"av1C"));
        assert!(fs::read(&b)?.windows(5).any(|v| v == b"V_AV1"));
        fs::remove_file(a)?;
        fs::remove_file(b)?;
        Ok(())
    }
}
