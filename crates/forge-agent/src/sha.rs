//! Portable SHA-256 for exact artifact provenance, without process spawning.
use std::io::{self, Read};

const INIT: [u32; 8] = [
    0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
];
const K: [u32; 64] = [
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
];

fn compress(state: &mut [u32; 8], block: &[u8; 64]) {
    let mut w = [0u32; 64];
    for (out, word) in w.iter_mut().zip(block.as_chunks::<4>().0) {
        *out = u32::from_be_bytes(*word);
    }
    for i in 16..64 {
        let p = w[i - 15];
        let q = w[i - 2];
        let s = p.rotate_right(7) ^ p.rotate_right(18) ^ (p >> 3);
        let t = q.rotate_right(17) ^ q.rotate_right(19) ^ (q >> 10);
        w[i] = w[i - 16]
            .wrapping_add(s)
            .wrapping_add(w[i - 7])
            .wrapping_add(t);
    }
    let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = *state;
    for i in 0..64 {
        let s = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
        let choose = (e & f) ^ (!e & g);
        let t = h
            .wrapping_add(s)
            .wrapping_add(choose)
            .wrapping_add(K[i])
            .wrapping_add(w[i]);
        let r = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
        let majority = (a & b) ^ (a & c) ^ (b & c);
        [a, b, c, d, e, f, g, h] = [
            t.wrapping_add(r).wrapping_add(majority),
            a,
            b,
            c,
            d.wrapping_add(t),
            e,
            f,
            g,
        ];
    }
    for (s, x) in state.iter_mut().zip([a, b, c, d, e, f, g, h]) {
        *s = s.wrapping_add(x);
    }
}

pub fn sha256(reader: impl Read) -> io::Result<String> {
    let mut reader = io::BufReader::new(reader);
    let mut state = INIT;
    let mut block = [0; 64];
    let mut len = 0u64;
    loop {
        let mut used = 0;
        while used < block.len() {
            let n = match reader.read(&mut block[used..]) {
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                result => result?,
            };
            if n == 0 {
                break;
            }
            used += n;
        }
        len = len
            .checked_add(used as u64)
            .filter(|v| *v <= u64::MAX / 8)
            .ok_or_else(|| io::Error::other("input exceeds SHA-256 length limit"))?;
        if used == 64 {
            compress(&mut state, &block);
        } else {
            block[used..].fill(0);
            block[used] = 0x80;
            if used >= 56 {
                compress(&mut state, &block);
                block.fill(0);
            }
            block[56..].copy_from_slice(&(len * 8).to_be_bytes());
            compress(&mut state, &block);
            use std::fmt::Write as _;
            let mut hex = String::with_capacity(64);
            for word in state {
                write!(&mut hex, "{word:08x}").expect("writing into String cannot fail");
            }
            return Ok(hex);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::sha256;
    #[test]
    fn sha256_known_vectors_and_multiblock_padding() {
        for (message, expected) in [
            (
                b"".as_slice(),
                "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
            ),
            (
                b"abc".as_slice(),
                "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
            ),
            (
                b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq".as_slice(),
                "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1",
            ),
        ] {
            assert_eq!(sha256(message).unwrap(), expected);
        }
        assert_eq!(
            sha256(&vec![b'a'; 1_000_000][..]).unwrap(),
            "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0"
        );
    }
}
