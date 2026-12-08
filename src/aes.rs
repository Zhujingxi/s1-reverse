//! Pure-Rust AES-128 / AES-256 implementation (FIPS-197) for decrypting Bambu Lab S1
//! factory calibration BLOBs (`ModifiableSet.db`) without external C/C++ crypto libraries.
//!
//! Verified from `sss_sdk_speckle.dll` (`sss::encrypt::CipherImp`) and `encipher_incipher.dll` (`MyCipher`):
//! - `ModifiableSet.db` `device_config.config_value` BLOBs use **AES-256-CBC** (PKCS#7 padding)
//!   with key `b"T0aB9TwhTZA1Zbn07X2XcItYK3tJjbkK"` and IV `b"wUCFlJlagSCH+Zs5"`.
//! - `MyCipher` auxiliary config files use **AES-128-ECB** with key `b"bfb7f87c104sa7et"`
//!   and a 16-byte space-padded trailing block.

use anyhow::{bail, ensure, Result};

/// Factory AES-256-CBC key used for `ModifiableSet.db` `device_config` BLOBs.
pub const S1_CALIB_AES256_KEY: [u8; 32] = *b"T0aB9TwhTZA1Zbn07X2XcItYK3tJjbkK";
/// Factory AES-256-CBC IV used for `ModifiableSet.db` `device_config` BLOBs.
pub const S1_CALIB_AES256_IV: [u8; 16] = *b"wUCFlJlagSCH+Zs5";
/// AES-128-ECB key used by `encipher_incipher.dll` (`MyCipher`).
pub const S1_MYCIPHER_AES128_KEY: [u8; 16] = *b"bfb7f87c104sa7et";

#[rustfmt::skip]
const SBOX: [u8; 256] = [
    0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
    0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
    0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
    0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
    0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
    0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
    0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
    0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
    0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
    0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
    0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
    0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
    0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
    0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
    0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
    0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16,
];

#[rustfmt::skip]
const INV_SBOX: [u8; 256] = [
    0x52,0x09,0x6a,0xd5,0x30,0x36,0xa5,0x38,0xbf,0x40,0xa3,0x9e,0x81,0xf3,0xd7,0xfb,
    0x7c,0xe3,0x39,0x82,0x9b,0x2f,0xff,0x87,0x34,0x8e,0x43,0x44,0xc4,0xde,0xe9,0xcb,
    0x54,0x7b,0x94,0x32,0xa6,0xc2,0x23,0x3d,0xee,0x4c,0x95,0x0b,0x42,0xfa,0xc3,0x4e,
    0x08,0x2e,0xa1,0x66,0x28,0xd9,0x24,0xb2,0x76,0x5b,0xa2,0x49,0x6d,0x8b,0xd1,0x25,
    0x72,0xf8,0xf6,0x64,0x86,0x68,0x98,0x16,0xd4,0xa4,0x5c,0xcc,0x5d,0x65,0xb6,0x92,
    0x6c,0x70,0x48,0x50,0xfd,0xed,0xb9,0xda,0x5e,0x15,0x46,0x57,0xa7,0x8d,0x9d,0x84,
    0x90,0xd8,0xab,0x00,0x8c,0xbc,0xd3,0x0a,0xf7,0xe4,0x58,0x05,0xb8,0xb3,0x45,0x06,
    0xd0,0x2c,0x1e,0x8f,0xca,0x3f,0x0f,0x02,0xc1,0xaf,0xbd,0x03,0x01,0x13,0x8a,0x6b,
    0x3a,0x91,0x11,0x41,0x4f,0x67,0xdc,0xea,0x97,0xf2,0xcf,0xce,0xf0,0xb4,0xe6,0x73,
    0x96,0xac,0x74,0x22,0xe7,0xad,0x35,0x85,0xe2,0xf9,0x37,0xe8,0x1c,0x75,0xdf,0x6e,
    0x47,0xf1,0x1a,0x71,0x1d,0x29,0xc5,0x89,0x6f,0xb7,0x62,0x0e,0xaa,0x18,0xbe,0x1b,
    0xfc,0x56,0x3e,0x4b,0xc6,0xd2,0x79,0x20,0x9a,0xdb,0xc0,0xfe,0x78,0xcd,0x5a,0xf4,
    0x1f,0xdd,0xa8,0x33,0x88,0x07,0xc7,0x31,0xb1,0x12,0x10,0x59,0x27,0x80,0xec,0x5f,
    0x60,0x51,0x7f,0xa9,0x19,0xb5,0x4a,0x0d,0x2d,0xe5,0x7a,0x9f,0x93,0xc9,0x9c,0xef,
    0xa0,0xe0,0x3b,0x4d,0xae,0x2a,0xf5,0xb0,0xc8,0xeb,0xbb,0x3c,0x83,0x53,0x99,0x61,
    0x17,0x2b,0x04,0x7e,0xba,0x77,0xd6,0x26,0xe1,0x69,0x14,0x63,0x55,0x21,0x0c,0x7d,
];

const RCON: [u8; 10] = [0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x1b, 0x36];

#[inline]
fn xtime(x: u8) -> u8 {
    (x << 1) ^ (((x >> 7) & 1) * 0x1b)
}

#[inline]
fn gmul(mut a: u8, mut b: u8) -> u8 {
    let mut p = 0u8;
    for _ in 0..8 {
        if (b & 1) != 0 {
            p ^= a;
        }
        a = xtime(a);
        b >>= 1;
    }
    p
}

fn expand_key(key: &[u8]) -> Result<(Vec<[u8; 16]>, usize)> {
    let (nk, nr) = match key.len() {
        16 => (4usize, 10usize),
        24 => (6usize, 12usize),
        32 => (8usize, 14usize),
        n => bail!("Unsupported AES key length {n} (expected 16, 24, or 32 bytes)"),
    };
    let total_words = 4 * (nr + 1);
    let mut w = vec![[0u8; 4]; total_words];
    for i in 0..nk {
        w[i].copy_from_slice(&key[i * 4..(i + 1) * 4]);
    }
    for i in nk..total_words {
        let mut temp = w[i - 1];
        if i % nk == 0 {
            temp.rotate_left(1);
            for b in &mut temp {
                *b = SBOX[*b as usize];
            }
            temp[0] ^= RCON[i / nk - 1];
        } else if nk > 6 && i % nk == 4 {
            for b in &mut temp {
                *b = SBOX[*b as usize];
            }
        }
        for j in 0..4 {
            w[i][j] = w[i - nk][j] ^ temp[j];
        }
    }
    let mut round_keys = Vec::with_capacity(nr + 1);
    for r in 0..=nr {
        let mut rk = [0u8; 16];
        for c in 0..4 {
            rk[c * 4..(c + 1) * 4].copy_from_slice(&w[r * 4 + c]);
        }
        round_keys.push(rk);
    }
    Ok((round_keys, nr))
}

#[inline]
fn add_round_key(state: &mut [u8; 16], rk: &[u8; 16]) {
    for (s, &k) in state.iter_mut().zip(rk.iter()) {
        *s ^= k;
    }
}

fn shift_rows(s: &mut [u8; 16]) {
    // Column-major 4x4 state: index = row + 4*col
    let t = s[1];
    s[1] = s[5];
    s[5] = s[9];
    s[9] = s[13];
    s[13] = t;

    s.swap(2, 10);
    s.swap(6, 14);

    let t = s[15];
    s[15] = s[11];
    s[11] = s[7];
    s[7] = s[3];
    s[3] = t;
}

fn inv_shift_rows(s: &mut [u8; 16]) {
    let t = s[13];
    s[13] = s[9];
    s[9] = s[5];
    s[5] = s[1];
    s[1] = t;

    s.swap(2, 10);
    s.swap(6, 14);

    let t = s[3];
    s[3] = s[7];
    s[7] = s[11];
    s[11] = s[15];
    s[15] = t;
}

fn mix_columns(s: &mut [u8; 16]) {
    for c in 0..4 {
        let i = c * 4;
        let (a0, a1, a2, a3) = (s[i], s[i + 1], s[i + 2], s[i + 3]);
        s[i] = gmul(a0, 2) ^ gmul(a1, 3) ^ a2 ^ a3;
        s[i + 1] = a0 ^ gmul(a1, 2) ^ gmul(a2, 3) ^ a3;
        s[i + 2] = a0 ^ a1 ^ gmul(a2, 2) ^ gmul(a3, 3);
        s[i + 3] = gmul(a0, 3) ^ a1 ^ a2 ^ gmul(a3, 2);
    }
}

fn inv_mix_columns(s: &mut [u8; 16]) {
    for c in 0..4 {
        let i = c * 4;
        let (a0, a1, a2, a3) = (s[i], s[i + 1], s[i + 2], s[i + 3]);
        s[i] = gmul(a0, 14) ^ gmul(a1, 11) ^ gmul(a2, 13) ^ gmul(a3, 9);
        s[i + 1] = gmul(a0, 9) ^ gmul(a1, 14) ^ gmul(a2, 11) ^ gmul(a3, 13);
        s[i + 2] = gmul(a0, 13) ^ gmul(a1, 9) ^ gmul(a2, 14) ^ gmul(a3, 11);
        s[i + 3] = gmul(a0, 11) ^ gmul(a1, 13) ^ gmul(a2, 9) ^ gmul(a3, 14);
    }
}

/// Encrypt a single 16-byte AES block.
pub fn aes_encrypt_block(key: &[u8], block: [u8; 16]) -> Result<[u8; 16]> {
    let (rks, nr) = expand_key(key)?;
    Ok(encrypt_block_with_schedule(&rks, nr, block))
}

/// Decrypt a single 16-byte AES block.
pub fn aes_decrypt_block(key: &[u8], block: [u8; 16]) -> Result<[u8; 16]> {
    let (rks, nr) = expand_key(key)?;
    Ok(decrypt_block_with_schedule(&rks, nr, block))
}

fn encrypt_block_with_schedule(rks: &[[u8; 16]], nr: usize, mut s: [u8; 16]) -> [u8; 16] {
    add_round_key(&mut s, &rks[0]);
    for rk in &rks[1..nr] {
        for b in &mut s {
            *b = SBOX[*b as usize];
        }
        shift_rows(&mut s);
        mix_columns(&mut s);
        add_round_key(&mut s, rk);
    }
    for b in &mut s {
        *b = SBOX[*b as usize];
    }
    shift_rows(&mut s);
    add_round_key(&mut s, &rks[nr]);
    s
}

fn decrypt_block_with_schedule(rks: &[[u8; 16]], nr: usize, mut s: [u8; 16]) -> [u8; 16] {
    add_round_key(&mut s, &rks[nr]);
    for rk in rks[1..nr].iter().rev() {
        inv_shift_rows(&mut s);
        for b in &mut s {
            *b = INV_SBOX[*b as usize];
        }
        add_round_key(&mut s, rk);
        inv_mix_columns(&mut s);
    }
    inv_shift_rows(&mut s);
    for b in &mut s {
        *b = INV_SBOX[*b as usize];
    }
    add_round_key(&mut s, &rks[0]);
    s
}

/// Encrypt plaintext with AES-CBC and PKCS#7 padding.
pub fn aes_cbc_encrypt(key: &[u8], iv: &[u8; 16], plaintext: &[u8]) -> Result<Vec<u8>> {
    let (rks, nr) = expand_key(key)?;
    let pad_len = 16 - (plaintext.len() % 16);
    let mut out = Vec::with_capacity(plaintext.len() + pad_len);
    let mut prev = *iv;
    let mut pos = 0;
    while pos + 16 <= plaintext.len() {
        let mut block = [0u8; 16];
        for i in 0..16 {
            block[i] = plaintext[pos + i] ^ prev[i];
        }
        prev = encrypt_block_with_schedule(&rks, nr, block);
        out.extend_from_slice(&prev);
        pos += 16;
    }
    let mut last = [pad_len as u8; 16];
    let rem = plaintext.len() - pos;
    last[..rem].copy_from_slice(&plaintext[pos..]);
    for i in 0..16 {
        last[i] ^= prev[i];
    }
    let enc = encrypt_block_with_schedule(&rks, nr, last);
    out.extend_from_slice(&enc);
    Ok(out)
}

/// Decrypt AES-CBC ciphertext and verify/strip PKCS#7 padding.
pub fn aes_cbc_decrypt(key: &[u8], iv: &[u8; 16], ciphertext: &[u8]) -> Result<Vec<u8>> {
    ensure!(
        !ciphertext.is_empty() && ciphertext.len().is_multiple_of(16),
        "AES-CBC ciphertext length {} must be a nonzero multiple of 16",
        ciphertext.len()
    );
    let (rks, nr) = expand_key(key)?;
    let mut out = Vec::with_capacity(ciphertext.len());
    let mut prev = *iv;
    for &ct in ciphertext.as_chunks::<16>().0 {
        let mut pt = decrypt_block_with_schedule(&rks, nr, ct);
        for i in 0..16 {
            pt[i] ^= prev[i];
        }
        out.extend_from_slice(&pt);
        prev = ct;
    }
    let pad = *out.last().unwrap() as usize;
    ensure!(
        (1..=16).contains(&pad) && out[out.len() - pad..].iter().all(|&b| b as usize == pad),
        "Invalid PKCS#7 padding (last byte 0x{pad:02x})"
    );
    out.truncate(out.len() - pad);
    Ok(out)
}

/// Decrypt an AES-ECB buffer in-place block by block (no unpadding).
pub fn aes_ecb_decrypt_raw(key: &[u8], ciphertext: &[u8]) -> Result<Vec<u8>> {
    ensure!(
        ciphertext.len().is_multiple_of(16),
        "AES-ECB ciphertext length {} must be a multiple of 16",
        ciphertext.len()
    );
    let (rks, nr) = expand_key(key)?;
    let mut out = Vec::with_capacity(ciphertext.len());
    for &ct in ciphertext.as_chunks::<16>().0 {
        out.extend_from_slice(&decrypt_block_with_schedule(&rks, nr, ct));
    }
    Ok(out)
}

/// Decrypt a `ModifiableSet.db` `device_config.config_value` BLOB using the S1 factory
/// AES-256-CBC key and IV (`sss::encrypt::CipherImp`).
pub fn decrypt_s1_config_blob(ciphertext: &[u8]) -> Result<Vec<u8>> {
    aes_cbc_decrypt(&S1_CALIB_AES256_KEY, &S1_CALIB_AES256_IV, ciphertext)
}

/// Decrypt a `MyCipher` (`encipher_incipher.dll`) AES-128-ECB BLOB, dropping the
/// trailing 16-byte space-padded block as `MyCipher::incipher_from_str` does.
pub fn decrypt_my_cipher_blob(ciphertext: &[u8]) -> Result<Vec<u8>> {
    ensure!(
        ciphertext.len() >= 16 && ciphertext.len().is_multiple_of(16),
        "MyCipher ciphertext length {} must be >= 16 and a multiple of 16",
        ciphertext.len()
    );
    let mut plain = aes_ecb_decrypt_raw(&S1_MYCIPHER_AES128_KEY, ciphertext)?;
    plain.truncate(plain.len() - 16);
    Ok(plain)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fips_197_aes128_vector() {
        let key = [
            0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d,
            0x0e, 0x0f,
        ];
        let pt = [
            0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd,
            0xee, 0xff,
        ];
        let expected = [
            0x69, 0xc4, 0xe0, 0xd8, 0x6a, 0x7b, 0x04, 0x30, 0xd8, 0xcd, 0xb7, 0x80, 0x70, 0xb4,
            0xc5, 0x5a,
        ];
        assert_eq!(aes_encrypt_block(&key, pt).unwrap(), expected);
        assert_eq!(aes_decrypt_block(&key, expected).unwrap(), pt);
    }

    #[test]
    fn fips_197_aes256_vector() {
        let key: [u8; 32] = core::array::from_fn(|i| i as u8);
        let pt = [
            0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd,
            0xee, 0xff,
        ];
        let expected = [
            0x8e, 0xa2, 0xb7, 0xca, 0x51, 0x67, 0x45, 0xbf, 0xea, 0xfc, 0x49, 0x90, 0x4b, 0x49,
            0x60, 0x89,
        ];
        assert_eq!(aes_encrypt_block(&key, pt).unwrap(), expected);
        assert_eq!(aes_decrypt_block(&key, expected).unwrap(), pt);
    }

    #[test]
    fn s1_config_cbc_round_trip() {
        let msg = b"{\"fx\":1820.5,\"fy\":1820.2,\"cx\":960.0,\"cy\":600.0}";
        let ct = aes_cbc_encrypt(&S1_CALIB_AES256_KEY, &S1_CALIB_AES256_IV, msg).unwrap();
        assert_eq!(ct.len() % 16, 0);
        assert_ne!(&ct[..msg.len()], msg);
        let pt = decrypt_s1_config_blob(&ct).unwrap();
        assert_eq!(pt, msg);
    }
}
