//! Zero-dependency pure-Rust FlatBuffers wire-format encoder & decoder.
//! Compatible with flatc little-endian binary tables, vtables, strings, and byte/table vectors.

#[inline]
pub fn read_u16(buf: &[u8], off: usize) -> Option<u16> {
    Some(u16::from_le_bytes(buf.get(off..off + 2)?.try_into().ok()?))
}
#[inline]
pub fn read_i16(buf: &[u8], off: usize) -> Option<i16> {
    Some(i16::from_le_bytes(buf.get(off..off + 2)?.try_into().ok()?))
}
#[inline]
pub fn read_u32(buf: &[u8], off: usize) -> Option<u32> {
    Some(u32::from_le_bytes(buf.get(off..off + 4)?.try_into().ok()?))
}
#[inline]
pub fn read_i32(buf: &[u8], off: usize) -> Option<i32> {
    Some(i32::from_le_bytes(buf.get(off..off + 4)?.try_into().ok()?))
}
#[inline]
pub fn read_u64(buf: &[u8], off: usize) -> Option<u64> {
    Some(u64::from_le_bytes(buf.get(off..off + 8)?.try_into().ok()?))
}
#[inline]
pub fn read_f32(buf: &[u8], off: usize) -> Option<f32> {
    Some(f32::from_le_bytes(buf.get(off..off + 4)?.try_into().ok()?))
}
#[inline]
pub fn read_f64(buf: &[u8], off: usize) -> Option<f64> {
    Some(f64::from_le_bytes(buf.get(off..off + 8)?.try_into().ok()?))
}

#[derive(Clone, Copy)]
pub struct TableReader<'a> {
    buf: &'a [u8],
    table_pos: usize,
    vtable_pos: usize,
    vtable_size: usize,
}

impl<'a> TableReader<'a> {
    pub fn root(buf: &'a [u8]) -> Option<Self> {
        if buf.len() < 8 {
            return None;
        }
        let root_off = read_u32(buf, 0)? as usize;
        Self::at(buf, root_off)
    }

    pub fn at(buf: &'a [u8], table_pos: usize) -> Option<Self> {
        let vtable_rel = read_i32(buf, table_pos)? as i64;
        let vt = (table_pos as i64).checked_sub(vtable_rel)?;
        if vt < 0 {
            return None;
        }
        let vtable_pos = vt as usize;
        let vtable_size = read_u16(buf, vtable_pos)? as usize;
        if vtable_size < 4 || vtable_pos + vtable_size > buf.len() {
            return None;
        }
        Some(Self {
            buf,
            table_pos,
            vtable_pos,
            vtable_size,
        })
    }

    pub fn num_slots(&self) -> usize {
        self.vtable_size.saturating_sub(4) / 2
    }

    pub fn field_pos(&self, slot: usize) -> Option<usize> {
        if slot + 2 > self.vtable_size {
            return None;
        }
        let off = read_u16(self.buf, self.vtable_pos + slot)? as usize;
        if off == 0 {
            return None;
        }
        let pos = self.table_pos + off;
        if pos < self.buf.len() {
            Some(pos)
        } else {
            None
        }
    }

    pub fn get_u8(&self, slot: usize, def: u8) -> u8 {
        self.field_pos(slot)
            .and_then(|p| self.buf.get(p).copied())
            .unwrap_or(def)
    }

    pub fn get_u16(&self, slot: usize, def: u16) -> u16 {
        self.field_pos(slot)
            .and_then(|p| read_u16(self.buf, p))
            .unwrap_or(def)
    }

    pub fn get_u32(&self, slot: usize, def: u32) -> u32 {
        self.field_pos(slot)
            .and_then(|p| read_u32(self.buf, p))
            .unwrap_or(def)
    }

    pub fn get_i32(&self, slot: usize, def: i32) -> i32 {
        self.field_pos(slot)
            .and_then(|p| read_i32(self.buf, p))
            .unwrap_or(def)
    }

    pub fn get_u64(&self, slot: usize, def: u64) -> u64 {
        self.field_pos(slot)
            .and_then(|p| read_u64(self.buf, p))
            .unwrap_or(def)
    }

    pub fn get_f32(&self, slot: usize, def: f32) -> f32 {
        self.field_pos(slot)
            .and_then(|p| read_f32(self.buf, p))
            .unwrap_or(def)
    }

    pub fn get_string(&self, slot: usize) -> Option<String> {
        let p = self.field_pos(slot)?;
        let rel = read_u32(self.buf, p)? as usize;
        let spos = p + rel;
        let slen = read_u32(self.buf, spos)? as usize;
        let bytes = self.buf.get(spos + 4..spos + 4 + slen)?;
        Some(String::from_utf8_lossy(bytes).into_owned())
    }

    pub fn get_bytes(&self, slot: usize) -> Option<Vec<u8>> {
        let p = self.field_pos(slot)?;
        let rel = read_u32(self.buf, p)? as usize;
        let vpos = p + rel;
        let vlen = read_u32(self.buf, vpos)? as usize;
        let bytes = self.buf.get(vpos + 4..vpos + 4 + vlen)?;
        Some(bytes.to_vec())
    }

    pub fn get_f64_vec(&self, slot: usize) -> Option<Vec<f64>> {
        let p = self.field_pos(slot)?;
        let rel = read_u32(self.buf, p)? as usize;
        let vpos = p + rel;
        let count = read_u32(self.buf, vpos)? as usize;
        let byte_len = count.checked_mul(8)?;
        let bytes = self.buf.get(vpos + 4..vpos + 4 + byte_len)?;
        Some(
            bytes
                .as_chunks::<8>()
                .0
                .iter()
                .copied()
                .map(f64::from_le_bytes)
                .collect(),
        )
    }

    pub fn get_f32_vec(&self, slot: usize) -> Option<Vec<f32>> {
        let p = self.field_pos(slot)?;
        let rel = read_u32(self.buf, p)? as usize;
        let vpos = p + rel;
        let count = read_u32(self.buf, vpos)? as usize;
        let byte_len = count.checked_mul(4)?;
        let bytes = self.buf.get(vpos + 4..vpos + 4 + byte_len)?;
        Some(
            bytes
                .as_chunks::<4>()
                .0
                .iter()
                .copied()
                .map(f32::from_le_bytes)
                .collect(),
        )
    }

    pub fn get_u32_vec(&self, slot: usize) -> Option<Vec<u32>> {
        let p = self.field_pos(slot)?;
        let rel = read_u32(self.buf, p)? as usize;
        let vpos = p + rel;
        let count = read_u32(self.buf, vpos)? as usize;
        let byte_len = count.checked_mul(4)?;
        let bytes = self.buf.get(vpos + 4..vpos + 4 + byte_len)?;
        Some(
            bytes
                .as_chunks::<4>()
                .0
                .iter()
                .copied()
                .map(u32::from_le_bytes)
                .collect(),
        )
    }

    pub fn get_table(&self, slot: usize) -> Option<TableReader<'a>> {
        let p = self.field_pos(slot)?;
        let rel = read_u32(self.buf, p)? as usize;
        TableReader::at(self.buf, p + rel)
    }

    pub fn get_table_vec(&self, slot: usize) -> Vec<TableReader<'a>> {
        let Some(p) = self.field_pos(slot) else {
            return Vec::new();
        };
        let Some(rel) = read_u32(self.buf, p).map(|v| v as usize) else {
            return Vec::new();
        };
        let vpos = p + rel;
        let Some(count) = read_u32(self.buf, vpos).map(|v| v as usize) else {
            return Vec::new();
        };
        if vpos + 4 + count * 4 > self.buf.len() {
            return Vec::new();
        }
        let mut out = Vec::with_capacity(count);
        for i in 0..count {
            let elem_pos = vpos + 4 + i * 4;
            if let Some(elem_rel) = read_u32(self.buf, elem_pos).map(|v| v as usize) {
                if let Some(tr) = TableReader::at(self.buf, elem_pos + elem_rel) {
                    out.push(tr);
                }
            }
        }
        out
    }

    pub fn get_string_vec(&self, slot: usize) -> Vec<String> {
        let Some(p) = self.field_pos(slot) else {
            return Vec::new();
        };
        let Some(rel) = read_u32(self.buf, p).map(|v| v as usize) else {
            return Vec::new();
        };
        let vpos = p + rel;
        let Some(count) = read_u32(self.buf, vpos).map(|v| v as usize) else {
            return Vec::new();
        };
        if vpos + 4 + count * 4 > self.buf.len() {
            return Vec::new();
        }
        let mut out = Vec::with_capacity(count);
        for i in 0..count {
            let elem_pos = vpos + 4 + i * 4;
            if let Some(elem_rel) = read_u32(self.buf, elem_pos).map(|v| v as usize) {
                let spos = elem_pos + elem_rel;
                if let Some(slen) = read_u32(self.buf, spos).map(|v| v as usize) {
                    if let Some(bytes) = self.buf.get(spos + 4..spos + 4 + slen) {
                        out.push(String::from_utf8_lossy(bytes).into_owned());
                    }
                }
            }
        }
        out
    }
}

/// Back-to-front FlatBuffers binary builder.
pub struct Builder {
    buf: Vec<u8>,
    fields: Vec<(u16, u32)>,
    table_end: u32,
    max_align: usize,
}

impl Default for Builder {
    fn default() -> Self {
        Self::new()
    }
}

impl Builder {
    pub fn new() -> Self {
        Self {
            buf: Vec::with_capacity(256),
            fields: Vec::new(),
            table_end: 0,
            max_align: 1,
        }
    }

    #[inline]
    pub fn offset(&self) -> u32 {
        self.buf.len() as u32
    }

    fn prep(&mut self, align: usize, additional: usize) {
        if align > self.max_align {
            self.max_align = align;
        }
        let rem = (self.buf.len() + additional) % align;
        if rem != 0 {
            let pad = align - rem;
            self.buf.resize(self.buf.len() + pad, 0);
        }
    }

    fn push_u8(&mut self, v: u8) {
        self.buf.push(v);
    }

    fn push_u16(&mut self, v: u16) {
        let b = v.to_le_bytes();
        self.buf.push(b[1]);
        self.buf.push(b[0]);
    }

    fn push_u32(&mut self, v: u32) {
        let b = v.to_le_bytes();
        self.buf.push(b[3]);
        self.buf.push(b[2]);
        self.buf.push(b[1]);
        self.buf.push(b[0]);
    }

    fn push_i32(&mut self, v: i32) {
        self.push_u32(v as u32);
    }

    fn push_u64(&mut self, v: u64) {
        let b = v.to_le_bytes();
        for &byte in b.iter().rev() {
            self.buf.push(byte);
        }
    }

    fn push_bytes(&mut self, data: &[u8]) {
        self.buf.extend(data.iter().rev().copied());
    }

    fn push_uoffset(&mut self, target_off: u32) {
        let rel = (self.offset() + 4) - target_off;
        self.push_u32(rel);
    }

    pub fn create_string(&mut self, s: &str) -> u32 {
        let bytes = s.as_bytes();
        self.prep(4, bytes.len() + 1 + 4);
        self.push_u8(0);
        self.push_bytes(bytes);
        self.push_u32(bytes.len() as u32);
        self.offset()
    }

    pub fn create_byte_vector(&mut self, v: &[u8]) -> u32 {
        self.prep(4, v.len() + 4);
        self.push_bytes(v);
        self.push_u32(v.len() as u32);
        self.offset()
    }

    pub fn create_f64_vector(&mut self, vals: &[f64]) -> u32 {
        self.prep(8, vals.len() * 8 + 4);
        for &v in vals.iter().rev() {
            self.push_u64(v.to_bits());
        }
        self.push_u32(vals.len() as u32);
        self.offset()
    }

    pub fn create_table_vector(&mut self, offsets: &[u32]) -> u32 {
        self.prep(4, offsets.len() * 4 + 4);
        for &off in offsets.iter().rev() {
            self.push_uoffset(off);
        }
        self.push_u32(offsets.len() as u32);
        self.offset()
    }

    pub fn start_table(&mut self) {
        self.fields.clear();
        self.table_end = self.offset();
    }

    pub fn add_u8(&mut self, slot: u16, val: u8) {
        self.push_u8(val);
        self.fields.push((slot, self.offset()));
    }

    pub fn add_u16(&mut self, slot: u16, val: u16) {
        self.prep(2, 0);
        self.push_u16(val);
        self.fields.push((slot, self.offset()));
    }

    pub fn add_u32(&mut self, slot: u16, val: u32) {
        self.prep(4, 0);
        self.push_u32(val);
        self.fields.push((slot, self.offset()));
    }

    pub fn add_f32(&mut self, slot: u16, val: f32) {
        self.add_u32(slot, val.to_bits());
    }

    pub fn add_u64(&mut self, slot: u16, val: u64) {
        self.prep(8, 0);
        self.push_u64(val);
        self.fields.push((slot, self.offset()));
    }

    pub fn add_offset(&mut self, slot: u16, target_off: u32) {
        if target_off == 0 {
            return;
        }
        self.prep(4, 0);
        self.push_uoffset(target_off);
        self.fields.push((slot, self.offset()));
    }

    pub fn end_table(&mut self) -> u32 {
        self.prep(4, 0);
        self.push_i32(0); // placeholder for vtable soffset
        let table_start = self.offset();
        let table_size = (table_start - self.table_end) as u16;

        let max_slot = self.fields.iter().map(|f| f.0).max().unwrap_or(2);
        let vtable_size = max_slot + 2;
        let mut vtable = vec![0u16; (vtable_size / 2) as usize];
        vtable[0] = vtable_size;
        vtable[1] = table_size;
        for &(slot, fpos) in &self.fields {
            vtable[(slot / 2) as usize] = (table_start - fpos) as u16;
        }

        self.prep(2, 0);
        for &entry in vtable.iter().rev() {
            self.push_u16(entry);
        }
        let vtable_start = self.offset();

        let soff = (vtable_start as i32) - (table_start as i32);
        let b = soff.to_le_bytes();
        let ts = table_start as usize;
        self.buf[ts - 1] = b[0];
        self.buf[ts - 2] = b[1];
        self.buf[ts - 3] = b[2];
        self.buf[ts - 4] = b[3];

        table_start
    }

    pub fn finish(mut self, root_table: u32) -> Vec<u8> {
        self.prep(self.max_align, 4);
        self.push_uoffset(root_table);
        self.buf.reverse();
        self.buf
    }
}
