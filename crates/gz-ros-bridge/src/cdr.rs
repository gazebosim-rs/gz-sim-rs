// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Little-endian plain CDR, as every ROS 2 middleware serializes messages.

const LITTLE_ENDIAN: [u8; 4] = [0, 1, 0, 0];

/// Fields are aligned from the end of the encapsulation header.
fn padding(length: usize, alignment: usize) -> usize {
    (length - LITTLE_ENDIAN.len()).wrapping_neg() % alignment
}

pub(crate) struct Writer(Vec<u8>);

impl Writer {
    pub fn new() -> Self {
        Self(LITTLE_ENDIAN.to_vec())
    }

    fn put<const N: usize>(&mut self, bytes: [u8; N]) {
        let aligned = self.0.len() + padding(self.0.len(), N);
        self.0.resize(aligned, 0);
        self.0.extend(bytes);
    }

    pub fn u8(&mut self, value: u8) {
        self.put([value]);
    }

    pub fn i32(&mut self, value: i32) {
        self.put(value.to_le_bytes());
    }

    pub fn u32(&mut self, value: u32) {
        self.put(value.to_le_bytes());
    }

    pub fn f32(&mut self, value: f64) {
        self.put((value as f32).to_le_bytes());
    }

    pub fn f64(&mut self, value: f64) {
        self.put(value.to_le_bytes());
    }

    pub fn f64s(&mut self, values: impl IntoIterator<Item = f64>) {
        values.into_iter().for_each(|value| self.f64(value));
    }

    /// None when the length does not fit the wire's 32 bits.
    pub fn length(&mut self, length: usize) -> Option<()> {
        self.u32(length.try_into().ok()?);
        Some(())
    }

    pub fn bytes(&mut self, values: &[u8]) -> Option<()> {
        self.length(values.len())?;
        self.0.extend(values);
        Some(())
    }

    pub fn string(&mut self, value: &str) -> Option<()> {
        self.length(value.len() + 1)?;
        self.0.extend(value.bytes());
        self.0.push(0);
        Some(())
    }

    pub fn finish(self) -> Vec<u8> {
        self.0
    }
}

pub(crate) struct Reader<'a> {
    bytes: &'a [u8],
    at: usize,
}

impl<'a> Reader<'a> {
    pub fn new(bytes: &'a [u8]) -> Option<Self> {
        // The last two header bytes are options, which plain CDR leaves unused.
        (bytes.len() >= LITTLE_ENDIAN.len() && bytes[..2] == LITTLE_ENDIAN[..2]).then_some(Self {
            bytes,
            at: LITTLE_ENDIAN.len(),
        })
    }

    fn take<const N: usize>(&mut self) -> Option<[u8; N]> {
        let start = self.at + padding(self.at, N);
        let value = self.bytes.get(start..start + N)?.try_into().ok()?;
        self.at = start + N;
        Some(value)
    }

    pub fn u32(&mut self) -> Option<u32> {
        self.take().map(u32::from_le_bytes)
    }

    pub fn bool(&mut self) -> Option<bool> {
        match self.take::<1>()? {
            [0] => Some(false),
            [1] => Some(true),
            _ => None,
        }
    }

    pub fn f64(&mut self) -> Option<f64> {
        self.take().map(f64::from_le_bytes)
    }

    pub fn skip_string(&mut self) -> Option<()> {
        let length = usize::try_from(self.u32()?).ok()?;
        self.at = self
            .at
            .checked_add(length)
            .filter(|&end| end <= self.bytes.len())?;
        Some(())
    }
}
