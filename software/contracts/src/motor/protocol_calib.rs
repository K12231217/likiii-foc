//! 标定档案记录（64 B、CRC-32、A/B 双槽）与零位标定的纯判定逻辑。

use crate::motor::config_hw::{CALIB_SLOT_BYTES, FLASH_PAGE_BYTES};

pub const CALIB_MAGIC: u32 = 0x4341_4C42;
pub const CALIB_VERSION: u16 = 3;
pub const CALIB_RECORD_BYTES: usize = 64;
pub const CALIB_CRC_BYTES: usize = 60;
pub const ENC_POLE_PAIRS: u8 = 14;

pub const OFFSET_MID_CODE: i16 = 2_048;
pub const OFFSET_WINDOW_SAMPLES: usize = 128;
pub const OFFSET_MIN_SAMPLES: usize = 96;
pub const OFFSET_ENVELOPE_LSB: i16 = 50;
pub const OFFSET_MAX_BAND_LSB: u16 = 4;
pub const OFFSET_MAX_2048_PERMILLE: u16 = 100;
pub const OFFSET_MAX_STEP_LSB: i16 = 1;
pub const OFFSET_STATE_DELTA_LSB: i16 = 2;

const _: () = assert!(CALIB_SLOT_BYTES >= CALIB_RECORD_BYTES as u32);
const _: () = assert!(CALIB_RECORD_BYTES.is_multiple_of(8));
const _: () = assert!(CALIB_CRC_BYTES + 4 == CALIB_RECORD_BYTES);
const _: () = assert!(FLASH_PAGE_BYTES >= CALIB_RECORD_BYTES as u32);

/// 编码器对齐字段的唯一位级校验：零位有限、非负零、在 `[0, TAU)`，方向 ±1、极对数 14。
pub fn is_valid_enc_align(zero_bits: u32, dir: i8, pole_pairs: u8) -> bool {
    let zero = f32::from_bits(zero_bits);
    zero.is_finite()
        && !zero.is_sign_negative()
        && (0.0..core::f32::consts::TAU).contains(&zero)
        && matches!(dir, -1 | 1)
        && pole_pairs == ENC_POLE_PAIRS
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibError {
    Magic,
    Version,
    Crc,
    EncAlign,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum OffsetFault {
    Missing = 0,
    OutOfRange = 1,
    BadWindow = 2,
    NotSettled = 3,
    StateMismatch = 4,
}

impl OffsetFault {
    pub const fn from_u8(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::Missing),
            1 => Some(Self::OutOfRange),
            2 => Some(Self::BadWindow),
            3 => Some(Self::NotSettled),
            4 => Some(Self::StateMismatch),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CalibRecord {
    pub seq: u32,
    pub board_uid: [u32; 3],
    pub offset_enable_lsb: [i16; 3],
    pub offset_safe_off_lsb: [i16; 3],
    pub gain_q14: [u16; 2],
    pub ovp_mv: u16,
    pub enc_mech_zero_bits: u32,
    pub enc_dir: i8,
    pub enc_pole_pairs: u8,
}

impl CalibRecord {
    pub fn encode(&self) -> [u8; CALIB_RECORD_BYTES] {
        let mut out = [0u8; CALIB_RECORD_BYTES];
        put(&mut out, 0, &CALIB_MAGIC.to_le_bytes());
        put(&mut out, 4, &CALIB_VERSION.to_le_bytes());
        put(&mut out, 8, &self.seq.to_le_bytes());
        for (i, v) in self.board_uid.iter().enumerate() {
            put(&mut out, 12 + 4 * i, &v.to_le_bytes());
        }
        for (i, v) in self.offset_enable_lsb.iter().enumerate() {
            put(&mut out, 24 + 2 * i, &(*v as u16).to_le_bytes());
        }
        for (i, v) in self.offset_safe_off_lsb.iter().enumerate() {
            put(&mut out, 30 + 2 * i, &(*v as u16).to_le_bytes());
        }
        for (i, v) in self.gain_q14.iter().enumerate() {
            put(&mut out, 36 + 2 * i, &v.to_le_bytes());
        }
        put(&mut out, 40, &self.ovp_mv.to_le_bytes());
        put(&mut out, 42, &self.enc_mech_zero_bits.to_le_bytes());
        put(&mut out, 46, &[self.enc_dir as u8]);
        put(&mut out, 47, &[self.enc_pole_pairs]);
        let crc = crc32_ieee(&out[..CALIB_CRC_BYTES]).to_le_bytes();
        put(&mut out, CALIB_CRC_BYTES, &crc);
        out
    }

    pub fn decode(raw: &[u8; CALIB_RECORD_BYTES]) -> Result<Self, CalibError> {
        if get_u32(raw, 0) != CALIB_MAGIC {
            return Err(CalibError::Magic);
        }
        if get_u16(raw, 4) != CALIB_VERSION {
            return Err(CalibError::Version);
        }
        if get_u32(raw, CALIB_CRC_BYTES) != crc32_ieee(&raw[..CALIB_CRC_BYTES]) {
            return Err(CalibError::Crc);
        }
        let record = Self {
            seq: get_u32(raw, 8),
            board_uid: [12, 16, 20].map(|o| get_u32(raw, o)),
            offset_enable_lsb: [24, 26, 28].map(|o| get_u16(raw, o) as i16),
            offset_safe_off_lsb: [30, 32, 34].map(|o| get_u16(raw, o) as i16),
            gain_q14: [get_u16(raw, 36), get_u16(raw, 38)],
            ovp_mv: get_u16(raw, 40),
            enc_mech_zero_bits: get_u32(raw, 42),
            enc_dir: get_u8(raw, 46) as i8,
            enc_pole_pairs: get_u8(raw, 47),
        };
        if !is_valid_enc_align(
            record.enc_mech_zero_bits,
            record.enc_dir,
            record.enc_pole_pairs,
        ) || !enc_reserved_is_zero(raw)
        {
            return Err(CalibError::EncAlign);
        }
        Ok(record)
    }

    /// 通过校验的 `(enc_mech_zero_rad, enc_dir)`；极对数/方向/零位任一非法返回 `None`。
    pub fn enc_align(&self) -> Option<(f32, i8)> {
        is_valid_enc_align(self.enc_mech_zero_bits, self.enc_dir, self.enc_pole_pairs)
            .then_some((f32::from_bits(self.enc_mech_zero_bits), self.enc_dir))
    }

    pub fn offset_enable_code(&self) -> [f32; 3] {
        lsb_to_code(&self.offset_enable_lsb)
    }

    pub fn offset_safe_off_code(&self) -> [f32; 3] {
        lsb_to_code(&self.offset_safe_off_lsb)
    }
}

fn lsb_to_code(lsb: &[i16; 3]) -> [f32; 3] {
    lsb.map(|value| f32::from(OFFSET_MID_CODE) + f32::from(value))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OffsetInput {
    pub code: [u16; 3],
    pub adc_ok: bool,
    pub window_ok: bool,
    pub nfault_high: bool,
    pub n_sleep_high: bool,
    pub vbus_ok: bool,
    pub encoder_still: bool,
}

impl OffsetInput {
    pub fn gates_ok(&self) -> bool {
        self.adc_ok
            && self.window_ok
            && self.nfault_high
            && self.n_sleep_high
            && self.vbus_ok
            && self.encoder_still
    }
}

#[derive(Clone, Copy)]
pub struct OffsetWindow {
    buf: [[u16; OFFSET_WINDOW_SAMPLES]; 3],
    n: usize,
    rejected: usize,
}

impl Default for OffsetWindow {
    fn default() -> Self {
        Self::new()
    }
}

impl OffsetWindow {
    pub const fn new() -> Self {
        Self {
            buf: [[0u16; OFFSET_WINDOW_SAMPLES]; 3],
            n: 0,
            rejected: 0,
        }
    }

    pub fn push(&mut self, input: OffsetInput) {
        if !input.gates_ok() {
            self.rejected = self.rejected.saturating_add(1);
            return;
        }
        if self.n < OFFSET_WINDOW_SAMPLES {
            for (slot, code) in self.buf.iter_mut().zip(input.code.iter()) {
                if let Some(cell) = slot.get_mut(self.n) {
                    *cell = *code;
                }
            }
            self.n += 1;
        }
    }

    pub const fn samples(&self) -> usize {
        self.n
    }

    pub const fn rejected(&self) -> usize {
        self.rejected
    }

    pub const fn is_full(&self) -> bool {
        self.n >= OFFSET_WINDOW_SAMPLES
    }

    pub fn mean_lsb(&self) -> [f32; 3] {
        let mut out = [0.0f32; 3];
        if self.n == 0 {
            return out;
        }
        for (phase, slot) in self.buf.iter().enumerate() {
            let sum: u32 = slot.iter().take(self.n).map(|v| u32::from(*v)).sum();
            if let Some(cell) = out.get_mut(phase) {
                *cell = (sum as f32) / (self.n as f32) - f32::from(OFFSET_MID_CODE);
            }
        }
        out
    }

    pub fn finish(self) -> Result<[i16; 3], OffsetFault> {
        if self.n < OFFSET_MIN_SAMPLES {
            return Err(OffsetFault::BadWindow);
        }
        let n = self.n;
        let mut out = [0i16; 3];
        for (phase, slot) in self.buf.iter().enumerate() {
            let mut sorted = *slot;
            let Some(view) = sorted.get_mut(..n) else {
                return Err(OffsetFault::BadWindow);
            };
            view.sort_unstable();
            let (Some(med), Some(p5), Some(p95)) = (
                view.get(n / 2),
                view.get((n * 5) / 100),
                view.get((n * 95) / 100),
            ) else {
                return Err(OffsetFault::BadWindow);
            };
            if i32::from(*p95) - i32::from(*p5) > i32::from(OFFSET_MAX_BAND_LSB) {
                return Err(OffsetFault::BadWindow);
            }
            let hits = view.iter().filter(|&&v| v == 2048).count() as u32;
            if hits * 1000 > u32::from(OFFSET_MAX_2048_PERMILLE) * (n as u32) {
                return Err(OffsetFault::BadWindow);
            }
            let lsb = i32::from(*med) - i32::from(OFFSET_MID_CODE);
            if lsb.abs() > i32::from(OFFSET_ENVELOPE_LSB) {
                return Err(OffsetFault::OutOfRange);
            }
            let Some(cell) = out.get_mut(phase) else {
                return Err(OffsetFault::BadWindow);
            };
            *cell = lsb as i16;
        }
        Ok(out)
    }
}

pub fn window_settled(prev: [i16; 3], cur: [i16; 3]) -> bool {
    prev.iter()
        .zip(cur.iter())
        .all(|(a, b)| (i32::from(*a) - i32::from(*b)).abs() <= i32::from(OFFSET_MAX_STEP_LSB))
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DualWindowSettler {
    prev: Option<[i16; 3]>,
}

impl DualWindowSettler {
    pub const fn new() -> Self {
        Self { prev: None }
    }

    pub fn step(&mut self, med: [i16; 3]) -> Option<[i16; 3]> {
        match self.prev {
            Some(prev) if window_settled(prev, med) => Some(med),
            _ => {
                self.prev = Some(med);
                None
            }
        }
    }

    pub fn reset(&mut self) {
        self.prev = None;
    }
}

pub fn state_mismatch(enable: [i16; 3], safe_off: [i16; 3]) -> bool {
    enable
        .iter()
        .zip(safe_off.iter())
        .all(|(a, b)| (i32::from(*a) - i32::from(*b)).abs() <= i32::from(OFFSET_STATE_DELTA_LSB))
}

pub fn pick(a: Option<CalibRecord>, b: Option<CalibRecord>) -> Option<CalibRecord> {
    match (a, b) {
        (Some(a), Some(b)) => Some(if b.seq > a.seq { b } else { a }),
        (Some(a), None) => Some(a),
        (None, Some(b)) => Some(b),
        (None, None) => None,
    }
}

/// CRC-32 IEEE 802.3（反射多项式 `0xEDB8_8320`，初值/异或全 1）。
pub fn crc32_ieee(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for byte in bytes {
        crc ^= u32::from(*byte);
        for _ in 0..8 {
            let mask = 0u32.wrapping_sub(crc & 1);
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

fn put(out: &mut [u8], at: usize, bytes: &[u8]) {
    for (dst, src) in out.iter_mut().skip(at).zip(bytes.iter()) {
        *dst = *src;
    }
}

fn get_u16(bytes: &[u8], at: usize) -> u16 {
    let mut b = [0u8; 2];
    for (dst, src) in b.iter_mut().zip(bytes.iter().skip(at)) {
        *dst = *src;
    }
    u16::from_le_bytes(b)
}

fn get_u32(bytes: &[u8], at: usize) -> u32 {
    let mut b = [0u8; 4];
    for (dst, src) in b.iter_mut().zip(bytes.iter().skip(at)) {
        *dst = *src;
    }
    u32::from_le_bytes(b)
}

fn get_u8(bytes: &[u8], at: usize) -> u8 {
    bytes.get(at).copied().unwrap_or(0)
}

fn enc_reserved_is_zero(bytes: &[u8; CALIB_RECORD_BYTES]) -> bool {
    bytes
        .get(48..CALIB_CRC_BYTES)
        .is_some_and(|reserved| reserved.iter().all(|byte| *byte == 0))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::PropRng;
    fn zero_bits(rng: &mut PropRng) -> u32 {
        let counts = rng.u16() % 16_384;
        (counts as f32 * (core::f32::consts::TAU / 16_384.0)).to_bits()
    }
    fn record(rng: &mut PropRng) -> CalibRecord {
        CalibRecord {
            seq: rng.u32(),
            board_uid: [rng.u32(), rng.u32(), rng.u32()],
            offset_enable_lsb: [rng.i16(), rng.i16(), rng.i16()],
            offset_safe_off_lsb: [rng.i16(), rng.i16(), rng.i16()],
            gain_q14: [rng.u16(), rng.u16()],
            ovp_mv: rng.u16(),
            enc_mech_zero_bits: zero_bits(rng),
            enc_dir: if rng.next_u64() & 1 == 0 { 1 } else { -1 },
            enc_pole_pairs: ENC_POLE_PAIRS,
        }
    }
    fn sample(seq: u32) -> CalibRecord {
        CalibRecord {
            seq,
            board_uid: [0x1122_3344, 0x5566_7788, 0x99AA_BBCC],
            offset_enable_lsb: [-12, -8, -6],
            offset_safe_off_lsb: [-5, 0, 1],
            gain_q14: [16_384, 16_000],
            ovp_mv: 27_000,
            enc_mech_zero_bits: (core::f32::consts::TAU - 0.000_1).to_bits(),
            enc_dir: -1,
            enc_pole_pairs: ENC_POLE_PAIRS,
        }
    }
    fn reseal(raw: &mut [u8; CALIB_RECORD_BYTES]) {
        let crc = crc32_ieee(&raw[..CALIB_CRC_BYTES]);
        put(raw, CALIB_CRC_BYTES, &crc.to_le_bytes());
    }
    fn field_raw(rec: &CalibRecord) -> [u8; CALIB_RECORD_BYTES] {
        rec.encode()
    }
    fn input(code: [u16; 3]) -> OffsetInput {
        OffsetInput {
            code,
            adc_ok: true,
            window_ok: true,
            nfault_high: true,
            n_sleep_high: true,
            vbus_ok: true,
            encoder_still: true,
        }
    }
    fn window(count: usize, mut code: impl FnMut(usize) -> [u16; 3]) -> OffsetWindow {
        let mut w = OffsetWindow::new();
        for k in 0..count {
            w.push(input(code(k)));
        }
        w
    }
    #[test]
    fn record_roundtrips_and_rejects_bad_header() {
        let rec = sample(7);
        let raw = rec.encode();
        assert_eq!(CalibRecord::decode(&raw), Ok(rec));
        assert_eq!(raw.len(), 64);
        let mut bad = raw;
        bad[0] ^= 0xFF;
        assert_eq!(CalibRecord::decode(&bad), Err(CalibError::Magic));
        let mut bad = raw;
        bad[4] = 9;
        assert_eq!(CalibRecord::decode(&bad), Err(CalibError::Version));
        let mut bad = raw;
        bad[24] ^= 0x01;
        assert_eq!(CalibRecord::decode(&bad), Err(CalibError::Crc));
    }
    #[test]
    fn version1_and_version2_records_are_rejected() {
        for version in [1u16, 2] {
            let mut raw = [0u8; CALIB_RECORD_BYTES];
            put(&mut raw, 0, &CALIB_MAGIC.to_le_bytes());
            put(&mut raw, 4, &version.to_le_bytes());
            reseal(&mut raw);
            assert_eq!(CalibRecord::decode(&raw), Err(CalibError::Version));
        }
    }
    #[test]
    fn enc_align_fields_are_exact_and_validated() {
        let rec = sample(7);
        let raw = rec.encode();
        assert_eq!(
            raw.get(42..46),
            Some(rec.enc_mech_zero_bits.to_le_bytes().as_slice())
        );
        assert_eq!(raw.get(46), Some(&0xFF));
        assert_eq!(raw.get(47), Some(&ENC_POLE_PAIRS));
        assert!(raw.get(48..60).is_some_and(|r| r.iter().all(|b| *b == 0)));
        assert_eq!(CalibRecord::decode(&raw), Ok(rec));
        let Some((zero, dir)) = rec.enc_align() else {
            panic!("valid alignment");
        };
        assert_eq!(zero.to_bits(), rec.enc_mech_zero_bits);
        assert_eq!(dir, -1);

        let bad_dirs = [0i8, 2, -2, i8::MIN, i8::MAX];
        for dir in bad_dirs {
            let bad = CalibRecord {
                enc_dir: dir,
                ..rec
            };
            let raw = field_raw(&bad);
            assert_eq!(CalibRecord::decode(&raw), Err(CalibError::EncAlign));
        }
        let bad_zeros = [
            f32::NAN,
            f32::INFINITY,
            f32::NEG_INFINITY,
            -0.000_001,
            core::f32::consts::TAU,
            core::f32::consts::TAU + 0.001,
            1.0e30,
            f32::from_bits(0x8000_0000),
        ];
        for zero in bad_zeros {
            let bad = CalibRecord {
                enc_mech_zero_bits: zero.to_bits(),
                ..rec
            };
            let raw = field_raw(&bad);
            assert_eq!(CalibRecord::decode(&raw), Err(CalibError::EncAlign));
        }
        for pp in [0u8, 1, 13, 15, 28, 255] {
            let bad = CalibRecord {
                enc_pole_pairs: pp,
                ..rec
            };
            let raw = field_raw(&bad);
            assert_eq!(CalibRecord::decode(&raw), Err(CalibError::EncAlign));
        }
        for at in 48..60 {
            let mut raw = raw;
            if let Some(cell) = raw.get_mut(at) {
                *cell = 1;
            }
            reseal(&mut raw);
            assert_eq!(CalibRecord::decode(&raw), Err(CalibError::EncAlign));
        }
        for (bits, ok) in [
            (0x0000_0000u32, true),
            (0x8000_0000u32, false),
            ((core::f32::consts::TAU - 1.0e-5).to_bits(), true),
            (core::f32::consts::TAU.to_bits(), false),
        ] {
            let r = CalibRecord {
                enc_mech_zero_bits: bits,
                ..rec
            };
            assert_eq!(CalibRecord::decode(&r.encode()).is_ok(), ok);
        }
        assert!(is_valid_enc_align(0.0f32.to_bits(), 1, ENC_POLE_PAIRS));
        assert!(!is_valid_enc_align(0x8000_0000, 1, ENC_POLE_PAIRS));
        let mut raw = rec.encode();
        raw[60] ^= 1;
        assert_eq!(CalibRecord::decode(&raw), Err(CalibError::Crc));
    }
    #[test]
    fn window_returns_median_and_rejects_bad_samples() {
        assert_eq!(
            window(OFFSET_WINDOW_SAMPLES, |_| [2036, 2040, 2042]).finish(),
            Ok([-12, -8, -6])
        );
        assert_eq!(
            window(OFFSET_MIN_SAMPLES - 1, |_| [2040; 3]).finish(),
            Err(OffsetFault::BadWindow)
        );
        let mut gated = OffsetWindow::new();
        for _ in 0..OFFSET_WINDOW_SAMPLES {
            let mut sample = input([2040; 3]);
            sample.n_sleep_high = false;
            gated.push(sample);
        }
        assert_eq!(gated.samples(), 0);
        assert_eq!(gated.finish(), Err(OffsetFault::BadWindow));
        assert_eq!(
            window(OFFSET_WINDOW_SAMPLES, |k| {
                [if k % 5 == 0 { 2048 } else { 2040 }, 2040, 2040]
            })
            .finish(),
            Err(OffsetFault::BadWindow)
        );
        assert_eq!(
            window(OFFSET_WINDOW_SAMPLES, |_| [1990, 2040, 2040]).finish(),
            Err(OffsetFault::OutOfRange)
        );
    }
    #[test]
    fn settle_and_state_mismatch_helpers() {
        assert!(window_settled([-12, -8, -6], [-13, -8, -6]));
        assert!(!window_settled([-12, -8, -6], [-15, -8, -6]));
        assert!(state_mismatch([-5, 0, 0], [-5, 0, 1]));
        assert!(!state_mismatch([-12, -8, -6], [-5, 0, 1]));
    }
    #[test]
    fn dual_window_never_settles_on_first_window() {
        let mut settler = DualWindowSettler::new();
        let w1 = [-12, -8, -6];
        assert_eq!(settler.step(w1), None);
        let w2 = [-13, -8, -5];
        assert_eq!(settler.step(w2), Some(w2));
        let mut settler = DualWindowSettler::new();
        let w2 = [-20, -8, -6];
        let w3 = [-20, -7, -6];
        assert_eq!(settler.step(w1), None);
        assert_eq!(settler.step(w2), None);
        assert_eq!(settler.step(w3), Some(w3));
        settler.reset();
        assert_eq!(settler.step(w3), None);
    }
    #[test]
    fn pick_prefers_higher_seq_and_is_deterministic_on_tie() {
        let a = sample(3);
        let b = sample(4);
        assert_eq!(pick(Some(a), Some(b)), Some(b));
        assert_eq!(pick(Some(b), Some(a)), Some(b));
        assert_eq!(pick(Some(a), Some(a)), Some(a));
        assert_eq!(pick(None, Some(a)), Some(a));
        assert_eq!(pick(Some(b), None), Some(b));
        assert_eq!(pick(None, None), None);
    }
    #[test]
    fn prop_record_roundtrip_and_single_bit_flips_10k() {
        let mut rng = PropRng::new(0x00CA_11B0_0001);
        for _ in 0..10_000 {
            let rec = record(&mut rng);
            assert_eq!(CalibRecord::decode(&rec.encode()), Ok(rec));
        }
        for _ in 0..32 {
            let rec = record(&mut rng);
            let raw = rec.encode();
            assert_eq!(CalibRecord::decode(&raw), Ok(rec));
            for byte in 0..CALIB_RECORD_BYTES {
                for bit in 0..8 {
                    let mut bad = raw;
                    let Some(cell) = bad.get_mut(byte) else {
                        panic!("record byte out of range");
                    };
                    *cell ^= 1 << bit;
                    assert!(CalibRecord::decode(&bad).is_err());
                }
            }
        }
    }
    #[test]
    fn prop_dual_slot_selection_10k() {
        let mut rng = PropRng::new(0x00CA_11B0_0002);
        let uid = [rng.u32(), rng.u32(), rng.u32()];
        let foreign = [rng.u32(), rng.u32(), rng.u32()];
        let (mut both_valid, mut corrupted) = (0usize, 0usize);
        for _ in 0..10_000 {
            let mut rec_a = record(&mut rng);
            rec_a.board_uid = uid;
            let mut rec_b = record(&mut rng);
            rec_b.board_uid = uid;
            let mut raw_a = rec_a.encode();
            let mut raw_b = rec_b.encode();
            match rng.next_u64() % 6 {
                0 => rng.corrupt(&mut raw_a),
                1 => {
                    raw_a = CalibRecord {
                        board_uid: foreign,
                        ..rec_a
                    }
                    .encode()
                }
                2 => rng.corrupt(&mut raw_a),
                _ => {}
            }
            match rng.next_u64() % 6 {
                0 => rng.corrupt(&mut raw_b),
                1 => {
                    raw_b = CalibRecord {
                        board_uid: foreign,
                        ..rec_b
                    }
                    .encode()
                }
                3 => rng.corrupt(&mut raw_b),
                _ => {}
            }
            let slot_a = CalibRecord::decode(&raw_a)
                .ok()
                .filter(|rec| rec.board_uid == uid);
            let slot_b = CalibRecord::decode(&raw_b)
                .ok()
                .filter(|rec| rec.board_uid == uid);
            if CalibRecord::decode(&raw_a).is_err() || CalibRecord::decode(&raw_b).is_err() {
                corrupted += 1;
            }
            let picked = pick(slot_a, slot_b);
            match (slot_a, slot_b) {
                (None, None) => assert!(picked.is_none()),
                (Some(a), None) => assert_eq!(picked, Some(a)),
                (None, Some(b)) => assert_eq!(picked, Some(b)),
                (Some(a), Some(b)) => {
                    both_valid += 1;
                    assert_eq!(picked, Some(if b.seq > a.seq { b } else { a }));
                    assert_eq!(picked.map(|rec| rec.board_uid), Some(uid));
                }
            }
        }
        assert!(both_valid > 100, "both-valid coverage: {both_valid}");
        assert!(corrupted > 100, "corrupt-slot coverage: {corrupted}");
    }
}
