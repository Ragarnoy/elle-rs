//! Minimal ULog reader: formats, info entries, subscriptions, data and dropout
//! records, which is all the firmware writes (`crates/elle-ulog`). Every other
//! record type is skipped.

use std::collections::HashMap;

use anyhow::{Context, Result, bail};

const MAGIC: [u8; 7] = [0x55, 0x4c, 0x6f, 0x67, 0x01, 0x12, 0x35];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    U8,
    I8,
    U16,
    I16,
    U32,
    I32,
    U64,
    I64,
    F32,
    F64,
}

impl Kind {
    fn parse(t: &str) -> Result<Self> {
        Ok(match t {
            "uint8_t" | "bool" | "char" => Self::U8,
            "int8_t" => Self::I8,
            "uint16_t" => Self::U16,
            "int16_t" => Self::I16,
            "uint32_t" => Self::U32,
            "int32_t" => Self::I32,
            "uint64_t" => Self::U64,
            "int64_t" => Self::I64,
            "float" => Self::F32,
            "double" => Self::F64,
            _ => bail!("unsupported ULog field type {t}"),
        })
    }

    const fn size(self) -> usize {
        match self {
            Self::U8 | Self::I8 => 1,
            Self::U16 | Self::I16 => 2,
            Self::U32 | Self::I32 | Self::F32 => 4,
            Self::U64 | Self::I64 | Self::F64 => 8,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Field {
    kind: Kind,
    offset: usize,
    count: usize,
}

/// One message type's layout.
#[derive(Clone, Debug, Default)]
pub struct Format {
    fields: HashMap<String, Field>,
    size: usize,
}

impl Format {
    fn parse(body: &str) -> Result<(String, Self)> {
        let (name, rest) = body.split_once(':').context("format without ':'")?;
        let mut f = Self::default();
        for decl in rest.split(';').filter(|d| !d.is_empty()) {
            let (ty, field) = decl.split_once(' ').context("field without a name")?;
            let (base, count) = match ty.split_once('[') {
                Some((b, n)) => (b, n.trim_end_matches(']').parse()?),
                None => (ty, 1),
            };
            let kind = Kind::parse(base)?;
            f.fields.insert(
                field.to_string(),
                Field {
                    kind,
                    offset: f.size,
                    count,
                },
            );
            f.size += kind.size() * count;
        }
        Ok((name.to_string(), f))
    }
}

/// Records of one message type (payloads without the message id).
#[derive(Clone, Debug)]
pub struct Series {
    format: Format,
    pub records: Vec<Vec<u8>>,
    /// Each record's position among the file's data and dropout records.
    pub order: Vec<u64>,
}

impl Series {
    fn field(&self, name: &str, kind: Kind) -> Field {
        let f = *self
            .format
            .fields
            .get(name)
            .unwrap_or_else(|| panic!("no field {name}"));
        assert_eq!(f.kind, kind, "field {name} has another type");
        f
    }

    fn bytes<'a>(&self, rec: &'a [u8], f: Field, i: usize) -> &'a [u8] {
        let at = f.offset + i * f.kind.size();
        &rec[at..at + f.kind.size()]
    }

    #[must_use]
    pub fn u64(&self, rec: &[u8], name: &str) -> u64 {
        let f = self.field(name, Kind::U64);
        u64::from_le_bytes(self.bytes(rec, f, 0).try_into().unwrap())
    }

    #[must_use]
    pub fn u32(&self, rec: &[u8], name: &str) -> u32 {
        let f = self.field(name, Kind::U32);
        u32::from_le_bytes(self.bytes(rec, f, 0).try_into().unwrap())
    }

    #[must_use]
    pub fn i16(&self, rec: &[u8], name: &str) -> i16 {
        let f = self.field(name, Kind::I16);
        i16::from_le_bytes(self.bytes(rec, f, 0).try_into().unwrap())
    }

    #[must_use]
    pub fn u8(&self, rec: &[u8], name: &str) -> u8 {
        self.bytes(rec, self.field(name, Kind::U8), 0)[0]
    }

    #[must_use]
    pub fn f32(&self, rec: &[u8], name: &str) -> f32 {
        self.f32s::<1>(rec, name)[0]
    }

    #[must_use]
    pub fn f32s<const N: usize>(&self, rec: &[u8], name: &str) -> [f32; N] {
        let f = self.field(name, Kind::F32);
        assert_eq!(f.count, N, "field {name} has {} elements", f.count);
        std::array::from_fn(|i| f32::from_le_bytes(self.bytes(rec, f, i).try_into().unwrap()))
    }

    /// A `uint8_t[N]` field.
    #[must_use]
    pub fn blob<'a>(&self, rec: &'a [u8], name: &str) -> &'a [u8] {
        let f = self.field(name, Kind::U8);
        &rec[f.offset..f.offset + f.count]
    }

    #[must_use]
    pub fn has(&self, name: &str) -> bool {
        self.format.fields.contains_key(name)
    }
}

/// A parsed log: message name → its records, plus the dropouts the writer noted.
#[derive(Debug, Default)]
pub struct ULog {
    pub series: HashMap<String, Series>,
    /// Info entries: the key as written ("int32_t elle_mag_axes_deg") → value.
    pub info: HashMap<String, Vec<u8>>,
    /// Dropout records: milliseconds lost in each.
    pub dropouts: Vec<u16>,
    /// Each dropout's and damaged stretch's position among the file's data and
    /// dropout records (the same count as [`Series::order`]): the records
    /// after it were produced after the loss.
    pub dropout_order: Vec<u64>,
    /// Damaged stretches skipped inside the file: the writer drops a whole
    /// batch, cut anywhere in a record, when an SD write fails.
    pub damaged: usize,
    /// The file ended inside a record (common after a power cut).
    pub truncated: bool,
}

/// The record starting at `at`: its type and body, if it ends inside the file.
fn record_at(data: &[u8], at: usize) -> Option<(u8, &[u8])> {
    let head = data.get(at..at + 3)?;
    let size = usize::from(u16::from_le_bytes([head[0], head[1]]));
    Some((head[2], data.get(at + 3..at + 3 + size)?))
}

impl ULog {
    pub fn parse(data: &[u8]) -> Result<Self> {
        if data.len() < 16 || data[..7] != MAGIC {
            bail!("not a ULog file");
        }
        let mut formats: HashMap<String, Format> = HashMap::new();
        let mut ids: HashMap<u16, String> = HashMap::new();
        let mut log = Self::default();
        let mut at = 16;
        let mut order: u64 = 0;
        // The data section: where the last record started, and its series if
        // it was a data record. `None` in the definitions before it.
        let mut last: Option<(usize, Option<String>)> = None;
        while at + 3 <= data.len() {
            let record = record_at(data, at);
            if let Some((start, name)) = &last
                && !record.is_some_and(|(kind, body)| log.plausible(&formats, &ids, kind, body))
            {
                // Damage, or the file's end. The record before may already
                // hold bytes from after the damage: look for the next data
                // record from inside it, and drop it if there is one.
                let next = (start + 1..data.len()).find(|&i| {
                    record_at(data, i)
                        .is_some_and(|(kind, body)| kind == b'D' && log.is_data(&ids, body))
                });
                let Some(next) = next else {
                    log.truncated = true;
                    break;
                };
                if let Some(s) = name.as_ref().and_then(|n| log.series.get_mut(n)) {
                    s.records.pop();
                    s.order.pop();
                }
                log.damaged += 1;
                log.dropout_order.push(order);
                order += 1;
                at = next;
                last = Some((next, None));
                continue;
            }
            let Some((kind, body)) = record else {
                log.truncated = true;
                break;
            };
            let start = at;
            if kind == b'D' || last.is_some() {
                last = Some((start, None));
            }
            at += 3 + body.len();
            match kind {
                b'F' => {
                    let (name, f) = Format::parse(std::str::from_utf8(body)?)?;
                    formats.insert(name, f);
                }
                b'I' if body.first().is_some_and(|&n| body.len() > usize::from(n)) => {
                    let (key, value) = body[1..].split_at(usize::from(body[0]));
                    let key = String::from_utf8_lossy(key).into_owned();
                    log.info.insert(key, value.to_vec());
                }
                b'A' if body.len() >= 3 => {
                    let id = u16::from_le_bytes([body[1], body[2]]);
                    let name = std::str::from_utf8(&body[3..])?.to_string();
                    let format = formats
                        .get(&name)
                        .with_context(|| format!("subscription to unknown {name}"))?
                        .clone();
                    log.series.entry(name.clone()).or_insert(Series {
                        format,
                        records: Vec::new(),
                        order: Vec::new(),
                    });
                    ids.insert(id, name);
                }
                b'D' if body.len() >= 2 => {
                    let id = u16::from_le_bytes([body[0], body[1]]);
                    if let Some(name) = ids.get(&id)
                        && let Some(s) = log.series.get_mut(name)
                        && body.len() - 2 >= s.format.size
                    {
                        s.records.push(body[2..].to_vec());
                        s.order.push(order);
                        last = Some((start, Some(name.clone())));
                    }
                    order += 1;
                }
                b'O' if body.len() >= 2 => {
                    log.dropouts.push(u16::from_le_bytes([body[0], body[1]]));
                    log.dropout_order.push(order);
                    order += 1;
                }
                _ => {}
            }
        }
        Ok(log)
    }

    /// A data record's body: a known id and its format's size.
    fn is_data(&self, ids: &HashMap<u16, String>, body: &[u8]) -> bool {
        body.len() >= 2
            && ids
                .get(&u16::from_le_bytes([body[0], body[1]]))
                .and_then(|n| self.series.get(n))
                .is_some_and(|s| body.len() - 2 == s.format.size)
    }

    /// Whether a record of the data section can be one the writer wrote.
    fn plausible(
        &self,
        formats: &HashMap<String, Format>,
        ids: &HashMap<u16, String>,
        kind: u8,
        body: &[u8],
    ) -> bool {
        let text = |b| std::str::from_utf8(b).ok();
        match kind {
            b'D' => self.is_data(ids, body),
            b'F' => text(body).is_some_and(|t| Format::parse(t).is_ok()),
            b'A' => body
                .get(3..)
                .and_then(text)
                .is_some_and(|n| formats.contains_key(n)),
            b'O' => body.len() == 2,
            _ => b"BIMPQRLCS".contains(&kind),
        }
    }

    #[must_use]
    pub fn get(&self, name: &str) -> Option<&Series> {
        self.series.get(name)
    }

    /// The log's `sys_name` info entry.
    #[must_use]
    pub fn sys_name(&self) -> Option<&str> {
        std::str::from_utf8(self.info.get("char[] sys_name")?).ok()
    }

    /// The mag axis alignment the log's mag was fed with, degrees (proposal
    /// 0010); `None` in logs from before it, which were fed at 0°.
    #[must_use]
    pub fn mag_axes_deg(&self) -> Option<i32> {
        let v = self.info.get("int32_t elle_mag_axes_deg")?;
        Some(i32::from_le_bytes(v.as_slice().try_into().ok()?))
    }
}
