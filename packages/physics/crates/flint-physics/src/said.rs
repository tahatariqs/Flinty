//! A component's fields as written, kept small: enough to tell whether one
//! was written differently since, and nothing else.

use std::hash::{Hash, Hasher};
use toml::Value;

/// What a field said, or that it said nothing, in 64 bits. Two that are equal
/// were written the same; a `toml::Value` is 32 bytes, and a string's text
/// besides. (Two that differ come out equal one time in 2^64.)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Said(u64);

impl Said {
    pub(crate) fn of(value: Option<&Value>) -> Self {
        Self::all([value])
    }

    /// Several fields at once, for what is set again when any of them moved.
    pub(crate) fn all<'a>(values: impl IntoIterator<Item = Option<&'a Value>>) -> Self {
        let mut hash = std::collections::hash_map::DefaultHasher::new();
        for value in values {
            match value {
                None => 0u8.hash(&mut hash),
                Some(value) => add(value, &mut hash),
            }
        }
        Self(hash.finish())
    }
}

fn add(value: &Value, hash: &mut impl Hasher) {
    std::mem::discriminant(value).hash(hash);
    match value {
        Value::String(text) => text.hash(hash),
        Value::Integer(n) => n.hash(hash),
        Value::Float(n) => n.to_bits().hash(hash),
        Value::Boolean(b) => b.hash(hash),
        Value::Datetime(at) => at.to_string().hash(hash),
        Value::Array(items) => {
            items.len().hash(hash);
            items.iter().for_each(|item| add(item, hash));
        }
        Value::Table(table) => {
            table.len().hash(hash);
            for (key, item) in table {
                key.hash(hash);
                add(item, hash);
            }
        }
    }
}
