//! Slots that are reused, each use under its own generation: what a handle
//! names is the value it was made for or nothing, never a later one that
//! took its place.

use super::beside::{make_room, push_by_half};

/// A slot and the use of it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub(crate) struct Index {
    pub(crate) slot: u32,
    pub(crate) generation: u32,
}

impl Index {
    /// As Box3D carries it beside a shape or a body.
    pub(crate) fn to_bits(self) -> u64 {
        ((self.generation as u64) << 32) | self.slot as u64
    }

    pub(crate) fn from_bits(bits: u64) -> Self {
        Self {
            slot: bits as u32,
            generation: (bits >> 32) as u32,
        }
    }
}

#[derive(Clone, Debug)]
struct Slot<T> {
    value: Option<T>,
    generation: u32,
}

#[derive(Clone, Debug)]
pub(crate) struct Arena<T> {
    slots: Vec<Slot<T>>,
    free: Vec<u32>,
}

impl<T> Default for Arena<T> {
    fn default() -> Self {
        Self {
            slots: Vec::new(),
            free: Vec::new(),
        }
    }
}

impl<T> Arena<T> {
    pub(crate) fn make_room(&mut self, more: usize) {
        make_room(&mut self.slots, more.saturating_sub(self.free.len()));
    }

    pub(crate) fn len(&self) -> usize {
        self.slots.len() - self.free.len()
    }

    pub(crate) fn insert(&mut self, value: T) -> Index {
        if let Some(slot) = self.free.pop() {
            let s = &mut self.slots[slot as usize];
            s.value = Some(value);
            return Index {
                slot,
                generation: s.generation,
            };
        }
        push_by_half(
            &mut self.slots,
            Slot {
                value: Some(value),
                generation: 1,
            },
        );
        Index {
            slot: self.slots.len() as u32 - 1,
            generation: 1,
        }
    }

    pub(crate) fn remove(&mut self, at: Index) -> Option<T> {
        let s = self.slots.get_mut(at.slot as usize)?;
        if s.generation != at.generation {
            return None;
        }
        let value = s.value.take()?;
        s.generation = s.generation.wrapping_add(1);
        self.free.push(at.slot);
        Some(value)
    }

    pub(crate) fn get(&self, at: Index) -> Option<&T> {
        let s = self.slots.get(at.slot as usize)?;
        (s.generation == at.generation)
            .then_some(s.value.as_ref())
            .flatten()
    }

    pub(crate) fn get_mut(&mut self, at: Index) -> Option<&mut T> {
        let s = self.slots.get_mut(at.slot as usize)?;
        (s.generation == at.generation)
            .then_some(s.value.as_mut())
            .flatten()
    }

    pub(crate) fn iter(&self) -> impl Iterator<Item = (Index, &T)> {
        self.slots.iter().enumerate().filter_map(|(i, s)| {
            let at = Index {
                slot: i as u32,
                generation: s.generation,
            };
            s.value.as_ref().map(|v| (at, v))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_handle_never_finds_what_took_its_slot() {
        let mut a = Arena::default();
        let first = a.insert("first");
        assert_eq!(a.remove(first), Some("first"));
        let second = a.insert("second");
        assert_eq!(second.slot, first.slot, "the slot is used again");
        assert_eq!(a.get(first), None);
        assert_eq!(a.get(second), Some(&"second"));
        assert_eq!(a.remove(first), None);
        assert_eq!(a.len(), 1);
        assert_eq!(Index::from_bits(second.to_bits()), second);
    }
}
