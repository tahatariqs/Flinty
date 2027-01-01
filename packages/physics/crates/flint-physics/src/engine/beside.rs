//! What is kept beside each body or collider, found by its handle.

use super::arena::Index;

/// A `T` beside some of an arena's values, in an array by their slots: found
/// without hashing, in no more room than the slots need. A hash map has a
/// third to four fifths of its room empty, which a large `T` makes a lot of.
#[derive(Debug)]
pub(crate) struct Beside<T> {
    slots: Vec<Option<(u32, T)>>,
}

impl<T> Default for Beside<T> {
    fn default() -> Self {
        Self { slots: Vec::new() }
    }
}

impl<T> Beside<T> {
    pub(crate) fn make_room(&mut self, more: usize) {
        make_room(&mut self.slots, more);
    }

    /// Keep `value` beside what `at` names, in place of what was there.
    pub(crate) fn insert(&mut self, at: Index, value: T) {
        let slot = at.slot as usize;
        while self.slots.len() <= slot {
            push_by_half(&mut self.slots, None);
        }
        self.slots[slot] = Some((at.generation, value));
    }

    pub(crate) fn get(&self, at: Index) -> Option<&T> {
        match self.slots.get(at.slot as usize)? {
            Some((generation, value)) if *generation == at.generation => Some(value),
            _ => None,
        }
    }

    pub(crate) fn get_mut(&mut self, at: Index) -> Option<&mut T> {
        match self.slots.get_mut(at.slot as usize)? {
            Some((generation, value)) if *generation == at.generation => Some(value),
            _ => None,
        }
    }

    pub(crate) fn remove(&mut self, at: Index) {
        if self.get(at).is_some() {
            self.slots[at.slot as usize] = None;
        }
    }

    pub(crate) fn clear(&mut self) {
        self.slots.clear();
    }

    #[cfg(test)]
    pub(crate) fn len(&self) -> usize {
        self.slots.iter().flatten().count()
    }
}

/// Push onto an array as long as the scene is big: it grows by half, where a
/// `Vec` doubles, and so holds less it doesn't use.
pub(crate) fn push_by_half<T>(array: &mut Vec<T>, item: T) {
    if array.len() == array.capacity() {
        array.reserve_exact((array.len() / 2).max(8));
    }
    array.push(item);
}

/// Exactly the room for `more`, which come at once: a scene's first bodies.
/// Nothing for a few, which would each make an array as long as the scene
/// move to one barely longer.
pub(crate) fn make_room<T>(array: &mut Vec<T>, more: usize) {
    if more > array.len() / 2 + 8 {
        array.reserve_exact(more);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(slot: u32, generation: u32) -> Index {
        Index { slot, generation }
    }

    #[test]
    fn a_value_is_found_by_the_handle_it_was_kept_for_alone() {
        let mut beside = Beside::default();
        beside.insert(at(3, 1), "third");
        assert_eq!(beside.get(at(3, 1)), Some(&"third"));
        assert_eq!(beside.get(at(3, 2)), None, "the slot's next use");
        assert_eq!(beside.get(at(2, 1)), None);
        assert_eq!(beside.get(at(9, 1)), None);

        beside.insert(at(3, 2), "after it");
        beside.remove(at(3, 1));
        assert_eq!(
            beside.get(at(3, 2)),
            Some(&"after it"),
            "an old handle removes nothing"
        );
        beside.remove(at(3, 2));
        assert_eq!(beside.len(), 0);
    }
}
