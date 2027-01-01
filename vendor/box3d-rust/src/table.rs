// Port of box3d-cpp-reference/src/table.h and src/table.c
//
// An open-addressing hash set of u64 keys, which stores the key alone and
// treats 0 as empty, as Box2D does. C's Box3D keeps the hash beside it, which
// doubles the table; here it is worked out again on grow and on deletion repair
// (Flint). Linear probing for lookup; backward-shift deletion to keep probe
// chains tight.
//
// `b3CountSetBits` is defined in table.c in C but lives on `BitSet` in this port.
//
// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

use crate::constants::{CHILD_MASK, SHAPE_MASK, SHAPE_POWER};
use crate::core::round_up_power_of2;

/// Build a symmetric key from a pair of shape indices and a child index.
/// (b3ShapePairKey)
///
/// The smaller shape index goes in the high bits so `(a, b, c)` and `(b, a, c)`
/// map to the same key. Layout: `[shape_lo : 22][shape_hi : 22][child : 20]`.
pub fn shape_pair_key(s1: i32, s2: i32, c: i32) -> u64 {
    if s1 < s2 {
        ((SHAPE_MASK & s1 as u64) << (64 - SHAPE_POWER))
            | ((SHAPE_MASK & s2 as u64) << (64 - 2 * SHAPE_POWER))
            | (CHILD_MASK & c as u64)
    } else {
        ((SHAPE_MASK & s2 as u64) << (64 - SHAPE_POWER))
            | ((SHAPE_MASK & s1 as u64) << (64 - 2 * SHAPE_POWER))
            | (CHILD_MASK & c as u64)
    }
}

/// An open-addressing hash set of non-zero u64 keys. (b3HashSet)
#[derive(Debug, Clone, Default)]
pub struct HashSet {
    /// Backing slots; `keys.len()` is the capacity. A slot of 0 is empty.
    pub(crate) keys: Vec<u64>,
    pub(crate) count: u32,
}

// I need a good hash because the keys are built from pairs of increasing integers.
// A simple hash like hash = (integer1 XOR integer2) has many collisions.
// https://lemire.me/blog/2018/08/15/fast-strongly-universal-64-bit-hashing-everywhere/
// https://preshing.com/20130107/this-hash-set-is-faster-than-a-judy-array/
// todo try: https://www.jandrewrogers.com/2019/02/12/fast-perfect-hashing/
// todo try:
// https://probablydance.com/2018/06/16/fibonacci-hashing-the-optimization-that-the-world-forgot-or-a-better-alternative-to-integer-modulo/
/// Murmur hash finalizer truncated to u32. (table.h: b3KeyHash)
#[inline]
pub fn key_hash(key: u64) -> u32 {
    let mut h = key;
    h ^= h >> 33;
    h = h.wrapping_mul(0xff51afd7ed558ccd);
    h ^= h >> 33;
    h = h.wrapping_mul(0xc4ceb9fe1a85ec53);
    h ^= h >> 33;
    h as u32
}

impl HashSet {
    /// Create a set with at least `capacity` slots, rounded up to a power of two
    /// (minimum 16). (b3CreateSet)
    pub fn new(capacity: i32) -> HashSet {
        // Capacity must be a power of 2
        let capacity = if capacity > 16 {
            round_up_power_of2(capacity)
        } else {
            16
        };

        HashSet {
            keys: vec![0; capacity as usize],
            count: 0,
        }
    }

    /// Release the storage. (b3DestroySet)
    pub fn destroy(&mut self) {
        self.keys = Vec::new();
        self.count = 0;
    }

    /// Remove all keys, keeping capacity. (b3ClearSet)
    pub fn clear(&mut self) {
        self.count = 0;
        self.keys.fill(0);
    }

    /// Number of keys in the set.
    pub fn count(&self) -> i32 {
        self.count as i32
    }

    /// Number of allocated slots.
    pub fn capacity(&self) -> i32 {
        self.keys.len() as i32
    }

    /// Byte size of the backing storage. (b3GetHashSetBytes)
    pub fn bytes(&self) -> i32 {
        self.keys.len() as i32 * core::mem::size_of::<u64>() as i32
    }

    fn cap(&self) -> u32 {
        self.keys.len() as u32
    }

    // Find the slot holding `key`, or the first empty slot on its probe chain.
    fn find_slot(&self, key: u64, hash: u32) -> usize {
        let capacity = self.cap();
        let mut index = hash & (capacity - 1);
        while self.keys[index as usize] != 0 && self.keys[index as usize] != key {
            index = (index + 1) & (capacity - 1);
        }
        index as usize
    }

    fn add_key_have_capacity(&mut self, key: u64, hash: u32) {
        let index = self.find_slot(key, hash);
        debug_assert!(self.keys[index] == 0);
        self.keys[index] = key;
        self.count += 1;
    }

    fn grow_table(&mut self) {
        let old_keys = core::mem::take(&mut self.keys);

        self.count = 0;
        // Capacity must be a power of 2
        self.keys = vec![0; 2 * old_keys.len()];

        // Transfer the keys into the new array
        for key in old_keys {
            if key != 0 {
                self.add_key_have_capacity(key, key_hash(key));
            }
        }
    }

    /// True if `key` is present. (b3ContainsKey)
    pub fn contains_key(&self, key: u64) -> bool {
        // key of zero is a sentinel
        debug_assert!(key != 0);
        let hash = key_hash(key);
        let index = self.find_slot(key, hash);
        self.keys[index] == key
    }

    /// True if `key` is present. The caller already has the hash, which lets a batch
    /// prefetch the slots before probing them. (b3ContainsHashedKey)
    pub fn contains_hashed_key(&self, key: u64, hash: u32) -> bool {
        debug_assert!(key != 0);
        debug_assert!(hash == key_hash(key));
        let index = self.find_slot(key, hash);
        self.keys[index] == key
    }

    /// Add `key`. Returns true if it was already present. (b3AddKey)
    pub fn add_key(&mut self, key: u64) -> bool {
        // key of zero is a sentinel
        debug_assert!(key != 0);

        let hash = key_hash(key);
        debug_assert!(hash != 0);

        let index = self.find_slot(key, hash);
        if self.keys[index] != 0 {
            // Already in set
            debug_assert!(self.keys[index] == key);
            return true;
        }

        if 2 * self.count >= self.cap() {
            self.grow_table();
        }

        self.add_key_have_capacity(key, hash);
        false
    }

    /// Remove `key`. Returns true if it was found. (b3RemoveKey)
    // See https://en.wikipedia.org/wiki/Open_addressing
    pub fn remove_key(&mut self, key: u64) -> bool {
        let hash = key_hash(key);
        let mut i = self.find_slot(key, hash);
        if self.keys[i] == 0 {
            // Not in set
            return false;
        }

        // Mark item i as unoccupied
        self.keys[i] = 0;

        debug_assert!(self.count > 0);
        self.count -= 1;

        // Attempt to fill item i
        let capacity = self.cap() as usize;
        let mut j = i;
        loop {
            j = (j + 1) & (capacity - 1);
            if self.keys[j] == 0 {
                break;
            }

            // k is the first item for the hash of j
            let k = (key_hash(self.keys[j]) as usize) & (capacity - 1);

            // determine if k lies cyclically in (i,j]
            // i <= j: | i..k..j |
            // i > j: |.k..j  i....| or |....j     i..k.|
            if i <= j {
                if i < k && k <= j {
                    continue;
                }
            } else if i < k || k <= j {
                continue;
            }

            // Move j into i
            self.keys[i] = self.keys[j];

            // Mark item j as unoccupied
            self.keys[j] = 0;

            i = j;
        }

        true
    }
}
