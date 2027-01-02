// SPDX-License-Identifier: GPL-2.0-only
//
// V3D addresses in one client's address space (G2 step 2, redox-rpi#668):
// first fit over the freed ranges, else from the top. A freed range is
// merged with its neighbours and given back to the top when it ends there,
// so freed ranges do not pile up (redox-rpi Test 600: 3 -> 23 ranges).

/// Bytes per V3D MMU page.
pub const PAGE: usize = 4096;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VaSpace {
    /// Free ranges (address, pages), sorted by address, never touching.
    free: Vec<(u32, usize)>,
    /// The lowest address not handed out yet.
    next: u32,
    /// The end of the space.
    end: u32,
}

fn range_end((va, pages): (u32, usize)) -> u32 {
    va + (pages * PAGE) as u32
}

impl VaSpace {
    /// The addresses from `start` to `end`, all free.
    pub fn new(start: u32, end: u32) -> VaSpace {
        VaSpace { free: Vec::new(), next: start, end }
    }

    /// `pages` pages: the first freed range that fits, else from the top.
    /// None when the space is full.
    pub fn alloc(&mut self, pages: usize) -> Option<u32> {
        if let Some(i) = self.free.iter().position(|&(_, n)| n >= pages) {
            let (va, n) = self.free[i];
            if n == pages {
                self.free.remove(i);
            } else {
                self.free[i] = (va + (pages * PAGE) as u32, n - pages);
            }
            return Some(va);
        }
        let va = self.next;
        let end = va.checked_add(u32::try_from(pages * PAGE).ok()?)?;
        if end > self.end {
            return None;
        }
        self.next = end;
        Some(va)
    }

    /// Gives a range back: sorted in, merged with its neighbours, and
    /// handed back to the top when it ends there.
    pub fn release(&mut self, va: u32, pages: usize) {
        let free = &mut self.free;
        let i = free.partition_point(|&(v, _)| v < va);
        free.insert(i, (va, pages));
        if i + 1 < free.len() && range_end(free[i]) == free[i + 1].0 {
            free[i].1 += free[i + 1].1;
            free.remove(i + 1);
        }
        if i > 0 && range_end(free[i - 1]) == free[i].0 {
            free[i - 1].1 += free[i].1;
            free.remove(i);
        }
        if let Some(&last) = free.last()
            && range_end(last) == self.next
        {
            self.next = last.0;
            free.pop();
        }
    }

    /// The freed ranges below the top, for statistics.
    pub fn free_ranges(&self) -> &[(u32, usize)] {
        &self.free
    }

    /// The lowest address not handed out yet.
    pub fn top(&self) -> u32 {
        self.next
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const START: u32 = 0x10_0000;
    const P: u32 = PAGE as u32;

    #[test]
    fn from_the_top_until_full() {
        let mut s = VaSpace::new(START, START + 4 * P);
        assert_eq!(s.alloc(1), Some(START));
        assert_eq!(s.alloc(2), Some(START + P));
        assert_eq!(s.alloc(2), None);
        assert_eq!(s.alloc(1), Some(START + 3 * P));
        assert_eq!(s.alloc(1), None);
    }

    #[test]
    fn first_fit_and_split() {
        let mut s = VaSpace::new(START, START + 100 * P);
        let a = s.alloc(4).unwrap();
        let _b = s.alloc(1).unwrap();
        s.release(a, 4);
        assert_eq!(s.free_ranges(), &[(a, 4)]);
        assert_eq!(s.alloc(1), Some(a));
        assert_eq!(s.free_ranges(), &[(a + P, 3)]);
        assert_eq!(s.alloc(3), Some(a + P));
        assert!(s.free_ranges().is_empty());
    }

    #[test]
    fn merges_with_both_neighbours() {
        let mut s = VaSpace::new(START, START + 100 * P);
        let v: Vec<u32> = (0..4).map(|_| s.alloc(1).unwrap()).collect();
        s.release(v[0], 1);
        s.release(v[2], 1);
        assert_eq!(s.free_ranges().len(), 2);
        s.release(v[1], 1);
        assert_eq!(s.free_ranges(), &[(v[0], 3)]);
    }

    #[test]
    fn a_range_at_the_top_goes_back_to_the_top() {
        let mut s = VaSpace::new(START, START + 100 * P);
        let a = s.alloc(2).unwrap();
        let b = s.alloc(3).unwrap();
        s.release(b, 3);
        assert_eq!(s.top(), b);
        assert!(s.free_ranges().is_empty());
        s.release(a, 2);
        assert_eq!(s.top(), START);
        assert!(s.free_ranges().is_empty());
    }

    #[test]
    fn freed_ranges_do_not_pile_up() {
        // As in redox-rpi Test 600: many BOs of mixed sizes made and freed
        // in a different order. Everything freed leaves an empty space.
        let mut s = VaSpace::new(START, 0x4000_0000);
        let mut live = Vec::new();
        for round in 0..50usize {
            for k in 0..8usize {
                let pages = 1 + (round * 7 + k * 3) % 13;
                live.push((s.alloc(pages).unwrap(), pages));
            }
            // Free every other one, oldest first.
            let mut i = 0;
            live.retain(|&(va, pages)| {
                i += 1;
                if i % 2 == 0 {
                    s.release(va, pages);
                    false
                } else {
                    true
                }
            });
        }
        for (va, pages) in live.drain(..).rev() {
            s.release(va, pages);
        }
        assert!(s.free_ranges().is_empty());
        assert_eq!(s.top(), START);
    }

    #[test]
    fn too_large_is_refused() {
        let mut s = VaSpace::new(START, 0x4000_0000);
        assert_eq!(s.alloc(usize::MAX / PAGE), None);
        assert_eq!(s.top(), START);
    }
}
