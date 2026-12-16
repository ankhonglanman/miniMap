//! 4-ary reusable min-heap optimized for CPU cache locality and zero hot-loop allocations.

#[derive(Debug, Clone)]
pub struct QuaternaryMinHeap {
    data: Vec<(i64, u32)>,
}

impl QuaternaryMinHeap {
    /// Create a heap with pre-reserved node capacity.
    pub fn with_capacity(cap: usize) -> Self {
        Self {
            data: Vec::with_capacity(cap),
        }
    }

    /// Clear entries while retaining allocated backing memory.
    #[inline]
    pub fn clear(&mut self) {
        self.data.clear();
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.data.len()
    }

    #[inline]
    pub fn peek_key(&self) -> Option<i64> {
        self.data.first().map(|&(k, _)| k)
    }

    /// Push a `(key, node)` pair onto the 4-ary min-heap.
    #[inline]
    pub fn push(&mut self, key: i64, node: u32) {
        let mut idx = self.data.len();
        self.data.push((key, node));
        while idx > 0 {
            let parent = (idx - 1) >> 2;
            if key < self.data[parent].0 {
                self.data[idx] = self.data[parent];
                idx = parent;
            } else {
                break;
            }
        }
        self.data[idx] = (key, node);
    }

    /// Pop the `(key, node)` pair with minimum `key`.
    #[inline]
    pub fn pop(&mut self) -> Option<(i64, u32)> {
        let len = self.data.len();
        if len == 0 {
            return None;
        }
        let min_item = self.data[0];
        let last = self.data.pop().unwrap();
        let new_len = len - 1;
        if new_len > 0 {
            let mut idx = 0;
            loop {
                let first_child = (idx << 2) + 1;
                if first_child >= new_len {
                    break;
                }
                let end_child = (first_child + 4).min(new_len);
                let mut best_child = first_child;
                let mut best_key = self.data[first_child].0;
                for c in (first_child + 1)..end_child {
                    let k = self.data[c].0;
                    if k < best_key {
                        best_key = k;
                        best_child = c;
                    }
                }
                if best_key < last.0 {
                    self.data[idx] = self.data[best_child];
                    idx = best_child;
                } else {
                    break;
                }
            }
            self.data[idx] = last;
        }
        Some(min_item)
    }
}

#[cfg(test)]
mod tests {
    use super::QuaternaryMinHeap;

    #[test]
    fn heap_pops_in_ascending_order() {
        let mut h = QuaternaryMinHeap::with_capacity(32);
        let inputs = [42, 7, 19, 1, 99, 7, 0, -5, 13, 28, 3, 18, 2];
        for (i, &k) in inputs.iter().enumerate() {
            h.push(k, i as u32);
        }
        let mut popped = Vec::new();
        while let Some((k, _)) = h.pop() {
            popped.push(k);
        }
        let mut expected = inputs.to_vec();
        expected.sort_unstable();
        assert_eq!(popped, expected);
    }
}
