//! Bounded single-producer/single-consumer byte ring. No mutexes, allocation or blocking
//! in try_push/try_pop. Release of the index publishes the preceding relaxed slot stores.
//! Blocking I/O and idle-thread parking remain outside this application queue.
use forge_core::MAX_LIVE_PACKET_BYTES as N;
use std::sync::{
    atomic::{
        AtomicBool, AtomicU64, AtomicUsize,
        Ordering::{Acquire, Relaxed, Release},
    },
    Arc, OnceLock,
};
use std::thread::{self, Thread};
const CAP: usize = 128;
struct Slot {
    len: AtomicUsize,
    words: [AtomicU64; N / 8],
}
struct Inner {
    slots: Box<[Slot]>,
    read: AtomicUsize,
    write: AtomicUsize,
    closed: AtomicBool,
    waiter: OnceLock<Thread>,
}
pub(super) struct Sender(Arc<Inner>);
pub(super) struct Receiver(Arc<Inner>);
pub(super) fn ring() -> (Sender, Receiver) {
    let inner = Arc::new(Inner {
        slots: (0..CAP)
            .map(|_| Slot {
                len: AtomicUsize::new(0),
                words: std::array::from_fn(|_| AtomicU64::new(0)),
            })
            .collect(),
        read: AtomicUsize::new(0),
        write: AtomicUsize::new(0),
        closed: AtomicBool::new(false),
        waiter: OnceLock::new(),
    });
    (Sender(inner.clone()), Receiver(inner))
}
impl Sender {
    pub(super) fn try_push(&mut self, b: &[u8]) -> bool {
        let q = &self.0;
        let w = q.write.load(Relaxed);
        if b.len() > N
            || b.is_empty()
            || q.closed.load(Acquire)
            || w.wrapping_sub(q.read.load(Acquire)) >= CAP
        {
            return false;
        }
        let slot = &q.slots[w % CAP];
        slot.len.store(b.len(), Relaxed);
        for (word, src) in slot.words.iter().zip(b.chunks(8)) {
            let mut a = [0; 8];
            a[..src.len()].copy_from_slice(src);
            word.store(u64::from_le_bytes(a), Relaxed);
        }
        q.write.store(w.wrapping_add(1), Release);
        true
    }
    pub(super) fn wake(&self) {
        if let Some(t) = self.0.waiter.get() {
            t.unpark()
        }
    }
}
impl Drop for Sender {
    fn drop(&mut self) {
        self.0.closed.store(true, Release);
        self.wake()
    }
}
impl Drop for Receiver {
    fn drop(&mut self) {
        self.0.closed.store(true, Release)
    }
}
impl Receiver {
    pub(super) fn try_pop(&mut self, b: &mut [u8; N]) -> Option<usize> {
        let q = &self.0;
        let r = q.read.load(Relaxed);
        if r == q.write.load(Acquire) {
            return None;
        }
        let slot = &q.slots[r % CAP];
        let n = slot.len.load(Relaxed);
        for (dest, word) in b[..n].chunks_mut(8).zip(slot.words.iter()) {
            dest.copy_from_slice(&word.load(Relaxed).to_le_bytes()[..dest.len()]);
        }
        q.read.store(r.wrapping_add(1), Release);
        Some(n)
    }
    pub(super) fn closed(&self) -> bool {
        self.0.closed.load(Acquire)
    }
    pub(super) fn wait(&mut self, b: &mut [u8; N]) -> Option<usize> {
        self.0.waiter.get_or_init(thread::current);
        loop {
            if let Some(n) = self.try_pop(b) {
                return Some(n);
            }
            if self.closed() {
                return self.try_pop(b);
            }
            thread::park_timeout(std::time::Duration::from_millis(100));
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bounded_fifo_no_loss_on_overflow() {
        let (mut tx, mut rx) = ring();
        let mut b = [0; N];
        for j in 0..4 {
            for i in 0..CAP {
                assert!(tx.try_push(&[j, i as u8, 42]))
            }
            assert!(!tx.try_push(&[0]));
            assert!(!tx.try_push(&[1; N + 1]));
            for i in 0..CAP {
                assert_eq!(rx.try_pop(&mut b), Some(3));
                assert_eq!(b[..3], [j, i as u8, 42])
            }
        }
        assert!(tx.try_push(&[211; N]));
        drop(tx);
        assert_eq!(rx.wait(&mut b), Some(N));
        assert_eq!(b, [211; N]);
        assert_eq!(rx.wait(&mut b), None);
    }
    #[test]
    fn concurrent_ring_reuse() {
        let (mut tx, mut rx) = ring();
        let writer = thread::spawn(move || {
            for n in 0..10000u64 {
                while !tx.try_push(&n.to_ne_bytes()) {
                    thread::yield_now()
                }
                tx.wake();
            }
        });
        let mut b = [0; N];
        for n in 0..10000u64 {
            assert_eq!(rx.wait(&mut b), Some(8));
            assert_eq!(b[..8], n.to_ne_bytes())
        }
        writer.join().unwrap();
        assert!(rx.closed())
    }
}
