//! The Part 21 parser is scx's ([`scx_p21`]); this reads with the kernel's progress watch.

pub use scx_p21::{Exchange, Instance, Param, Record};

use std::sync::atomic::{AtomicUsize, Ordering};

struct Watched(Option<std::sync::Arc<dyn crate::watch::Watch>>);

impl scx_p21::Progress for Watched {
    fn stop(&self) -> bool {
        self.0.as_ref().is_some_and(|w| w.cancelled())
    }
    fn read(&self, done: usize, total: usize) {
        if let Some(w) = &self.0 {
            w.progress("reading", done, total);
        }
    }
}

/// The largest STEP text [`parse`] reads, in bytes; `solidcraft_io::limits` keeps it at the
/// STEP limit in force (Preferences › General › Largest file to open, or `--max-file-size`), so
/// the parser reads every file the size check let through (#13329).
static MAX_BYTES: AtomicUsize = AtomicUsize::new(scx_p21::parse::MAX_BYTES);

/// Read STEP texts of up to `bytes` from now on (never less than the parser's default).
pub fn set_max_bytes(bytes: usize) {
    MAX_BYTES.store(bytes.max(scx_p21::parse::MAX_BYTES), Ordering::Relaxed);
}

/// The largest STEP text [`parse`] reads now.
pub fn max_bytes() -> usize {
    MAX_BYTES.load(Ordering::Relaxed)
}

/// [`scx_p21::parse_with`] under the current [`crate::watch`], up to [`max_bytes`], with what
/// the parse passed over. It doesn't check the memory: a valid file is never refused, on opening
/// or when an import reads its text again on a rebuild. Opening and inserting a file ask
/// [`check_memory`] first, to warn when it may need more than there is (#15588).
pub fn parse(text: &str) -> Result<scx_p21::Parsed, String> {
    let watch = Watched(crate::watch::current());
    let parsed = scx_p21::parse_with(text, scx_p21::Limits::for_bytes(max_bytes()), &watch).map_err(|e| e.to_string())?;
    // The parser reports at checkpoints, not at its end: the whole text is read, so a watcher's
    // count ends at its total rather than short of it until the next stage begins.
    if let Some(w) = &watch.0 {
        w.progress("reading", text.len(), text.len());
    }
    Ok(parsed)
}

/// Whether reading a STEP text of `len` bytes fits in [`memory_to_spare`]: the memory it would
/// need and what there is when it doesn't (#15588).
pub fn check_memory(len: usize) -> Result<(), scx_p21::P21Error> {
    scx_p21::check_memory(len, memory_to_spare())
}

/// The memory a STEP import may take: half of the machine's memory (of a container's limit when
/// that is lower): a large file opens without a warning on a machine that can hold it, and on
/// one that can't it opens with a warning naming the memory it needs. Half of the total, not of what the system reports
/// available: that leaves out the caches and compressed memory the system hands back when asked
/// (on a 32 GB Mac it read about 10 GB, and half of it refused a 200 MB file that opens there
/// with 5.5 GB). With no reading of the machine's memory, and in the browser, there is no such
/// limit: the parser's counts still apply.
pub fn memory_to_spare() -> usize {
    if let Some(bytes) = SPARE.with(std::cell::Cell::get) {
        return bytes;
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        let Ok(mut system) = sysinfo::System::new() else {
            return usize::MAX;
        };
        system.refresh_memory_specifics(sysinfo::MemoryRefreshKind::nothing().with_ram());
        share_of(system.total_memory(), system.cgroup_limits().map(|c| c.total_memory))
    }
    #[cfg(target_arch = "wasm32")]
    {
        usize::MAX
    }
}

thread_local! {
    /// [`with_memory_to_spare`]'s figure on this thread.
    static SPARE: std::cell::Cell<Option<usize>> = const { std::cell::Cell::new(None) };
}

/// Run `f` as if the machine could spare `bytes` for a STEP import, on this thread only: a test
/// of what happens to a file too large for the memory, without a file that large.
pub fn with_memory_to_spare<R>(bytes: usize, f: impl FnOnce() -> R) -> R {
    struct Restore(Option<usize>);
    impl Drop for Restore {
        fn drop(&mut self) {
            SPARE.with(|s| s.set(self.0));
        }
    }
    let _restore = Restore(SPARE.with(|s| s.replace(Some(bytes))));
    f()
}

/// Half of `total`, or of a container's limit when that is lower; no limit when the machine
/// reports no memory at all.
fn share_of(total: u64, container: Option<u64>) -> usize {
    let memory = total.min(container.unwrap_or(u64::MAX));
    if memory == 0 {
        return usize::MAX;
    }
    usize::try_from(memory / 2).unwrap_or(usize::MAX)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_import_may_take_half_the_machine_s_memory() {
        const GB: u64 = 1 << 30;
        assert_eq!(share_of(32 * GB, None), 16 << 30);
        // A container's lower limit is what counts; a higher one changes nothing.
        assert_eq!(share_of(32 * GB, Some(4 * GB)), 2 << 30);
        assert_eq!(share_of(32 * GB, Some(64 * GB)), 16 << 30);
        // A machine that reports nothing sets no limit.
        assert_eq!(share_of(0, None), usize::MAX);
        assert!(memory_to_spare() > 0);
    }

    /// #15588: a file whose reading would take more than the machine can spare is named with
    /// the memory it needs before it is read; the reporter's 350 MB files read on their 32 GB
    /// machine, and a file at the 512 MB size limit does too. The parse itself never checks, so a
    /// file opened with the warning reads again on a rebuild.
    #[test]
    fn a_step_file_too_large_for_the_memory_is_named_before_it_is_read() {
        let text = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\nENDSEC;\nEND-ISO-10303-21;\n";
        assert!(check_memory(text.len()).is_ok());
        let spare = memory_to_spare();
        let len = spare / scx_p21::parse::PEAK_PER_BYTE + 1;
        match check_memory(len) {
            // A machine that reports no memory sets no limit.
            Ok(()) => assert_eq!(spare, usize::MAX),
            Err(scx_p21::P21Error::Exhausted(scx_p21::Limit::NeedsMemory { needed, available })) => {
                assert_eq!((needed, available), (len * scx_p21::parse::PEAK_PER_BYTE, spare));
            }
            Err(other) => panic!("{other}"),
        }
        assert!(parse(text).is_ok());
        let machine = share_of(32 << 30, None);
        for mb in [350usize, 512] {
            assert!((mb << 20) * scx_p21::parse::PEAK_PER_BYTE <= machine, "{mb} MB");
        }
    }
}
