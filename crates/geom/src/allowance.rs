//! A bound on the work of one operation, counted, not clocked, so that an
//! operation that would run for minutes (a search that tries again and
//! again, each try dear) ends in a refusal instead, at the same point on
//! every machine and every run.
//!
//! **What is counted.** Work units, charged on the thread that does the
//! work: one per evaluation of a freeform surface or curve (a point, or a
//! point and its derivatives: half a microsecond or so), one per split of
//! a Bézier patch, and for arithmetic on control nets and polynomials (the
//! normal net of a patch, the forms of the offset's regularity proof) as
//! many as the multiplications it does over [`ARITHMETIC_PER_UNIT`].
//! Evaluations are what almost all freeform work is made of, so the count
//! follows the time within a small factor whatever the operation (one to
//! three million units a second in release, measured on the fuzz findings
//! and the dearest tests, 2026-10-17); a charge is a thread-local add, a
//! nanosecond. Analytic surfaces are not counted: what is dear about them
//! is bounded by their own caps.
//!
//! **What a bound's end means.** A loop that stops returns an error; it
//! never says "nothing found". A check written to let a body through when
//! it cannot tell (a point it cannot classify) may say nothing when its
//! work was cut short, so an operation that holds such checks to a bound
//! does not believe a try during which the bound was reached, whatever it
//! gave (`craft3d_kernel::offset_face`).
//!
//! **What is bounded.** Nothing, until an operation asks for a bound with
//! [`within`]: for as long as the closure runs, the work this thread does
//! may grow by at most that many units (a bound inside another ends at the
//! sooner of the two). The work does not stop by itself: the loops of the
//! operation that can run long ask [`exhausted`] at each pass, and, when
//! it is, stop and refuse, saying so. A loop that asks charges a unit for
//! the pass ([`pass`]), so even a loop whose passes evaluate nothing ends.
//!
//! **Determinism.** The count is the work of this thread. Work handed to
//! other threads is not counted while it runs there and nothing there asks
//! for the bound; a pool that runs work on several threads adds what each
//! did to the thread that waits for it when they are joined ([`charge`]
//! with the [`spent`] of each), so the total after the pool is the same
//! whatever the number of threads and however the work was shared out,
//! and an operation's outcome under a bound does not depend on them.
//!
//! **Caches.** A cache whose hit skips counted work would make the count
//! depend on what ran before. A cache that speeds up a counted search
//! keeps what the miss cost ([`measured`]) and charges it on a hit (the
//! projections a surface remembers, the meshes of faces kept); one whose
//! making is not counted ([`uncounted`]) is charged by its size once per
//! operation ([`once`]); the memos of a patch tree are kept per operation
//! under a bound ([`scope`]). Held by the tests that count the same
//! operation on fresh bodies cold, warm and after others.
//!
//! **What is bounded.** On the count: the face operations' search
//! (`craft3d_kernel::offset_face`), the plate's tries, a STEP body read
//! and the self-check (`craft3d_tess`). On the ledger (below): what enters
//! `craft3d_kernel`'s budget of held trees (booleans, interference, the
//! classification of points). Not blends, sweeps, lofts, delete face or
//! pattern joins: they set no bound, and what polls for one does nothing
//! outside it.
//!
//! **The ledger** ([`asked`]). Beside the count, each thread keeps what its
//! operations asked for: every unit charged, and what the count leaves out
//! ([`replay`]): the work a cache answers from memory where finding it is
//! counted only when the cache is missed (the memos of a patch tree,
//! shared by every operation and thread), and arithmetic the count does
//! not price (the normal net of a rational patch). What a cache keeps with
//! an answer is what finding it asked, measured through the regions where
//! the count or the ledger does not grow ([`costs_of`]). So the ledger of
//! an operation is a function of what it asks alone, the same whatever was
//! kept before, by whom, after which operations, and on however many
//! threads, also outside a bound
//! (where the count is not: `craft3d_kernel`'s section meets pairs ahead
//! on helper threads that fill those memos). A bound on the ledger
//! ([`asked_within`]) opens no scope: the operation's caches, its helpers
//! and its count stay what they are without it, and only [`exhausted`]
//! says when it is reached (or that the work was called off,
//! [`stopping_when`]). The operations of `craft3d_kernel` that enter
//! through its budget of held trees (the boolean, interference, and the
//! classification of points) are held to it.
//!
//! **Work done ahead** ([`journaled`], 2026-12-14). What an operation is
//! charged, and so everything decided from its ledger, is what doing its
//! work in its own order on its own thread charges, whatever other
//! threads did for it and when. Work done before its place (the outlines
//! `craft3d_kernel`'s section makes for its helpers) is charged neither
//! when it is done nor by its cost alone: it is written down (a journal of
//! what it charged plainly and of every question it asked of the
//! operation's marks) and put in where the work would have been done,
//! asking those questions again of the marks as they are there; where it
//! does not fit under the bound there, it is done again in its place.
//! And an answer a cache kept whose making asks for the bound (a march)
//! is taken only where making it would fit ([`fits`]): past that the
//! making would have been cut short. Until then the ledger of a boolean
//! refused before its end grew by the outlines of the pairs its helpers
//! could run ahead, as many as the pool had threads free: the same
//! boolean was refused at a bound in other words with the pool free and
//! held (the nineteenth review's dome).

use std::cell::Cell;

/// Multiplications of arithmetic on nets and polynomials charged as one
/// unit (about the time of one freeform evaluation).
pub const ARITHMETIC_PER_UNIT: u64 = 256;

thread_local! {
    /// Units this thread has done since it started.
    static SPENT: Cell<u64> = const { Cell::new(0) };
    /// The count at which the innermost bound on this thread ends.
    static LIMIT: Cell<u64> = const { Cell::new(u64::MAX) };
    /// The ledger of this thread since it started ([`asked`]).
    static ASKED: Cell<u64> = const { Cell::new(0) };
    /// The ledger at which the innermost bound on it ends
    /// ([`asked_within`]).
    static ASKED_LIMIT: Cell<u64> = const { Cell::new(u64::MAX) };
    /// How many regions this thread is in where the ledger does not grow
    /// ([`unasked`]).
    static UNASKED: Cell<u32> = const { Cell::new(0) };
    /// What calls off the work this thread does for someone else
    /// ([`stopping_when`]).
    static STOP: std::cell::RefCell<Option<std::sync::Arc<std::sync::atomic::AtomicBool>>> =
        const { std::cell::RefCell::new(None) };
    /// What the operation under the outermost bound on the ledger asked
    /// for already ([`asked_first_time`]); `None` outside one.
    // Asked whether it holds a thing, never walked: its order is no part
    // of any result.
    static ASKED_ONCE: std::cell::RefCell<Option<AskedOnce>> =
        const { std::cell::RefCell::new(None) };
    /// How many [`uncounted`] regions this thread is in: none counts.
    static FROZEN: Cell<u32> = const { Cell::new(0) };
    /// The outermost bound in force on this thread, by a number no other
    /// bound of this thread had ([`scope`]).
    static SCOPE: Cell<Option<u64>> = const { Cell::new(None) };
    /// The number the next outermost bound gets.
    static SCOPES: Cell<u64> = const { Cell::new(0) };
    /// What [`once`] charged under the outermost bound in force: its
    /// number and the things charged.
    // Asked whether it holds a thing, never walked: its order is no part
    // of any result.
    /// What to call when the outermost bound ends ([`at_scope_end`]).
    static SCOPE_ENDS: std::cell::RefCell<Vec<fn()>> = const { std::cell::RefCell::new(Vec::new()) };
    static ONCE: std::cell::RefCell<(u64, std::collections::HashSet<u64>)> =
        std::cell::RefCell::new((0, std::collections::HashSet::new()));
    /// The journal this thread keeps of work done ahead of its place
    /// ([`journaled`]); `None` outside one.
    static JOURNAL: std::cell::RefCell<Option<Journaling>> = const { std::cell::RefCell::new(None) };
}

/// Charges `units` for the thing numbered `thing` (a tree of a surface, a
/// numeric intersection, a body checked: what a cache keeps) the first
/// time the operation under the outermost bound in force asks for it, and
/// not again within that operation: what making it once takes, whether it
/// was made then or found made. Outside a bound, every time.
pub fn once(thing: u64, units: u64) {
    if first_time(thing) {
        charge(units);
    }
}

/// [`once`], and in the ledger what making the thing asked beyond its
/// count (`asked`, at least `units`: [`costs_of`]) at the operation's first
/// question for it ([`asked_first_time`]). In a journal ([`journaled`])
/// it is written down as asked, to be asked again where the journal is
/// put in the ledger.
pub fn once_asked(thing: u64, units: u64, asked: u64) {
    let open = Open::now();
    let first = first_time(thing);
    if asked_first_time(thing) {
        if first {
            charge(units);
        } else {
            replay(units);
        }
        replay(asked.saturating_sub(units));
    } else if first {
        unasked(|| charge(units));
    }
    open.close(Entry::Once {
        thing,
        units,
        asked,
    });
}

/// Whether the operation under the outermost bound in force asks for the
/// thing numbered `thing` for the first time, which it is then marked as
/// having done ([`once`]). Outside a bound, always. Inside an uncounted
/// region nothing is charged, so nothing is marked either: the first
/// counted question for it still pays.
pub fn first_time(thing: u64) -> bool {
    if FROZEN.try_with(Cell::get).unwrap_or(0) > 0 {
        return true;
    }
    let Some(scope) = scope() else {
        return true;
    };
    ONCE.try_with(|once| {
        let Ok(mut once) = once.try_borrow_mut() else {
            return false;
        };
        if once.0 != scope {
            *once = (scope, std::collections::HashSet::new());
        }
        once.1.insert(thing)
    })
    .unwrap_or(false)
}

/// Has `end` called when the outermost bound in force on this thread
/// ends (once, however often it is asked for): for what an operation
/// keeps for itself in a thread-local of another crate (the memos of
/// `craft3d_kernel`'s patch trees), let go with it.
pub fn at_scope_end(end: fn()) {
    if scope().is_none() {
        return;
    }
    let _ = SCOPE_ENDS.try_with(|ends| {
        if let Ok(mut ends) = ends.try_borrow_mut()
            && !ends.iter().any(|e| std::ptr::fn_addr_eq(*e, end))
        {
            ends.push(end);
        }
    });
}

/// FNV-1a of `text`: the same number for the same text on every run, for
/// [`once`].
pub fn number_of(text: &str) -> u64 {
    text.bytes().fold(0xcbf2_9ce4_8422_2325_u64, |h, b| {
        (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
    })
}

/// The outermost bound in force on this thread, if any, as a number no
/// other bound on this thread had: what an operation under a bound
/// remembers for itself (answers a cache would share with every operation)
/// is kept under it, so that whether a question is answered from memory
/// depends on what the operation asked before, not on what ran before it.
pub fn scope() -> Option<u64> {
    SCOPE.try_with(Cell::get).ok().flatten()
}

/// Adds `units` to this thread's work (and to its ledger, [`asked`]).
#[inline]
pub fn charge(units: u64) {
    if FROZEN.try_with(Cell::get).unwrap_or(0) > 0 {
        return;
    }
    let _ = SPENT.try_with(|spent| spent.set(spent.get().saturating_add(units)));
    if UNASKED.try_with(Cell::get).unwrap_or(0) == 0 {
        let _ = ASKED.try_with(|asked| asked.set(asked.get().saturating_add(units)));
    }
}

/// Adds `units` to this thread's ledger alone ([`asked`]): what a cache
/// answered from memory, or arithmetic the count does not price. Not
/// inside an [`uncounted`] region.
#[inline]
pub fn replay(units: u64) {
    if FROZEN.try_with(Cell::get).unwrap_or(0) > 0 || UNASKED.try_with(Cell::get).unwrap_or(0) > 0 {
        return;
    }
    let _ = ASKED.try_with(|asked| asked.set(asked.get().saturating_add(units)));
}

/// Runs `work` with the ledger left as it is ([`asked`]; the count is
/// charged as ever): for a question the operation under the bound on the
/// ledger asked already and paid for in the ledger then, worked out again
/// because the cache that held its answer let go of it.
pub fn unasked<R>(work: impl FnOnce() -> R) -> R {
    struct Thaw;
    impl Drop for Thaw {
        fn drop(&mut self) {
            let _ = UNASKED.try_with(|u| u.set(u.get().saturating_sub(1)));
        }
    }
    let _ = UNASKED.try_with(|u| u.set(u.get().saturating_add(1)));
    let _thaw = Thaw;
    work()
}

/// What the operation under the outermost bound on the ledger asked for
/// already, by group ([`asked_first_time_in`]).
type AskedOnce = std::collections::HashMap<u64, Things, Mixed>;

/// The things of one group the operation asked for ([`AskedOnce`]).
type Things = std::collections::HashSet<u64, Mixed>;

/// Hashes a number that is a hash already (a thing's or a group's number,
/// FNV-1a of what it stands for) as itself: asked about once per question
/// to a memo, on the hot path of a boolean, where the default hasher's
/// rounds cost more than the question answered from memory.
type Mixed = std::hash::BuildHasherDefault<AsIs>;

/// The hasher of [`Mixed`]: the number itself (a `u64` only).
#[derive(Default)]
struct AsIs(u64);

impl std::hash::Hasher for AsIs {
    fn finish(&self) -> u64 {
        self.0
    }

    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0 ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
        }
    }

    fn write_u64(&mut self, n: u64) {
        self.0 = n;
    }
}

/// Whether the operation under the outermost bound on the ledger
/// ([`asked_within`]) asks for the thing numbered `thing` (a question to a
/// cache, a tree) for the first time, which it is then marked as having
/// done; outside such a bound, always ([`asked_first_time_in`]).
pub fn asked_first_time(thing: u64) -> bool {
    asked_first_time_in(0, thing, usize::MAX)
}

/// [`asked_first_time`] among the things of `group`, of which the
/// operation remembers at most `most`: past that it forgets all of the
/// group's and starts again. What a cache answers from memory is put in
/// the ledger at an operation's first question for it, as a memo of the
/// operation's own of `most` answers would answer it (the cache's own
/// size: a memo of a patch tree forgets all its answers when full), and
/// a question asked again while that memo would still hold it is free,
/// whoever answers it and whatever the shared cache kept. So the ledger
/// is a function of the questions the operation asks, in their order, as
/// the count is under a bound (`scope`); and work done again where a
/// memo of that size would have forgotten is in it. Inside an
/// [`uncounted`] region nothing is marked.
pub fn asked_first_time_in(group: u64, thing: u64, most: usize) -> bool {
    if FROZEN.try_with(Cell::get).unwrap_or(0) > 0 {
        return true;
    }
    ASKED_ONCE
        .try_with(|once| match once.try_borrow_mut() {
            Ok(mut once) => once.as_mut().is_none_or(|groups| {
                let set = groups.entry(group).or_default();
                if set.len() >= most && !set.contains(&thing) {
                    set.clear();
                }
                set.insert(thing)
            }),
            Err(_) => true,
        })
        .unwrap_or(true)
}

/// A question to a cache whose answers an operation pays for once
/// ([`asked_first_time_in`] of `group`, `thing`, `most`): `answer` is told
/// whether the operation asks it for the first time, charges as it should
/// and gives back the answer with what the question costs asked first and
/// asked again (each the count and the ledger it adds). In a journal
/// ([`journaled`]) the question is written down with both, so that where
/// the journal is put in the ledger it is asked again of the operation's
/// own marks ([`Journal::charge`]).
pub fn question<V>(
    group: u64,
    thing: u64,
    most: usize,
    answer: impl FnOnce(bool) -> (V, (u64, u64), (u64, u64)),
) -> V {
    let open = Open::now();
    let (found, first, again) = answer(asked_first_time_in(group, thing, most));
    open.close(Entry::Question {
        group,
        thing,
        most,
        first,
        again,
    });
    found
}

/// Whether work that adds `units` to the count and `more_asked` to the
/// ledger ends below the bounds in force on this thread (and is not called off,
/// [`stopping_when`]): then nothing that asks for a bound while it is done
/// ([`exhausted`]) is told one is reached. What a region holds back is not
/// added ([`uncounted`], [`unasked`]). For a cache whose making asks for
/// the bound (a march): an answer found made is taken only where making
/// it would fit, for past that the making would have been cut short where
/// the bound was reached.
pub fn fits(units: u64, more_asked: u64) -> bool {
    let frozen = FROZEN.try_with(Cell::get).unwrap_or(0) > 0;
    let held_back = UNASKED.try_with(Cell::get).unwrap_or(0) > 0;
    let units = if frozen { 0 } else { units };
    let more_asked = if frozen || held_back { 0 } else { more_asked };
    let below = |now: u64, more: u64, limit: u64| {
        limit == u64::MAX || now.checked_add(more).is_some_and(|end| end < limit)
    };
    !stopped()
        && below(
            spent(),
            units,
            LIMIT.try_with(Cell::get).unwrap_or(u64::MAX),
        )
        && below(
            asked(),
            more_asked,
            ASKED_LIMIT.try_with(Cell::get).unwrap_or(u64::MAX),
        )
}

/// What work done ahead of its place asked of the count and the ledger
/// ([`journaled`]), in order, for the thread that would have done it to
/// put in them where it would have ([`Journal::charge`]).
#[derive(Clone, Debug, Default)]
pub struct Journal {
    entries: Vec<Entry>,
    /// More was asked than a journal keeps ([`JOURNAL_MOST`]), or the
    /// work opened marks of its own: it is not put in, the work is done
    /// again in its place ([`Journal::fits`]).
    overflowed: bool,
}

/// The most entries a journal keeps: past that it is given up, so that
/// what work done ahead holds is bounded.
const JOURNAL_MOST: usize = 1 << 16;

/// One thing a [`Journal`] holds.
#[derive(Clone, Copy, Debug)]
enum Entry {
    /// Work charged as it was done: to the count and to the ledger.
    Plain { count: u64, asked: u64 },
    /// A question paid for once per operation ([`question`]): what it adds
    /// to the count and the ledger asked first, and asked again.
    Question {
        group: u64,
        thing: u64,
        most: usize,
        first: (u64, u64),
        again: (u64, u64),
    },
    /// A thing asked for with [`once_asked`].
    Once { thing: u64, units: u64, asked: u64 },
    /// Something of the caller's own written down ([`journal_event`]).
    Event { kind: u64, a: u64, b: u64 },
}

/// A journal being kept ([`journaled`]).
struct Journaling {
    entries: Vec<Entry>,
    /// More was asked than a journal keeps, or the work opened marks of
    /// its own ([`asked_within`]): it is given up.
    overflowed: bool,
    /// The count and the ledger where the last entry ends: what grows past
    /// them was charged plainly.
    mark: (u64, u64),
    /// How many questions are open ([`Open`]): what a question asks inside
    /// another is that one's.
    depth: u32,
}

impl Journaling {
    /// What was charged plainly since the last entry, written down.
    fn plain_until(&mut self, now: (u64, u64)) {
        let count = now.0.saturating_sub(self.mark.0);
        let asked = now.1.saturating_sub(self.mark.1);
        if count > 0 || asked > 0 {
            self.push(Entry::Plain { count, asked });
        }
        self.mark = now;
    }

    /// Never to be put in: the work is done again in its place.
    fn give_up(&mut self) {
        self.overflowed = true;
        self.entries = Vec::new();
    }

    /// Writes `entry` down, while the journal keeps any more.
    fn push(&mut self, entry: Entry) {
        if self.entries.len() >= JOURNAL_MOST {
            self.give_up();
        }
        if !self.overflowed {
            self.entries.push(entry);
        }
    }
}

/// A question opened in a journal being kept ([`question`],
/// [`once_asked`]): what was charged plainly before it is written down,
/// and what the question itself charges is not (it is written down as the
/// question). Outside a journal, nothing.
struct Open {
    /// Open in a journal, outermost (written down when closed).
    outermost: bool,
    /// Open in a journal at all (its depth to be lowered when closed).
    inside: bool,
    /// Asked in an [`uncounted`] region: it charges and marks nothing, and
    /// nothing is written down.
    frozen: bool,
    /// Asked in an [`unasked`] region: it marks, and charges the count
    /// alone, and is written down so.
    unasked: bool,
}

impl Open {
    fn now() -> Open {
        const OUTSIDE: Open = Open {
            outermost: false,
            inside: false,
            frozen: false,
            unasked: false,
        };
        JOURNAL
            .try_with(|journal| {
                let Ok(mut journal) = journal.try_borrow_mut() else {
                    return OUTSIDE;
                };
                let Some(journal) = journal.as_mut() else {
                    return OUTSIDE;
                };
                let outermost = journal.depth == 0;
                journal.depth = journal.depth.saturating_add(1);
                if outermost {
                    journal.plain_until((spent(), asked()));
                } else {
                    // A question asked while another is answered: written
                    // into that one, it would not be asked of the
                    // operation's marks where the journal is put in, and
                    // charged again there. Given up.
                    journal.give_up();
                }
                Open {
                    outermost,
                    inside: true,
                    frozen: FROZEN.try_with(Cell::get).unwrap_or(0) > 0,
                    unasked: UNASKED.try_with(Cell::get).unwrap_or(0) > 0,
                }
            })
            .unwrap_or(OUTSIDE)
    }

    fn close(self, entry: Entry) {
        if !self.inside {
            return;
        }
        // In an unasked region the ledger is not charged: the count alone,
        // and the marks, as there.
        let entry = match entry {
            _ if !self.unasked => entry,
            Entry::Question {
                group,
                thing,
                most,
                first,
                again,
            } => Entry::Question {
                group,
                thing,
                most,
                first: (first.0, 0),
                again: (again.0, 0),
            },
            Entry::Once { thing, units, .. } => Entry::Question {
                group: 0,
                thing,
                most: usize::MAX,
                first: (units, 0),
                again: (units, 0),
            },
            other => other,
        };
        let now = (spent(), asked());
        let _ = JOURNAL.try_with(|journal| {
            if let Ok(mut journal) = journal.try_borrow_mut()
                && let Some(journal) = journal.as_mut()
            {
                journal.depth = journal.depth.saturating_sub(1);
                if self.outermost {
                    if !self.frozen {
                        journal.push(entry);
                    }
                    journal.mark = now;
                }
            }
        });
    }
}

/// Runs `work` as work done ahead of the place where this thread would
/// have done it (a face's outline made for helpers before the section
/// reaches it: `craft3d_kernel`'s section), and gives back what it
/// returned with its journal: what it asked of the count and the ledger,
/// in order, put in neither now ([`Journal::charge`] puts them where the
/// work would have been done).
///
/// **Exact.** Inside, the work runs as it would: the count and the ledger
/// grow from where they are (what it measures of them is right, and the
/// bounds in force read them), and a question paid for once per operation
/// is asked of marks of its own, fresh, so that it is written down as
/// asked first or again within the work alone, with what it costs either
/// way ([`question`], [`once_asked`]). Afterwards the count, the ledger
/// and the operation's marks are as they were. Put in later, the journal
/// adds what was charged plainly as it was and asks each question again,
/// in order, of the operation's marks as they are then: what doing the
/// work there would have added, mark for mark. The work's own reading of
/// the bounds is the same as there where the journal fits there
/// ([`Journal::fits`]: [`Journal::most`], at least what the work added
/// either way, ends below them): the counters only grow between, so no
/// reading inside the work found a bound reached, and none would there.
/// Where it does not fit, the work is to be done again in its place. What
/// the caller keeps of its own beside the ledger (a budget of held trees)
/// it writes down with [`journal_event`] and asks again in order when it
/// is put in. A journal that would hold more than [`JOURNAL_MOST`]
/// entries, whose work opens a bound of its own ([`asked_within`],
/// [`within`]: reached there, it may not be where the journal is put in)
/// or asks a question while it answers another ([`question`] inside
/// [`question`] or [`once_asked`]: the inner one would not be asked of the
/// operation's marks where the journal is put in), is given up: it never
/// fits, and the work is done again in its place (the review of
/// 2026-12-14, J1 and J2; neither happens in today's work).
///
/// Outside an ordinary region (inside an [`uncounted`] or [`unasked`]
/// one, or under a bound on the count, [`within`], whose marks are the
/// count's own) nothing is written down: the work is charged where it is
/// done, and the journal is empty.
pub fn journaled<R>(work: impl FnOnce() -> R) -> (R, Journal) {
    let held_back = FROZEN.try_with(Cell::get).unwrap_or(0) > 0
        || UNASKED.try_with(Cell::get).unwrap_or(0) > 0
        || scope().is_some();
    if held_back {
        return (work(), Journal::default());
    }
    /// What a journal set aside, put back however the work ends.
    struct Back {
        spent: u64,
        asked: u64,
        marks: Option<AskedOnce>,
        journal: Option<Journaling>,
    }
    impl Drop for Back {
        fn drop(&mut self) {
            let _ = SPENT.try_with(|s| s.set(self.spent));
            let _ = ASKED.try_with(|a| a.set(self.asked));
            let marks = self.marks.take();
            let _ = ASKED_ONCE.try_with(|once| {
                if let Ok(mut once) = once.try_borrow_mut() {
                    *once = marks;
                }
            });
            let journal = self.journal.take();
            let _ = JOURNAL.try_with(|j| {
                if let Ok(mut j) = j.try_borrow_mut() {
                    *j = journal;
                }
            });
        }
    }
    let (spent0, asked0) = (spent(), asked());
    // Both set aside, or the work is charged where it is done (neither is
    // borrowed outside this module's own calls, so both always are).
    let set_aside = ASKED_ONCE
        .try_with(|once| once.try_borrow_mut().is_ok())
        .unwrap_or(false)
        && JOURNAL
            .try_with(|j| j.try_borrow_mut().is_ok())
            .unwrap_or(false);
    if !set_aside {
        return (work(), Journal::default());
    }
    let marks = ASKED_ONCE
        .try_with(|once| {
            once.try_borrow_mut().ok().and_then(|mut once| {
                let fresh = once.as_ref().map(|_| AskedOnce::default());
                std::mem::replace(&mut *once, fresh)
            })
        })
        .ok()
        .flatten();
    let journal = JOURNAL
        .try_with(|j| {
            j.try_borrow_mut().ok().and_then(|mut j| {
                j.replace(Journaling {
                    entries: Vec::new(),
                    overflowed: false,
                    mark: (spent0, asked0),
                    depth: 0,
                })
            })
        })
        .ok()
        .flatten();
    let back = Back {
        spent: spent0,
        asked: asked0,
        marks,
        journal,
    };
    let made = work();
    let now = (spent(), asked());
    let journal = JOURNAL
        .try_with(|j| {
            j.try_borrow_mut().ok().and_then(|mut j| {
                j.as_mut().map(|j| {
                    j.plain_until(now);
                    Journal {
                        entries: std::mem::take(&mut j.entries),
                        overflowed: j.overflowed,
                    }
                })
            })
        })
        .ok()
        .flatten()
        // (Never: the journal was set aside above.)
        .unwrap_or(Journal {
            entries: Vec::new(),
            overflowed: true,
        });
    drop(back);
    (made, journal)
}

/// Gives up the journal being kept on this thread, if any ([`journaled`]):
/// it never fits, and the work is done again in its place. For what a
/// journal cannot put in as it would be done there: a bound or a question
/// opened inside the work, or what the caller's own bookkeeping
/// ([`journal_event`]) cannot allow ahead of the place.
pub fn give_up_journal() {
    let _ = JOURNAL.try_with(|journal| {
        if let Ok(mut journal) = journal.try_borrow_mut()
            && let Some(journal) = journal.as_mut()
        {
            journal.give_up();
        }
    });
}

/// Writes down something of the caller's own (its `kind` and two
/// numbers) in the journal this thread keeps ([`journaled`]), in its
/// order among the questions, and says whether it did: if so, the caller
/// leaves its own bookkeeping as it is now and does it where the journal
/// is put in ([`Journal::events`], [`Journal::charge`]).
pub fn journal_event(kind: u64, a: u64, b: u64) -> bool {
    JOURNAL
        .try_with(|journal| {
            let Ok(mut journal) = journal.try_borrow_mut() else {
                return false;
            };
            let Some(journal) = journal.as_mut() else {
                return false;
            };
            if journal.depth == 0 {
                // After what was charged plainly before it.
                journal.plain_until((spent(), asked()));
            }
            journal.push(Entry::Event { kind, a, b });
            true
        })
        .unwrap_or(false)
}

impl Journal {
    /// At most what putting it in adds to the count and to the ledger:
    /// every question as dear as it can be.
    pub fn most(&self) -> (u64, u64) {
        self.entries
            .iter()
            .fold((0_u64, 0_u64), |(count, asked), entry| {
                let (c, a) = match *entry {
                    Entry::Plain { count, asked } => (count, asked),
                    Entry::Question { first, again, .. } => {
                        (first.0.max(again.0), first.1.max(again.1))
                    }
                    Entry::Once { units, asked, .. } => (units, asked.max(units)),
                    Entry::Event { .. } => (0, 0),
                };
                (count.saturating_add(c), asked.saturating_add(a))
            })
    }

    /// Whether putting it in here ends below the bounds in force
    /// ([`fits`] of [`Journal::most`]), and it kept all it was asked
    /// ([`JOURNAL_MOST`]).
    pub fn fits(&self) -> bool {
        let (count, asked) = self.most();
        !self.overflowed && fits(count, asked)
    }

    /// How many entries it holds.
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Whether it holds nothing.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// The caller's own things written down ([`journal_event`]), in order.
    pub fn events(&self) -> impl Iterator<Item = (u64, u64, u64)> + '_ {
        self.entries.iter().filter_map(|entry| match *entry {
            Entry::Event { kind, a, b } => Some((kind, a, b)),
            _ => None,
        })
    }

    /// Puts what the work asked in the count and the ledger of this
    /// thread, here, in order: what was charged plainly as it was, each
    /// question asked again of the operation's marks as they are now,
    /// and each of the caller's own things handed to `event`.
    pub fn charge(self, mut event: impl FnMut(u64, u64, u64)) {
        for entry in self.entries {
            match entry {
                Entry::Plain { count, asked } => add(count, asked),
                Entry::Question {
                    group,
                    thing,
                    most,
                    first,
                    again,
                } => question(group, thing, most, |asked_first| {
                    let (count, asked) = if asked_first { first } else { again };
                    add(count, asked);
                    ((), first, again)
                }),
                Entry::Once {
                    thing,
                    units,
                    asked,
                } => once_asked(thing, units, asked),
                Entry::Event { kind, a, b } => {
                    if !journal_event(kind, a, b) {
                        event(kind, a, b);
                    }
                }
            }
        }
    }
}

/// Adds `count` to this thread's count and `asked` to its ledger, as
/// [`charge`] and [`replay`] would (held back where they are).
fn add(count: u64, asked: u64) {
    if FROZEN.try_with(Cell::get).unwrap_or(0) > 0 {
        return;
    }
    let _ = SPENT.try_with(|spent| spent.set(spent.get().saturating_add(count)));
    if UNASKED.try_with(Cell::get).unwrap_or(0) == 0 {
        let _ = ASKED.try_with(|a| a.set(a.get().saturating_add(asked)));
    }
}

/// This thread's ledger so far: every unit charged and every unit
/// replayed ([`replay`]). It only ever grows, but for work done ahead of
/// its place, taken back where that work ends ([`journaled`]).
pub fn asked() -> u64 {
    ASKED.try_with(Cell::get).unwrap_or(0)
}

/// Whether the innermost bound on this thread's ledger has been reached
/// ([`asked_within`]).
pub fn asked_reached() -> bool {
    asked() >= ASKED_LIMIT.try_with(Cell::get).unwrap_or(u64::MAX)
}

/// Runs `work` with this thread's ledger bounded to `units` more (or the
/// bound already in force on it, when that ends sooner), and puts back the
/// bound there was before, also when `work` panics. It opens no scope
/// ([`scope`]): what the work counts, keeps and hands to other threads is
/// what it would be without it; only [`exhausted`] (and [`pass`]) say when
/// it is reached, as they do for the count's bound.
pub fn asked_within<R>(units: u64, work: impl FnOnce() -> R) -> R {
    struct Restore(u64);
    impl Drop for Restore {
        fn drop(&mut self) {
            let _ = ASKED_LIMIT.try_with(|limit| limit.set(self.0));
        }
    }
    struct Forget(bool);
    impl Drop for Forget {
        fn drop(&mut self) {
            if self.0 {
                let _ = ASKED_ONCE.try_with(|once| {
                    if let Ok(mut once) = once.try_borrow_mut() {
                        *once = None;
                    }
                });
            }
        }
    }
    let earlier = ASKED_LIMIT.try_with(Cell::get).unwrap_or(u64::MAX);
    let ends = asked().saturating_add(units).min(earlier);
    let _ = ASKED_LIMIT.try_with(|limit| limit.set(ends));
    let _restore = Restore(earlier);
    let outermost = ASKED_ONCE
        .try_with(|once| match once.try_borrow_mut() {
            Ok(mut once) if once.is_none() => {
                *once = Some(AskedOnce::default());
                true
            }
            _ => false,
        })
        .unwrap_or(false);
    // A bound of its own inside work done ahead, or marks of its own:
    // reached there, or asked of there, it may not be where the work is
    // put in (`journaled`).
    give_up_journal();
    let _forget = Forget(outermost);
    work()
}

/// The units this thread has done so far. It only ever grows, but for
/// work done ahead of its place, taken back where that work ends
/// ([`journaled`]).
pub fn spent() -> u64 {
    SPENT.try_with(Cell::get).unwrap_or(0)
}

/// True when this thread's innermost bound has been reached, on the count
/// or on the ledger ([`asked_within`]).
pub fn exhausted() -> bool {
    let limit = LIMIT.try_with(Cell::get).unwrap_or(u64::MAX);
    spent() >= limit || asked_reached() || stopped()
}

/// Whether the work this thread does for someone else was called off
/// ([`stopping_when`]).
fn stopped() -> bool {
    STOP.try_with(|stop| {
        stop.try_borrow()
            .ok()
            .and_then(|s| {
                s.as_ref()
                    .map(|f| f.load(std::sync::atomic::Ordering::Acquire))
            })
            .unwrap_or(false)
    })
    .unwrap_or(false)
}

/// Runs `work` as work this thread does for someone else that `stop`
/// calls off: once it is set, [`exhausted`] says so here, so the loops
/// that ask for a bound stop as they would at one, and the caches keep
/// nothing found after it ([`counting`]). For helper threads whose work
/// only fills caches (`craft3d_kernel`'s section meets pairs ahead on
/// them): what they would have found is found by whoever asks for it
/// next, the same, so calling them off changes no answer.
pub fn stopping_when<R>(
    stop: &std::sync::Arc<std::sync::atomic::AtomicBool>,
    work: impl FnOnce() -> R,
) -> R {
    struct Restore(Option<std::sync::Arc<std::sync::atomic::AtomicBool>>);
    impl Drop for Restore {
        fn drop(&mut self) {
            let earlier = self.0.take();
            let _ = STOP.try_with(|stop| {
                if let Ok(mut stop) = stop.try_borrow_mut() {
                    *stop = earlier;
                }
            });
        }
    }
    let earlier = STOP
        .try_with(|s| {
            s.try_borrow_mut()
                .ok()
                .and_then(|mut s| s.replace(std::sync::Arc::clone(stop)))
        })
        .ok()
        .flatten();
    let _restore = Restore(earlier);
    work()
}

/// One pass of a loop that asks for the bound: charges a unit for it and
/// says whether the bound has been reached.
pub fn pass() -> bool {
    charge(1);
    exhausted()
}

/// Runs `work` without counting what it does on this thread: what a
/// cache makes or finds.
///
/// **Caches are not counted; each question to one is, the same whether it
/// is answered from the cache or not.** Whatever a cache keeps (a tree of
/// a surface, a numeric intersection, an answer it remembers, a check a
/// body passed) is made inside this, and the question charges a nominal
/// amount that is a function of what was asked or of the answer (the
/// nodes of the tree, the points of the intersection) instead. An
/// operation then counts the same whether what it asks for was made
/// before, by it, by an earlier operation, on another thread or for
/// another document, so its count, and what a bound decides about it, is
/// a function of its inputs alone. (Charging what the making cost on every
/// hit, for a cache whose answer an operation asks for again and again,
/// counts it every time: tried, it made a legitimate offset of the rotor
/// count 2.5 billion units, so that is done only where an answer is asked
/// for about once per operation, or charged once per operation with
/// [`once`].) Inside, [`exhausted`] sees the count as it
/// was when the region began, so a cut it makes does not depend on whether
/// the cache was hit either.
pub fn uncounted<R>(work: impl FnOnce() -> R) -> R {
    struct Thaw;
    impl Drop for Thaw {
        fn drop(&mut self) {
            let _ = FROZEN.try_with(|frozen| frozen.set(frozen.get().saturating_sub(1)));
        }
    }
    let _ = FROZEN.try_with(|frozen| frozen.set(frozen.get().saturating_add(1)));
    let _thaw = Thaw;
    work()
}

/// Runs `work` and gives back what it returned with the work it took on
/// this thread, measured also inside an [`uncounted`] region (where it is
/// then not charged): for what a cache makes and keeps with its cost, so
/// that the cost kept does not depend on where it was first made.
pub fn cost_of<R>(work: impl FnOnce() -> R) -> (R, u64) {
    let (made, units, _) = costs_of(work);
    (made, units)
}

/// [`cost_of`], with what it asked of the ledger ([`asked`]) besides: for
/// a cache that keeps both and charges both on a hit ([`once_asked`]).
///
/// What the work takes is measured as if counted and asked, through every
/// region that suspends either: an [`uncounted`] one (neither grows) and
/// an [`unasked`] one (the ledger does not grow). There are no others: the
/// count and the ledger grow only through [`charge`] and [`replay`], which
/// those two regions alone hold back. What the region held back stays
/// held back: the count and the ledger are put back where it would not
/// have let them grow. So what a cache keeps with what it made is the same
/// wherever it was made: a memo's answer searched again inside an
/// [`unasked`] region (an operation's own question asked again) keeps what
/// the search asked, not nothing, and a later operation that asks it first
/// pays that (until 2026-11-16 it kept 0: the ledger of the same question
/// was 238 cold and 0 after such a search, the review's).
///
/// While it measures through such a region the ledger's bound
/// ([`asked_within`]) stands where it stood: reached inside if it was
/// reached on entry, not reached otherwise. The ledger grows there only to
/// be put back, so a loop inside that asks for the bound sees what the
/// region would show it, not a bound crossed by work that is not asked
/// (and a search done again only because a shared cache let go of its
/// answer is not cut short where the cold one was not).
pub fn costs_of<R>(work: impl FnOnce() -> R) -> (R, u64, u64) {
    struct Restore(u32, u32, Option<u64>);
    impl Drop for Restore {
        fn drop(&mut self) {
            let _ = FROZEN.try_with(|f| f.set(self.0));
            let _ = UNASKED.try_with(|u| u.set(self.1));
            if let Some(limit) = self.2 {
                let _ = ASKED_LIMIT.try_with(|l| l.set(limit));
            }
        }
    }
    let frozen = FROZEN.try_with(Cell::get).unwrap_or(0);
    let unasked_here = UNASKED.try_with(Cell::get).unwrap_or(0);
    let (before, asked_before) = (spent(), asked());
    let held = (frozen > 0 || unasked_here > 0).then(|| {
        let limit = ASKED_LIMIT.try_with(Cell::get).unwrap_or(u64::MAX);
        let inside = if asked_before >= limit { 0 } else { u64::MAX };
        let _ = ASKED_LIMIT.try_with(|l| l.set(inside));
        limit
    });
    let _restore = Restore(frozen, unasked_here, held);
    let _ = FROZEN.try_with(|f| f.set(0));
    let _ = UNASKED.try_with(|u| u.set(0));
    let made = work();
    let units = spent().saturating_sub(before);
    let asked_units = asked().saturating_sub(asked_before);
    if frozen > 0 {
        // Not counted where it ran.
        let _ = SPENT.try_with(|spent| spent.set(before));
    }
    if frozen > 0 || unasked_here > 0 {
        // Not asked where it ran.
        let _ = ASKED.try_with(|asked| asked.set(asked_before));
    }
    (made, units, asked_units)
}

/// Whether this thread counts its work now (not in an [`uncounted`]
/// region). A cache that keeps what a miss cost with what it keeps keeps
/// nothing made while not counting (its cost would read nothing) or while
/// the bound in force was reached (a search it cut short).
pub fn counting() -> bool {
    FROZEN.try_with(Cell::get).unwrap_or(0) == 0 && !exhausted()
}

/// Runs `work` and gives back what it returned with what it added to this
/// thread's ledger ([`asked`]).
pub fn measured_asked<R>(work: impl FnOnce() -> R) -> (R, u64) {
    let before = asked();
    let made = work();
    (made, asked().saturating_sub(before))
}

/// Runs `work` and gives back what it returned with the units it charged
/// on this thread (what it handed to other threads included, once they
/// were joined).
pub fn measured<R>(work: impl FnOnce() -> R) -> (R, u64) {
    let before = spent();
    let made = work();
    (made, spent().saturating_sub(before))
}

/// Runs `work` with this thread's work bounded to `units` more (or the
/// bound already in force, when that ends sooner), and puts back the bound
/// there was before, also when `work` panics.
pub fn within<R>(units: u64, work: impl FnOnce() -> R) -> R {
    struct Restore(u64);
    impl Drop for Restore {
        fn drop(&mut self) {
            let _ = LIMIT.try_with(|limit| limit.set(self.0));
        }
    }
    struct Unscope(bool);
    impl Drop for Unscope {
        fn drop(&mut self) {
            if self.0 {
                let _ = SCOPE.try_with(|scope| scope.set(None));
                // What the operation kept for itself goes with it.
                let _ = ONCE.try_with(|once| {
                    if let Ok(mut once) = once.try_borrow_mut() {
                        *once = (0, std::collections::HashSet::new());
                    }
                });
                let ends = SCOPE_ENDS
                    .try_with(|ends| ends.try_borrow_mut().map(|mut e| std::mem::take(&mut *e)))
                    .ok()
                    .and_then(Result::ok)
                    .unwrap_or_default();
                for end in ends {
                    end();
                }
            }
        }
    }
    // A bound of its own inside work done ahead: reached there, it may
    // not be where the work is put in (`journaled`).
    give_up_journal();
    let earlier = LIMIT.try_with(Cell::get).unwrap_or(u64::MAX);
    let ends = spent().saturating_add(units).min(earlier);
    let _ = LIMIT.try_with(|limit| limit.set(ends));
    let _restore = Restore(earlier);
    let outermost = scope().is_none();
    if outermost {
        let number = SCOPES
            .try_with(|n| {
                let next = n.get().wrapping_add(1);
                n.set(next);
                next
            })
            .unwrap_or(0);
        let _ = SCOPE.try_with(|scope| scope.set(Some(number)));
    }
    let _unscope = Unscope(outermost);
    work()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_bound_ends_after_its_units_and_the_outer_one_comes_back() {
        assert!(!exhausted());
        within(10, || {
            charge(9);
            assert!(!exhausted());
            within(100, || {
                // The outer bound ends sooner.
                assert!(pass());
            });
            assert!(exhausted());
        });
        assert!(!exhausted());
    }

    #[test]
    fn the_ledger_holds_what_is_charged_and_replayed_and_its_bound_opens_no_scope() {
        let (spent0, asked0) = (spent(), asked());
        charge(3);
        replay(4);
        assert_eq!((spent() - spent0, asked() - asked0), (3, 7));
        // Not inside an uncounted region, nor where the ledger is left as
        // it is.
        uncounted(|| {
            charge(5);
            replay(5);
        });
        unasked(|| {
            charge(2);
            replay(9);
        });
        assert_eq!((spent() - spent0, asked() - asked0), (5, 7));
        // A bound on the ledger: no scope, reached by the ledger alone.
        asked_within(10, || {
            assert!(scope().is_none());
            assert!(!exhausted());
            replay(9);
            assert!(!exhausted());
            assert!(pass(), "a pass reaches it");
            assert!(asked_reached());
        });
        assert!(!exhausted() && !asked_reached());
        // What it took inside an uncounted region is measured and not kept.
        let (_, units, asked_units) = uncounted(|| {
            costs_of(|| {
                charge(4);
                replay(6);
            })
        });
        assert_eq!((units, asked_units), (4, 10));
        assert_eq!((spent() - spent0, asked() - asked0), (6, 17));
        // Inside a region that leaves the ledger alone: measured the same,
        // the count charged, the ledger not.
        let (_, units, asked_units) = unasked(|| {
            costs_of(|| {
                charge(4);
                replay(6);
            })
        });
        assert_eq!((units, asked_units), (4, 10));
        assert_eq!((spent() - spent0, asked() - asked0), (10, 17));
        // Both, nested either way: the same measure, nothing kept.
        for nested in [0, 1] {
            let measure = || {
                costs_of(|| {
                    charge(4);
                    replay(6);
                })
            };
            let (_, units, asked_units) = if nested == 0 {
                uncounted(|| unasked(measure))
            } else {
                unasked(|| uncounted(measure))
            };
            assert_eq!((units, asked_units), (4, 10));
        }
        assert_eq!((spent() - spent0, asked() - asked0), (10, 17));
        // The regions come back as they were.
        unasked(|| {
            let _ = costs_of(|| ());
            replay(5);
        });
        assert_eq!(asked() - asked0, 17);
        // Measured through a region, the ledger's bound stands where it
        // stood: not crossed by what is put back, reached if it was.
        asked_within(3, || {
            unasked(|| {
                let (crossed, _, asked_units) = costs_of(|| {
                    replay(10);
                    asked_reached()
                });
                assert!(!crossed && asked_units == 10);
            });
            assert!(!asked_reached());
            replay(3);
            assert!(asked_reached());
            let (still, ..) = uncounted(|| costs_of(asked_reached));
            assert!(still && asked_reached());
        });
    }

    #[test]
    fn an_operation_asks_for_a_thing_for_the_first_time_once() {
        assert!(
            asked_first_time(7) && asked_first_time(7),
            "outside a bound"
        );
        asked_within(u64::MAX, || {
            assert!(asked_first_time(7));
            assert!(!asked_first_time(7));
            // Not marked inside an uncounted region.
            assert!(uncounted(|| asked_first_time(8)));
            asked_within(5, || assert!(!asked_first_time(7), "nested: the outermost"));
            assert!(asked_first_time(8));
            // `once_asked`: the ledger at the first question only.
            let before = asked();
            once_asked(9, 2, 5);
            once_asked(9, 2, 5);
            assert_eq!(asked() - before, 5);
        });
        asked_within(u64::MAX, || assert!(asked_first_time(7), "a new operation"));
    }

    /// A question as a memo asks it: first, it charges 2 to the count and
    /// 5 to the ledger; again, 2 to the count alone.
    fn ask(thing: u64) {
        question(1, thing, usize::MAX, |first| {
            if first {
                charge(2);
                replay(3);
            } else {
                unasked(|| charge(2));
            }
            ((), (2, 5), (2, 0))
        });
    }

    /// Work done ahead of its place is charged where its journal is put
    /// in, as doing it there would have charged it: what it charged
    /// plainly as it was, and its questions asked again of the
    /// operation's marks as they are there (here one the operation asked
    /// itself in between, free the second time), in order.
    #[test]
    fn work_done_ahead_is_charged_where_it_is_put_in_as_there() {
        let work = || {
            charge(3);
            ask(10);
            // Asked again within the work: free there and when put in.
            ask(10);
            charge(1);
            once_asked(20, 4, 6);
            replay(7);
        };
        let measure = |run: &dyn Fn()| {
            asked_within(u64::MAX, || {
                let (spent0, asked0) = (spent(), asked());
                run();
                (spent() - spent0, asked() - asked0)
            })
        };
        // In order: the operation asks question 10, then does the work.
        let in_order = measure(&|| {
            ask(10);
            work();
        });
        // Ahead: the work done first (nothing charged, nothing marked),
        // then the operation's question, then the journal put in.
        let ahead = measure(&|| {
            let (spent0, asked0) = (spent(), asked());
            let ((), journal) = journaled(work);
            assert_eq!(
                (spent(), asked()),
                (spent0, asked0),
                "nothing charged ahead"
            );
            assert_eq!(journal.most(), (3 + 2 + 2 + 1 + 4, 3 + 5 + 5 + 1 + 6 + 7));
            ask(10);
            assert_eq!(asked() - asked0, 5, "not marked by the work ahead");
            assert!(journal.fits());
            journal.charge(|_, _, _| panic!("no event"));
        });
        assert_eq!(in_order, ahead);
        assert_eq!(in_order, (2 + 3 + 2 + 2 + 1 + 4, 5 + 3 + 1 + 6 + 7));
        // Without the operation's own question first, the work's first
        // asking of it pays.
        let alone = measure(&|| {
            let ((), journal) = journaled(work);
            journal.charge(|_, _, _| {});
        });
        assert_eq!(alone, measure(&work));
        assert_eq!(alone, (3 + 2 + 2 + 1 + 4, 3 + 5 + 1 + 6 + 7));
    }

    /// A journal fits only where putting it in ends below the bound in
    /// force; what it measures of the count and the ledger inside is what
    /// it charged; the caller's own things come back in order (a question
    /// asked inside another gives the journal up since the review of
    /// 2026-12-14, J1: `a_question_asked_inside_another_gives_the_journal_up`;
    /// until then this test asked one here and took it for the outer
    /// one's); under a bound on the count,
    /// and inside a region that holds the ledger back, nothing is written
    /// down and the work is charged where it is done.
    #[test]
    fn a_journal_fits_below_the_bound_and_keeps_its_order() {
        asked_within(20, || {
            let ((), journal) = journaled(|| {
                let (_, units, asked) = costs_of(|| {
                    charge(4);
                    replay(2);
                });
                assert_eq!((units, asked), (4, 6), "measured inside as charged");
                assert!(journal_event(7, 1, 2));
                question(2, 5, usize::MAX, |_| ((), (5, 9), (5, 0)));
                assert!(journal_event(7, 3, 4));
            });
            assert_eq!(journal.most(), (4 + 5, 6 + 9));
            assert_eq!(
                journal.events().collect::<Vec<_>>(),
                vec![(7, 1, 2), (7, 3, 4)]
            );
            assert!(journal.fits() && fits(0, 0) == !exhausted());
            replay(5);
            assert!(!journal.fits(), "5 + 15 reaches 20");
            let mut seen = Vec::new();
            journal.charge(|kind, a, b| seen.push((kind, a, b)));
            assert_eq!(seen, vec![(7, 1, 2), (7, 3, 4)]);
            assert!(exhausted());
        });
        assert!(!journal_event(7, 0, 0), "outside a journal");
        // Under a bound on the count: charged where done.
        within(u64::MAX / 2, || {
            let before = spent();
            let ((), journal) = journaled(|| charge(3));
            assert_eq!(spent() - before, 3);
            assert_eq!(journal.most(), (0, 0));
        });
        unasked(|| {
            let before = spent();
            let ((), journal) = journaled(|| charge(3));
            assert_eq!((spent() - before, journal.most()), (3, (0, 0)));
        });
    }

    /// A question asked while another is answered (J1 of the review of
    /// 2026-12-14): written into the outer one, the inner one would not be
    /// asked of the operation's marks where the journal is put in, and
    /// asked again later there it would be paid twice (in place the
    /// ledger grows by 6 here, put in by 11). The journal is given up, so
    /// the work is done again in its place; questions one after the other
    /// are kept.
    #[test]
    fn a_question_asked_inside_another_gives_the_journal_up() {
        let nested = || {
            question(1, 20, usize::MAX, |first| {
                if first {
                    charge(1);
                }
                ask(21);
                ((), (3, 6), (0, 0))
            });
        };
        asked_within(u64::MAX, || {
            let ((), journal) = journaled(nested);
            assert!(!journal.fits(), "a question inside a question was kept");
            assert!(journal.is_empty());
            let ((), journal) = journaled(|| {
                ask(22);
                ask(23);
            });
            assert!(journal.fits() && journal.len() == 2, "{journal:?}");
        });
    }

    /// A bound opened inside work done ahead (J2 of the review of
    /// 2026-12-14): the work asks every question of marks of its own, so it
    /// can reach a bound of its own there where in its place it would not,
    /// and what the journal fits under is only the bounds in force where
    /// it is put in. The journal is given up, on the ledger and on the
    /// count alike.
    #[test]
    fn a_bound_opened_inside_work_done_ahead_gives_the_journal_up() {
        asked_within(u64::MAX, || {
            let ((), journal) = journaled(|| asked_within(10, || ask(30)));
            assert!(!journal.fits(), "a bound on the ledger inside was kept");
            let ((), journal) = journaled(|| within(10, || charge(1)));
            assert!(!journal.fits(), "a bound on the count inside was kept");
            let ((), journal) = journaled(|| ask(31));
            assert!(journal.fits());
        });
    }

    #[test]
    fn work_on_another_thread_is_not_counted_until_it_is_added() {
        let before = spent();
        let theirs = std::thread::scope(|scope| {
            scope
                .spawn(|| {
                    let at = spent();
                    charge(5);
                    spent() - at
                })
                .join()
                .unwrap_or(0)
        });
        assert_eq!(spent(), before);
        charge(theirs);
        assert_eq!(spent(), before + 5);
    }

    #[test]
    fn work_called_off_is_exhausted_from_then_on_and_keeps_nothing() {
        use std::sync::Arc;
        use std::sync::atomic::{AtomicBool, Ordering};
        let stop = Arc::new(AtomicBool::new(false));
        assert!(!exhausted());
        stopping_when(&stop, || {
            assert!(!exhausted() && counting() && !pass());
            // Set from another thread, seen here at the next question.
            std::thread::scope(|s| {
                let _ = s.spawn(|| stop.store(true, Ordering::Release)).join();
            });
            assert!(exhausted() && !counting() && pass());
            // Nested: the inner one's flag, then the outer one's again.
            let other = Arc::new(AtomicBool::new(false));
            stopping_when(&other, || assert!(!exhausted()));
            assert!(exhausted());
        });
        // Not called off outside it, also when its work panicked.
        assert!(!exhausted() && counting());
        let fresh = Arc::new(AtomicBool::new(true));
        let caught =
            std::panic::catch_unwind(|| stopping_when(&fresh, || -> u8 { panic!("on purpose") }));
        assert!(caught.is_err());
        assert!(!exhausted());
    }
}
