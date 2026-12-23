//! What a refusal as too large ([`crate::KernelError::TooLarge`]) carries: its words, for people,
//! and the largest size that fits, for callers, from scx's own error fields. A caller that builds
//! again a little smaller reads the size, never the words.

/// The largest size of a weld bead that fits, in mm, by what it measures.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BeadFit {
    /// The leg, along the faces.
    Leg(f64),
    /// The height of a convex face over the flat one.
    Crown(f64),
}

/// The words of a refusal as too large, with the size that fits where the kernel states one.
/// Reads as its words (`Deref<Target = str>`); made from words alone it states no size, so
/// words said another way never keep a size they no longer name.
#[derive(Clone, Debug, PartialEq)]
pub struct Oversize {
    words: String,
    bead: Option<BeadFit>,
}

impl Oversize {
    /// `words` for a bead of which `fit` is the largest that fits, as scx states it.
    pub fn of_bead(words: impl Into<String>, fit: BeadFit) -> Oversize {
        Oversize { words: words.into(), bead: Some(fit) }
    }

    /// The largest bead that fits, where scx states one.
    pub fn bead(&self) -> Option<BeadFit> {
        self.bead
    }
}

impl From<String> for Oversize {
    fn from(words: String) -> Oversize {
        Oversize { words, bead: None }
    }
}

impl From<&str> for Oversize {
    fn from(words: &str) -> Oversize {
        words.to_owned().into()
    }
}

impl From<Oversize> for String {
    fn from(o: Oversize) -> String {
        o.words
    }
}

impl std::ops::Deref for Oversize {
    type Target = str;
    fn deref(&self) -> &str {
        &self.words
    }
}

impl std::fmt::Display for Oversize {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.words)
    }
}

/// More words said after its own: the size stands.
impl std::ops::Add<&str> for Oversize {
    type Output = Oversize;
    fn add(mut self, more: &str) -> Oversize {
        self.words.push_str(more);
        self
    }
}
