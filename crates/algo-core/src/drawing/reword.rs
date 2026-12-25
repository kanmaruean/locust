//! What the texts of a drawing say, and other words for them: everything else about a text stays.

use std::collections::HashMap;
use std::sync::Arc;

use super::blocks::Block;
use super::{Drawing, Insert, Shape, StyledText};

/// One text of a drawing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Said {
    /// Its name, when it is an attribute of a block.
    pub tag: Option<String>,
    /// Its words, with a new line where it has one.
    pub words: String,
}

/// Words told apart without looking at where their lines end.
fn plain(words: &str) -> String {
    words.replace("\\P", " ").split_whitespace().collect::<Vec<_>>().join(" ")
}

/// New words for the texts it fits.
struct Change {
    tag: Option<String>,
    old: String,
    new: String,
}

impl Change {
    /// The change `text` asks for: `OLD=NEW` for texts that say `OLD`, or `#TAG=NEW`. An equals sign
    /// can be part of `OLD` too. None when nothing says that.
    fn of(text: &str, said: &[Said]) -> Option<Self> {
        let new = |at: usize| text[at + 1..].trim().replace("\\P", "\n");
        if let Some((tag, _)) = text.trim_start().strip_prefix('#').and_then(|t| t.split_once('=')) {
            let is = |s: &&Said| s.tag.as_ref().is_some_and(|t| t.eq_ignore_ascii_case(tag.trim()));
            if let Some(found) = said.iter().find(is) {
                return Some(Self { tag: found.tag.clone(), old: String::new(), new: new(text.find('=')?) });
            }
        }
        text.rmatch_indices('=').find_map(|(at, _)| {
            let old = plain(&text[..at]);
            (!old.is_empty() && said.iter().any(|s| plain(&s.words) == old)).then(|| Self { tag: None, old, new: new(at) })
        })
    }

    fn fits(&self, tag: Option<&str>, words: &str) -> bool {
        match &self.tag {
            Some(own) => tag.is_some_and(|t| t.eq_ignore_ascii_case(own)),
            None => plain(words) == self.old,
        }
    }
}

/// Goes through the texts of a drawing: `new` is given the tag and the words of each, and may answer
/// with others.
struct Walk<'a> {
    new: &'a mut dyn FnMut(Option<&str>, &str) -> Option<String>,
    blocks: HashMap<*const Block, Arc<Block>>,
    changed: usize,
}

impl Walk<'_> {
    fn words(&mut self, tag: Option<&str>, words: &str) -> Option<String> {
        if words.trim().is_empty() && tag.is_none() {
            return None;
        }
        let new = (self.new)(tag, words)?;
        self.changed += 1;
        Some(new)
    }

    fn plainly(&mut self, text: &mut String) {
        if let Some(new) = self.words(None, text) {
            *text = new;
        }
    }

    fn styled(&mut self, tag: Option<&str>, text: &mut StyledText) {
        if let Some(new) = self.words(tag, &text.words()) {
            *text = text.saying(&new);
        }
    }

    fn insert(&mut self, i: &mut Insert) {
        let before = self.changed;
        let mut values = i.all_values();
        for (n, def) in i.attributes_by_number() {
            let Some((_, value)) = values.get_mut(n) else { continue };
            match &def.styled {
                Some(t) => {
                    let mut text = StyledText { raw: value.clone(), ..StyledText::clone(t) };
                    self.styled(Some(&def.tag), &mut text);
                    *value = text.raw;
                }
                None => {
                    if let Some(new) = self.words(Some(&def.tag), value) {
                        *value = new;
                    }
                }
            }
        }
        if self.changed > before {
            i.values = values;
        }
        i.block = self.block(&i.block);
    }

    fn drawing(&mut self, d: &mut Drawing) {
        d.entities.retain_mut(|e| {
            let before = self.changed;
            let left = match &mut e.shape {
                Shape::Text { text, .. } | Shape::Leader { text, .. } => {
                    self.plainly(text);
                    text.as_str().trim().is_empty()
                }
                Shape::Styled(t) => {
                    self.styled(None, t);
                    self.changed > before && t.words().trim().is_empty()
                }
                Shape::Note(note) => {
                    match note.given.as_mut().and_then(|g| g.text.as_mut()) {
                        Some(t) => {
                            self.styled(None, t);
                            note.text = t.words();
                        }
                        None => self.plainly(&mut note.text),
                    }
                    false
                }
                Shape::Insert(i) => {
                    self.insert(i);
                    false
                }
                _ => false,
            };
            // A text that is to say nothing goes.
            !(left && self.changed > before)
        });
    }

    fn block(&mut self, b: &Arc<Block>) -> Arc<Block> {
        // What a reference shows is the other file's.
        if b.link.is_some() {
            return Arc::clone(b);
        }
        if let Some(done) = self.blocks.get(&Arc::as_ptr(b)) {
            return Arc::clone(done);
        }
        let before = self.changed;
        let mut inside = b.drawing.clone();
        self.drawing(&mut inside);
        let new = match self.changed > before {
            true => Arc::new(Block::new(b.name.clone(), b.base, inside, b.attributes.clone()).showing(b.side.clone())),
            false => Arc::clone(b),
        };
        self.blocks.insert(Arc::as_ptr(b), Arc::clone(&new));
        new
    }
}

impl Drawing {
    /// What its texts say, those of a block once however often it is there.
    pub fn said(&self) -> Vec<Said> {
        let mut out = Vec::new();
        let mut note = |tag: Option<&str>, words: &str| {
            out.push(Said { tag: tag.map(str::to_string), words: words.to_string() });
            None
        };
        Walk { new: &mut note, blocks: HashMap::new(), changed: 0 }.drawing(&mut self.clone());
        out
    }

    /// The same with other words. Each of `changes` is `OLD=NEW`, for every text that says just
    /// `OLD`, or `#TAG=NEW` for the attributes with that tag; `\P` in it starts a new line. Second,
    /// those that fit no text.
    pub fn reworded<'a>(&self, changes: &'a [String]) -> (Self, Vec<&'a str>) {
        let said = self.said();
        let (mut fit, mut unfit) = (Vec::new(), Vec::new());
        for text in changes {
            match Change::of(text, &said) {
                Some(change) => fit.push(change),
                None => unfit.push(text.as_str()),
            }
        }
        let mut out = self.clone();
        let mut new = |tag: Option<&str>, words: &str| fit.iter().find(|c| c.fits(tag, words)).map(|c| c.new.clone());
        Walk { new: &mut new, blocks: HashMap::new(), changed: 0 }.drawing(&mut out);
        (out, unfit)
    }
}
