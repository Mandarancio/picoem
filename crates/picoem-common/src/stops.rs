//! Where a debugger has the cores stop.

/// What a debugger has set for the two cores. As long as nothing is set it
/// costs one look per quantum.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Stops {
    /// The addresses before whose instruction a core stops.
    pub at: Vec<u32>,
    /// The core that stops after one instruction, or the entry of an exception.
    pub step: Option<usize>,
    /// The cores that stand still meanwhile.
    pub frozen: [bool; 2],
    /// The core that has stopped. Neither goes on until this is `None` again.
    pub hit: Option<usize>,
}

impl Stops {
    /// Whether the cores have to ask at all.
    pub fn is_set(&self) -> bool {
        !self.at.is_empty() || self.step.is_some() || self.frozen != [false; 2] || self.hit.is_some()
    }

    /// Whether `core` may do the instruction at `pc`.
    pub fn lets(&mut self, core: usize, pc: u32) -> bool {
        if self.hit.is_some() || self.frozen[core] {
            return false;
        }
        if self.at.contains(&pc) {
            self.hit = Some(core);
        }
        self.hit.is_none()
    }

    /// `core` has done an instruction.
    pub fn did(&mut self, core: usize) {
        if self.step == Some(core) {
            self.hit = Some(core);
        }
    }
}
