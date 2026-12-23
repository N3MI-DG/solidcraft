//! What the evaluation cache keeps alive for bodies that left the model (#19629, #34467).
//!
//! The cache keeps the results of earlier evaluations so that a value set back finds its result
//! again, and counts each body by its record. A body's meshes, display plans and edge polylines
//! are made later, by a view or a check, and can be many times its record: once the design has
//! moved on, only the cache keeps them, so its budgets count them ([`Model::charge_display`]).
//!
//! An scx body holds no kernel form apart from itself, so there is none to let go of here.

use super::{Model, ModelState};
use std::collections::HashMap;
use std::collections::hash_map::Entry;
use std::sync::{Arc, Weak};

/// The display units ([`super::placed_mesh::DisplayUnit::id`]) the states of the session's model
/// hold, counted once per state: charging the cache for the meshes
/// only it keeps ([`Model::charge_display`]) reads the bodies of the states that joined the model
/// since the last charge, not every body of every state (#34467).
///
/// A stale state ([`Model::show_live_sketch`]) not counted already is read on every charge and is
/// not held weakly: each live frame swaps it in place, which a weak handle would turn into a move.
#[derive(Debug, Default)]
pub(super) struct HeldDisplay {
    /// The states counted, by address, with the units each added to `counts`. Held weakly, which
    /// keeps a state's address its own while it is counted.
    states: HashMap<usize, (Weak<ModelState>, Box<[usize]>)>,
    /// The units of the stale states read on the last charge.
    passing: Vec<usize>,
    /// How many counted states hold each unit.
    counts: super::ByAddress<usize>,
}

impl HeldDisplay {
    /// Counts exactly the units of `states`, each with whether it is stale (a state listed twice
    /// counts once), reading the bodies only of the states not counted already. Gives the units
    /// that joined or left them since the last count.
    pub(super) fn sync<'a>(&mut self, states: impl IntoIterator<Item = (&'a Arc<ModelState>, bool)>) -> Vec<usize> {
        let now: HashMap<usize, (&Arc<ModelState>, bool)> = states.into_iter().map(|(s, stale)| (Arc::as_ptr(s) as usize, (s, stale))).collect();
        // Whether each unit counted on or off was held before.
        let mut was: super::ByAddress<bool> = super::ByAddress::default();
        let counts = &mut self.counts;
        let mut off = |id: usize| {
            was.entry(id).or_insert(true);
            if let Entry::Occupied(mut n) = counts.entry(id) {
                *n.get_mut() -= 1;
                if *n.get() == 0 {
                    n.remove();
                }
            }
        };
        for id in std::mem::take(&mut self.passing) {
            off(id);
        }
        self.states.retain(|addr, (_, ids)| {
            let kept = now.contains_key(addr);
            if !kept {
                ids.iter().for_each(|id| off(*id));
            }
            kept
        });
        for (addr, (state, stale)) in now {
            if self.states.contains_key(&addr) {
                continue;
            }
            let mut ids = Vec::new();
            for b in &state.bodies {
                #[cfg(test)]
                super::cost_tests::count(|c| c.release_display_bodies_read += 1);
                b.display_held_ids(|id| ids.push(id));
            }
            for &id in &ids {
                let n = self.counts.entry(id).or_default();
                was.entry(id).or_insert(*n > 0);
                *n += 1;
            }
            if stale {
                self.passing.extend(ids);
            } else {
                self.states.insert(addr, (Arc::downgrade(state), ids.into_boxed_slice()));
            }
        }
        was.into_iter().filter(|(id, held)| self.counts.contains_key(id) != *held).map(|(id, _)| id).collect()
    }

    /// A counted state holds unit `id`.
    pub(super) fn holds(&self, id: usize) -> bool {
        self.counts.contains_key(&id)
    }
}

impl Model {
    /// Charges the cache for what only it keeps ([`Model::charge_display`]). For the model a
    /// session shows, never for a copy, whose session still holds the bodies the copy started
    /// from.
    pub fn release_left(&self) {
        let _span = solidcraft_profile::span("doc", "release");
        self.charge_display();
    }

    /// Charges the results the cache keeps for the display cells their bodies filled (meshes,
    /// display plans and edge polylines) that no state of this model holds (#34467). A view or
    /// a check (Clearance, Interference) meshes the bodies of the result it shows after the
    /// cache has kept it, charged for its record alone; once the design moves on, those meshes
    /// stay alive only through the cache, and the cache's budgets did not count them, so a
    /// session that tried many values kept many times what the budgets allow. The cells this
    /// model's states hold are not charged: dropping a result does not free them.
    ///
    /// Each call reads the display units of the bodies of the states that joined this model since
    /// the last call ([`HeldDisplay`]); the cache then looks only at the units that joined or left
    /// them.
    pub(super) fn charge_display(&self) {
        // Read without the cache's lock: copies of the model share the cache. Another charge
        // under way finds none to take and leaves the units to the next.
        let Some(mut held) = self.cache.lock().ok().and_then(|mut cache| cache.display_held.take()) else { return };
        let states = self.results.iter().chain(self.rolled_results.values().map(|(_, _, r)| r)).map(|r| (&r.state, r.stale));
        let moved = held.sync(states);
        if let Ok(mut cache) = self.cache.lock() {
            cache.charge_display(held, moved);
        }
    }
}
