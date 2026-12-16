//! The `solidcraft` program: the desktop app in [`solidcraft::run`].

#![cfg_attr(all(target_os = "windows", not(debug_assertions)), windows_subsystem = "windows")]

fn main() -> eframe::Result {
    solidcraft::run()
}
