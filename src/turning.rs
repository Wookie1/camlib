//! Turning (lathe): axisymmetric stock, turning tools and operations in the
//! XZ plane (x = radius, z = the spindle axis), and milling on the lathe with
//! live tools (`mill`).
pub mod body;
#[cfg(test)]
mod bore_tests;
pub mod chucking;
#[cfg(test)]
mod chucking_tests;
pub mod mill;
pub mod model;
pub mod ops;
pub mod profile;
pub mod range;
#[cfg(test)]
mod range_tests;
#[cfg(test)]
mod rough_tests;
mod rub;
pub mod size;
pub mod stock;
pub mod taper;
pub mod tool;
