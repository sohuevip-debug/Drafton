//! Manufacturing geometry hypotheses and native feature instances.
//! legacy_quiddity is the frozen legacy adapter; native rules live separately.
pub mod legacy_quiddity;
pub mod evidence;
pub mod native_machining;
pub mod feature_instances;
pub mod hole_patterns;
pub mod bore_links;
pub mod planar_recess;
pub mod revolved_profile;
pub mod recess_seed;
pub mod rounded_recess;

#[cfg(test)]
pub(crate) mod test_support;
