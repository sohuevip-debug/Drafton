//! Standalone STEP load/tessellation benchmark used to validate viewport
//! open-time work without starting the window. Usage:
//!   step_bench <file.step> [mode] [threads] [angular]
//! mode:
//!   seq      - legacy read_step_assembly + per-solid tessellation (default)
//!   instances- read_step_assembly_instances (definition/occurrence form used by import_step)
//!   cadrum   - read_step_assembly_instance_mesh (definition-local mesh built in parallel by cadrum)
use cadrum::{Solid, Tessellation};
use std::fs::File;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;
use std::time::Instant;

const LINEAR: f64 = 0.20;
const ANGULAR: f64 = 0.35;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let Some(path) = args.get(1) else {
        eprintln!("usage: step_bench <file.step> [seq|instances|cadrum] [threads] [angular]");
        std::process::exit(2);
    };
    let mode = args.get(2).map(String::as_str).unwrap_or("seq");
    let threads: usize = args.get(3).and_then(|value| value.parse().ok()).unwrap_or(0);
    let angular: f64 = args.get(4).and_then(|value| value.parse().ok()).unwrap_or(ANGULAR);
    let options = Tessellation { deflection_linear: LINEAR, deflection_angular: angular, relative_linear: true };
    let started = Instant::now();
    let mut file = File::open(path).expect("open step");
    if mode == "cadrum" {
        let data = Solid::read_step_assembly_instance_mesh(&mut file, options).expect("read step");
        let parse = started.elapsed();
        let triangles: usize = data.definitions.iter().map(|item| item.mesh.indices.len() / 3).sum();
        let vertices: usize = data.definitions.iter().map(|item| item.mesh.vertices.len()).sum();
        println!(
            "mode=cadrum file={path} nodes={} definitions={} parse+mesh={:.3}s triangles={triangles} vertices={vertices} vertex_bytes={}MB",
            data.nodes.len(),
            data.definitions.len(),
            parse.as_secs_f64(),
            vertices * 48 / (1024 * 1024)
        );
        return;
    }
    if mode == "instances" {
        let data = Solid::read_step_assembly_instances(&mut file).expect("read step");
        let parse = started.elapsed();
        let mut total_solids = 0usize;
        let mut per_solid: Vec<(usize, usize)> = Vec::new();
        for definition in &data.definitions {
            total_solids += definition.solids.len();
            for solid in &definition.solids {
                let mesh = Solid::mesh(std::iter::once(solid), options).expect("mesh");
                per_solid.push((mesh.indices.len() / 3, mesh.vertices.len()));
            }
        }
        let elapsed = started.elapsed() - parse;
        let triangles: usize = per_solid.iter().map(|item| item.0).sum();
        let vertices: usize = per_solid.iter().map(|item| item.1).sum();
        let mut sorted = per_solid.clone();
        sorted.sort_unstable_by(|a, b| b.0.cmp(&a.0));
        println!(
            "mode=instances file={path} nodes={} definitions={} solids={total_solids} parse={:.3}s mesh={:.3}s triangles={triangles} vertices={vertices} vertex_bytes={}MB max_solid={:?} total={:.3}s",
            data.nodes.len(),
            data.definitions.len(),
            parse.as_secs_f64(),
            elapsed.as_secs_f64(),
            vertices * 48 / (1024 * 1024),
            sorted.first().copied().unwrap_or((0, 0)),
            parse.as_secs_f64() + elapsed.as_secs_f64()
        );
        return;
    }
    let assembly = Solid::read_step_assembly(&mut file).expect("read step");
    let parse = started.elapsed();
    let count = assembly.solids.len();
    println!("mode=seq file={path} nodes={} solids={count} parse={:.3}s", assembly.nodes.len(), parse.as_secs_f64());
    let started = Instant::now();
    let per_solid: Vec<(usize, usize)> = if threads == 0 {
        assembly
            .solids
            .iter()
            .map(|(_, solid)| {
                let mesh = Solid::mesh(std::iter::once(solid), options).expect("mesh");
                (mesh.indices.len() / 3, mesh.vertices.len())
            })
            .collect()
    } else {
        let queue: Mutex<Vec<(usize, Solid)>> = Mutex::new(
            assembly.solids.into_iter().enumerate().map(|(i, (_, solid))| (i, solid)).collect(),
        );
        let results: Mutex<Vec<Option<(usize, usize)>>> = Mutex::new(vec![None; count]);
        let workers = threads.min(count).max(1);
        let failures = AtomicUsize::new(0);
        std::thread::scope(|scope| {
            for _ in 0..workers {
                scope.spawn(|| loop {
                    let Some((index, solid)) = queue.lock().unwrap().pop() else { break };
                    match Solid::mesh(std::iter::once(&solid), options) {
                        Ok(mesh) => {
                            results.lock().unwrap()[index] = Some((mesh.indices.len() / 3, mesh.vertices.len()));
                        }
                        Err(_) => {
                            failures.fetch_add(1, Ordering::Relaxed);
                            results.lock().unwrap()[index] = Some((0, 0));
                        }
                    }
                });
            }
        });
        if failures.load(Ordering::Relaxed) > 0 {
            eprintln!("tessellation failures: {}", failures.load(Ordering::Relaxed));
        }
        results.into_inner().unwrap().into_iter().map(|item| item.unwrap_or((0, 0))).collect()
    };
    let elapsed = started.elapsed();
    let triangles: usize = per_solid.iter().map(|item| item.0).sum();
    let vertices: usize = per_solid.iter().map(|item| item.1).sum();
    let mut sorted = per_solid;
    sorted.sort_unstable_by(|a, b| b.0.cmp(&a.0));
    println!(
        "mode=seq threads={threads} angular={angular} mesh={:.3}s triangles={triangles} vertices={vertices} vertex_bytes={}MB max_solid={:?} top5={:?} total={:.3}s",
        elapsed.as_secs_f64(),
        vertices * 48 / (1024 * 1024),
        sorted.first().copied().unwrap_or((0, 0)),
        &sorted.iter().take(5).map(|item| item.0).collect::<Vec<_>>(),
        started.elapsed().as_secs_f64() + parse.as_secs_f64()
    );
}
