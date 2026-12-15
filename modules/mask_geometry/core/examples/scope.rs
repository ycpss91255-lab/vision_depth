#[allow(dead_code)]
#[path = "../src/rng.rs"]
mod rng;

use mask_geometry_core::{
    compute, CentroidSource, DepthImage, GeometryError, Intrinsics, Mask, Params, PlaneStatus,
    Point3,
};
use std::{env, fmt::Write, fs, path::PathBuf};

const K: Intrinsics = Intrinsics {
    fx: 500.,
    fy: 500.,
    cx: 319.5,
    cy: 239.5,
};
const BASE: Scene = Scene {
    angle: 30,
    side: 32,
    z: 1.,
    sigma: 1.,
};

fn params() -> Params {
    let yaml: serde_yaml::Value =
        serde_yaml::from_str(include_str!("../../config/mask_geometry.param.yaml")).unwrap();
    let v = &yaml["/**"]["ros__parameters"];
    assert_eq!(v["centroid_source"], "all_valid");
    Params {
        min_depth_m: v["min_depth_m"].as_f64().unwrap(),
        max_depth_m: v["max_depth_m"].as_f64().unwrap(),
        plane_fit_enabled: v["plane_fit_enabled"].as_bool().unwrap(),
        min_valid_points: v["min_valid_points"].as_u64().unwrap() as usize,
        min_centroid_z_m: v["min_centroid_z_m"].as_f64().unwrap(),
        max_centroid_z_m: v["max_centroid_z_m"].as_f64().unwrap(),
        max_tilt_deg: v["max_tilt_deg"].as_f64().unwrap(),
        max_plane_rmse_m: v["max_plane_rmse_m"].as_f64().unwrap(),
        min_mask_span_m: v["min_mask_span_m"].as_f64().unwrap(),
        min_mask_span_sigma: v["min_mask_span_sigma"].as_f64().unwrap(),
        min_plane_points: v["min_plane_points"].as_u64().unwrap() as usize,
        ransac_distance_threshold_m: v["ransac_distance_threshold_m"].as_f64().unwrap(),
        ransac_distance_sigma_multiplier: v["ransac_distance_sigma_multiplier"].as_f64().unwrap(),
        ransac_max_distance_m: v["ransac_max_distance_m"].as_f64().unwrap(),
        ransac_max_iterations: v["ransac_max_iterations"].as_u64().unwrap() as usize,
        ransac_seed: v["ransac_seed"].as_u64().unwrap(),
        min_inlier_ratio: v["min_inlier_ratio"].as_f64().unwrap(),
        centroid_source: CentroidSource::AllValid,
    }
}

#[derive(Clone, Copy, Debug)]
struct Scene {
    angle: u32,
    side: usize,
    z: f64,
    sigma: f64,
}

fn grid() -> Vec<(String, Vec<Scene>)> {
    let mut rows = vec![
        (
            "θ (°)".into(),
            (0..=85)
                .step_by(5)
                .map(|angle| Scene { angle, ..BASE })
                .collect(),
        ),
        (
            "面積 (px)".into(),
            [2, 4, 6, 8, 12, 16, 24, 32, 48, 64, 96]
                .map(|side| Scene { side, ..BASE })
                .to_vec(),
        ),
        (
            "Z (m)".into(),
            [0.3, 0.5, 0.75, 1., 1.5, 2., 3., 4., 5.]
                .map(|z| Scene { z, ..BASE })
                .to_vec(),
        ),
        (
            "σ (mm)".into(),
            [0., 0.25, 0.5]
                .into_iter()
                .chain((4..=16).map(|i| f64::from(i) / 4.))
                .chain([5., 7.5, 10.])
                .map(|sigma| Scene { sigma, ..BASE })
                .collect(),
        ),
    ];
    for sigma in [0., 1., 5.] {
        for angle in [0, 30, 60, 70, 75, 80, 85, 88, 89] {
            let sides: &[usize] = if angle >= 88 {
                &[4, 8]
            } else {
                &[4, 6, 8, 12, 16, 24, 32, 48, 64]
            };
            rows.push((
                format!("{angle}° × 邊長 (σ={sigma})"),
                sides
                    .iter()
                    .map(|&side| Scene {
                        angle,
                        side,
                        sigma,
                        ..BASE
                    })
                    .collect(),
            ));
        }
    }
    for z in [0.3, 0.5, 0.75, 1.] {
        let high_noise = [5., 7.5, 10.].into_iter().filter(|_| z >= 0.75);
        for sigma in (4..=16).map(|i| f64::from(i) / 4.).chain(high_noise) {
            let sides = if sigma > 4. {
                [16, 24, 32, 48]
            } else {
                [12, 16, 24, 32]
            };
            for angle in [0, 30, 60, 75] {
                rows.push((
                    format!("{angle}° × 邊長 (Z={z}, σ={sigma})"),
                    sides
                        .map(|side| Scene {
                            angle,
                            side,
                            z,
                            sigma,
                        })
                        .to_vec(),
                ));
            }
        }
    }
    rows
}

fn gaussian(rng: &mut rng::SplitMix64) -> f64 {
    let mut uniform = || ((rng.next_u64() >> 12) as f64 + 0.5) / (1u64 << 52) as f64;
    (-2. * uniform().ln()).sqrt() * (std::f64::consts::TAU * uniform()).cos()
}

fn tilt(n: Point3, c: Point3) -> f64 {
    ((n.x * c.x + n.y * c.y + n.z * c.z).abs() / c.x.hypot(c.y).hypot(c.z))
        .clamp(0., 1.)
        .acos()
        .to_degrees()
}

#[derive(Default)]
struct Counts {
    raw: usize,
    passed: usize,
    blocked: usize,
    missing: usize,
    wrong: usize,
}

fn trial(scene: Scene, seed: u64, p: &Params, csv: &mut String, counts: &mut Counts) {
    let Scene {
        angle,
        side,
        z,
        sigma,
    } = scene;
    let (width, height) = (640, 480);
    let mut mask = Mask {
        width,
        height,
        data: vec![false; width * height],
    };
    let mut depth = DepthImage {
        width,
        height,
        data: vec![0.; width * height],
    };
    let theta = f64::from(angle).to_radians();
    let mut rng = rng::SplitMix64::new(seed);
    let mut c = Point3 {
        x: 0.,
        y: 0.,
        z: 0.,
    };
    for j in 0..side {
        for i in 0..side {
            let u = (width - side) / 2 + i;
            let v = (height - side) / 2 + j;
            let x = (u as f64 - K.cx) / K.fx;
            let y = (v as f64 - K.cy) / K.fy;
            let t = z / (1. + theta.tan() * x);
            assert!(t.is_finite() && t > 0., "invalid scene {scene:?}");
            c.x += x * t;
            c.y += y * t;
            c.z += t;
            mask.data[v * width + u] = true;
            depth.data[v * width + u] = (t + sigma * 0.001 * gaussian(&mut rng)) as f32;
        }
    }
    let area = (side * side) as f64;
    c.x /= area;
    c.y /= area;
    c.z /= area;
    let n = Point3 {
        x: -theta.sin(),
        y: 0.,
        z: -theta.cos(),
    };
    let (g, reason) = match compute(&mask, &depth, &K, p) {
        Ok(g) => (g, String::new()),
        Err(GeometryError::OutOfScope(reason)) => {
            counts.blocked += 1;
            let unrestricted = Params {
                min_valid_points: 1,
                min_centroid_z_m: f64::MIN_POSITIVE,
                max_centroid_z_m: f64::MAX,
                max_tilt_deg: 90.,
                max_plane_rmse_m: f64::MAX,
                min_mask_span_m: 0.0,
                min_mask_span_sigma: 0.0,
                ..p.clone()
            };
            (compute(&mask, &depth, &K, &unrestricted).unwrap(), reason)
        }
        Err(e) => panic!("{scene:?} seed {seed}: {e}"),
    };
    let a = g.centroid;
    let err = (a.x - c.x).hypot(a.y - c.y).hypot(a.z - c.z);
    write!(
        csv,
        "{angle},{side},{z},{sigma},{seed},{},{},{},{},{err},",
        c.z,
        tilt(n, c),
        g.points.len(),
        a.z
    )
    .unwrap();
    let accurate = err <= 0.005 * c.z.max(1.);
    let Some(plane) = g.plane else {
        if reason.is_empty() {
            counts.missing += 1;
            counts.wrong += usize::from(!accurate);
        }
        writeln!(csv, ",,,false,{reason},false,,,,,,").unwrap();
        return;
    };
    let b = plane.normal;
    let cross = b.y.hypot(n.z * b.x - n.x * b.z);
    let deg = cross.atan2(n.x * b.x + n.z * b.z).to_degrees();
    let ok = g.plane_status == PlaneStatus::Fitted
        && plane.d.is_finite()
        && plane.rmse_m.is_finite()
        && plane.inlier_ratio.is_finite()
        && plane.sigma_perp_m.is_finite()
        && plane.inlier_distance_m.is_finite()
        && plane.mask_span_m.is_finite()
        && deg <= 2.
        && accurate;
    counts.raw += usize::from(ok);
    if reason.is_empty() {
        counts.passed += usize::from(ok);
        counts.wrong += usize::from(!ok);
    }
    let ratio = if plane.sigma_perp_m > 0. {
        (plane.rmse_m / plane.sigma_perp_m).to_string()
    } else {
        String::new()
    };
    writeln!(
        csv,
        "{},{},{deg},{ok},{reason},{},{},{},{},{},{},{ratio}",
        tilt(b, a),
        plane.rmse_m,
        ok && reason.is_empty(),
        plane.sigma_perp_m,
        plane.inlier_distance_m,
        plane.inlier_count,
        plane.inlier_ratio,
        plane.mask_span_m
    )
    .unwrap();
}

fn main() {
    let mut args = env::args_os().skip(1).map(PathBuf::from);
    let tables = args.next().unwrap();
    let data = args.next().unwrap();
    fs::create_dir_all(&tables).unwrap();
    fs::create_dir_all(&data).unwrap();
    let p = params();
    let mut csv=String::from("row,angle,side,z,sigma,seed,true_z,true_tilt,points,centroid_z,error_m,tilt,rmse,deg,raw_ok,blocked_reason,passed,sigma_perp_m,inlier_distance_m,inlier_count,inlier_ratio,mask_span_m,rmse_over_sigma_perp\n");
    let mut table=String::from("| 條件 | 實測格點 | 原始通過次數 | 套用後可用格點 | 通過 / 總次數 | 跳過 | 缺平面 | 錯誤輸出 |\n|---|---|---|---|---:|---:|---:|---:|\n");
    for (row, (label, scenes)) in grid().into_iter().enumerate() {
        let mut counts = Counts::default();
        let mut tested = vec![];
        let mut usable = vec![];
        let mut raw = vec![];
        let mut total = 0;
        for scene in scenes {
            let value = match row {
                0 => scene.angle.to_string(),
                1 => (scene.side * scene.side).to_string(),
                2 => scene.z.to_string(),
                3 => scene.sigma.to_string(),
                _ => scene.side.to_string(),
            };
            let trials = if scene.sigma == 0. { 1 } else { 20 };
            let before = counts.passed;
            let original = counts.raw;
            for seed in 0..trials {
                write!(csv, "{},", row + 1).unwrap();
                trial(scene, seed, &p, &mut csv, &mut counts);
            }
            total += trials;
            raw.push((counts.raw - original).to_string());
            if (counts.passed - before) * 100 >= 95 * trials as usize {
                usable.push(value.clone());
            }
            tested.push(value);
        }
        if usable.is_empty() {
            usable.push("—".into());
        }
        writeln!(
            table,
            "| {label} | {} | {} | {} | {} / {total} | {} | {} | {} |",
            tested.join(" "),
            raw.join(" "),
            usable.join(" "),
            counts.passed,
            counts.blocked,
            counts.missing,
            counts.wrong
        )
        .unwrap();
    }
    fs::write(tables.join("table.md"), table).unwrap();
    fs::write(data.join("trials.csv"), csv).unwrap();
}
