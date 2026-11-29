// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Summarize matched warehouse stage traces, checking the population, gates and public clocks.
use plotters::prelude::*;
use serde::Deserialize;
use serde_json::{Value, json};
use std::{error::Error, fs, path::Path};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

const COLUMNS: [&str; 10] = [
    "total_ns",
    "four_gates_ns",
    "native_ns",
    "body_ns",
    "model_local_ns",
    "attachments_ns",
    "imu_ns",
    "sparse_reads_and_assertions_ns",
    "dense_read_ns",
    "ecs_step_ns",
];
#[derive(Deserialize)]
struct Run {
    decks: u64,
    step_ns: u64,
    warmup: u64,
    poses: u64,
    twists: u64,
    calls: u64,
    swept: bool,
    transitions: Vec<(u64, usize, bool)>,
    sample_columns: Vec<String>,
    samples: Vec<[u64; 10]>,
}
fn quantile(sorted: &[u64], p: usize) -> u64 {
    sorted[(sorted.len() * p).div_ceil(100) - 1]
}
fn stats(mut v: Vec<u64>) -> Value {
    v.sort_unstable();
    json!({"p50": quantile(&v,50), "p95":quantile(&v,95), "p99":quantile(&v,99)})
}
fn summarize(folder: &Path, layout: &str) -> Result<Value> {
    let mut rows = Vec::new();
    for trial in 1..=3 {
        let p = folder.join(format!("{layout}-{trial}.json"));
        let run: Run = serde_json::from_slice(&fs::read(&p)?)?;
        if !run.swept
            || run.decks != 100_000
            || run.poses != 400_002
            || run.twists != 100_000
            || run.step_ns != 10_000_000
            || run.warmup != 20
            || run.samples.len() != 160
            || run.calls != 180
            || run.sample_columns != COLUMNS
            || run.transitions != [(1, 1, true), (61, 0, true), (141, 1, false)]
        {
            return Err(format!(
                "incompatible warehouse, clocks or sensor sequence in {}",
                p.display()
            )
            .into());
        }
        for r in &run.samples {
            let stages: u128 = r[1..=6].iter().map(|&x| u128::from(x)).sum();
            let outer_reads = u128::from(r[7]) + u128::from(r[8]);
            if r[0] == 0
                || (layout == "sparse") != (r[8] == 0)
                || stages > u128::from(r[9])
                || u128::from(r[9]) + outer_reads > u128::from(r[0])
            {
                return Err(format!("invalid nested timers in {}", p.display()).into());
            }
        }
        rows.extend(run.samples);
    }
    let mut timing = serde_json::Map::new();
    for (i, column) in COLUMNS.iter().enumerate() {
        timing.insert(
            column.to_string(),
            stats(rows.iter().map(|r| r[i]).collect()),
        );
    }
    let mut shares: Vec<f64> = rows
        .iter()
        .map(|r| 100. * r[3..=5].iter().sum::<u64>() as f64 / r[0] as f64)
        .collect();
    shares.sort_by(f64::total_cmp);
    let combined = stats(rows.iter().map(|r| r[3..=5].iter().sum()).collect());
    Ok(
        json!({"samples":rows.len(),"stage_ns":timing,"combined_publication_ns":combined,
        "median_publication_share_percent":shares[shares.len().div_ceil(2)-1]}),
    )
}

fn chart(path: &Path, runs: &[Value; 2]) -> Result<()> {
    let page = SVGBackend::new(path, (840, 390)).into_drawing_area();
    page.fill(&WHITE)?;
    let groups = [
        ("Whole observed tick", "total_ns"),
        ("Dense public reads", "dense_read_ns"),
        ("Attached world poses", "attachments_ns"),
        ("Model & local poses", "model_local_ns"),
        ("Link states", "body_ns"),
    ];
    let median = |r: &Value, field: &str| {
        r["stage_ns"][field]["p50"]
            .as_u64()
            .expect("summarized stage") as f64
            / 1e6
    };
    let end = runs
        .iter()
        .map(|r| median(r, "total_ns"))
        .fold(0., f64::max)
        * 1.23;
    let mut c = ChartBuilder::on(&page)
        .caption(
            "100,000 moving decks · median wall time",
            ("sans-serif", 24),
        )
        .margin(16)
        .x_label_area_size(48)
        .y_label_area_size(155)
        .build_cartesian_2d(0.0..end, -0.5..4.5)?;
    c.configure_mesh()
        .disable_y_mesh()
        .y_labels(5)
        .y_label_formatter(&|n: &f64| groups[n.round().clamp(0., 4.) as usize].0.to_string())
        .x_desc("Measured wall time per 10 ms tick (ms)")
        .draw()?;
    let colors = [RGBColor(35, 113, 148), RGBColor(206, 113, 36)];
    for (i, run) in runs.iter().enumerate() {
        let offset = if i == 0 { 0.17 } else { -0.17 };
        c.draw_series(groups.iter().enumerate().map(|(j, (_, key))| {
            let y = j as f64 + offset;
            Rectangle::new(
                [(0., y - 0.13), (median(run, key), y + 0.13)],
                colors[i].filled(),
            )
        }))?
        .label(["Sparse reader", "Full reader"][i])
        .legend(move |(x, y)| Rectangle::new([(x, y - 4), (x + 15, y + 4)], colors[i].filled()));
    }
    c.configure_series_labels()
        .position(SeriesLabelPosition::UpperRight)
        .background_style(WHITE.mix(0.95))
        .draw()?;
    page.present()?;
    Ok(())
}
fn main() -> Result<()> {
    let args = std::env::args_os().skip(1).collect::<Vec<_>>();
    let [input, svg] = args.as_slice() else {
        return Err("usage: warehouse_publication_cost TIMING_DIRECTORY OUTPUT.svg".into());
    };
    let runs = [
        summarize(Path::new(input), "sparse")?,
        summarize(Path::new(input), "full")?,
    ];
    chart(Path::new(svg), &runs)?;
    println!(
        "{}",
        serde_json::to_string_pretty(&json!({"sparse":runs[0],"full":runs[1]}))?
    );
    Ok(())
}
