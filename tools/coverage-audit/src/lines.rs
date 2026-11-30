// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use anyhow::{Result, ensure};
use std::collections::BTreeMap;

pub type Region = [u64; 8];
type Position = (u64, u64);

#[derive(Default)]
struct Event {
    ends: Vec<usize>,
    starts: Vec<(usize, Position, u64)>,
}

/// LLVM counts a line with an entry segment or a mapped span carried from the previous line.
/// At coincident starts, outer regions open first and the innermost region supplies the count.
pub fn counts(regions: &[Region]) -> Result<[u64; 2]> {
    let mut events: BTreeMap<Position, Event> = BTreeMap::new();
    for (id, &[line, col, end, last, hits, file, expanded, kind]) in regions.iter().enumerate() {
        ensure!(
            file == 0
                && expanded == 0
                && kind == 0
                && line > 0
                && col > 0
                && (line, col) < (end, last),
            "expected an ordered single-file LLVM code region"
        );
        events
            .entry((line, col))
            .or_default()
            .starts
            .push((id, (end, last), hits));
        events.entry((end, last)).or_default().ends.push(id);
    }
    let mut active = Vec::<(usize, u64)>::new();
    let mut last_count = None;
    let mut last_entry = false;
    let mut lines: BTreeMap<u64, Vec<(Option<u64>, bool)>> = BTreeMap::new();
    for ((line, _), mut event) in events {
        active.retain(|(id, _)| !event.ends.contains(id));
        event
            .starts
            .sort_by_key(|&(_, end, _)| std::cmp::Reverse(end));
        let entry = !event.starts.is_empty();
        active.extend(event.starts.into_iter().map(|(id, _, hits)| (id, hits)));
        let count = active.last().map(|&(_, count)| count);
        if entry || count.is_none() || last_entry || last_count != count {
            lines.entry(line).or_default().push((count, entry));
        }
        last_count = count;
        last_entry = entry;
    }
    // Count intervening mapped lines arithmetically instead of expanding source spans.
    let (mut covered, mut total) = (0, 0);
    let mut previous_line = 0;
    let mut carried = None;
    for (line, segments) in lines {
        let gap = line - previous_line - 1;
        if let Some(count) = carried {
            total += gap;
            if count > 0 {
                covered += gap;
            }
        }
        let max = segments
            .iter()
            .filter_map(|&(n, entry)| entry.then_some(n).flatten())
            .chain(carried)
            .max();
        if let Some(count) = max {
            total += 1;
            covered += u64::from(count > 0);
        }
        carried = segments.last().unwrap().0;
        previous_line = line;
    }
    Ok([covered, total])
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wrapped_regions_share_lines_without_counting_unmapped_gaps() {
        let regions = [
            [1, 2, 4, 2, 1, 0, 0, 0],
            [1, 2, 2, 5, 0, 0, 0, 0],
            [3, 2, 3, 6, 0, 0, 0, 0],
            [7, 1, 7, 3, 0, 0, 0, 0],
        ];
        assert_eq!(counts(&regions).unwrap(), [2, 5]);
    }
    #[test]
    fn unsupported_expansion_or_reversed_span_is_refused() {
        assert!(counts(&[[1, 1, 2, 2, 0, 0, 1, 0]]).is_err());
        assert!(counts(&[[2, 2, 1, 1, 0, 0, 0, 0]]).is_err());
    }
}
