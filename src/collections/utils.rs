/*
 * Magba is licensed under The 3-Clause BSD, see LICENSE.
 * Copyright 2025 Sira Pornsiriprasert <code@psira.me>
 */

use crate::base::{Float, Source};
use nalgebra::{Point3, Vector3};

/// Estimated work at which distributing a collection's direct children is
/// expected to repay Rayon scheduling and reduction overhead.
#[cfg(any(feature = "rayon", test))]
pub(crate) const COLLECTION_RAYON_THRESHOLD: usize = 40_000;

#[inline]
#[cfg(any(feature = "rayon", test))]
pub(crate) const fn use_outer_parallel(
    direct_child_count: usize,
    observer_count: usize,
    relative_complexity: usize,
) -> bool {
    direct_child_count > 1
        && observer_count.saturating_mul(relative_complexity) > COLLECTION_RAYON_THRESHOLD
}

pub(super) fn add_batch<T: Float>(sum: &mut [Vector3<T>], batch: &[Vector3<T>]) {
    for (total, value) in sum.iter_mut().zip(batch) {
        *total += value;
    }
}

pub(super) fn sum_batches<'a, T: Float, S: Source<T> + 'a>(
    mut sources: impl Iterator<Item = &'a S>,
    points: &[Point3<T>],
) -> Vec<Vector3<T>> {
    let Some(first) = sources.next() else {
        return vec![Vector3::zeros(); points.len()];
    };
    let mut sum = first.compute_B_batch(points);
    let Some(second) = sources.next() else {
        return sum;
    };
    let mut scratch = second.compute_B_batch(points);
    add_batch(&mut sum, &scratch);
    for source in sources {
        source.compute_B_batch_into(points, &mut scratch);
        add_batch(&mut sum, &scratch);
    }
    sum
}

macro_rules! impl_group_compute_B {
    () => {
        #[inline]
        fn compute_B(&self, point: Point3<T>) -> Vector3<T> {
            self.components().fold(Vector3::zeros(), |acc, source| {
                acc + source.compute_B(point)
            })
        }

        fn relative_complexity(&self) -> usize {
            self.components().fold(0usize, |complexity, source| {
                complexity.saturating_add(source.relative_complexity())
            })
        }

        #[inline]
        fn compute_B_batch(&self, points: &[Point3<T>]) -> Vec<Vector3<T>> {
            #[cfg(feature = "rayon")]
            {
                use rayon::prelude::*;

                let auto = crate::collections::utils::use_outer_parallel(
                    self.nodes.len(),
                    points.len(),
                    self.relative_complexity(),
                );

                #[cfg(feature = "threshold-calibration")]
                let use_parallel = crate::threshold_calibration::should_parallel_collection(
                    auto,
                    self.nodes.len() > 1,
                );
                #[cfg(not(feature = "threshold-calibration"))]
                let use_parallel = auto;

                if use_parallel {
                    // Bound the number of scratch buffers while retaining
                    // multiple tasks per worker for heterogeneous sources.
                    let chunk = self.nodes.len().div_ceil(2 * rayon::current_num_threads());
                    return self
                        .nodes
                        .par_chunks(chunk)
                        .map(|nodes| {
                            crate::collections::utils::sum_batches(
                                nodes.iter().map(|node| node.component()),
                                points,
                            )
                        })
                        .reduce_with(|mut sum, batch| {
                            crate::collections::utils::add_batch(&mut sum, &batch);
                            sum
                        })
                        .expect("parallel collections have multiple children");
                }
            }

            crate::collections::utils::sum_batches(self.components(), points)
        }
    };
}
pub(crate) use impl_group_compute_B;

pub(crate) fn write_tree<'a, I: 'a>(
    f: &mut core::fmt::Formatter<'_>,
    leafs: impl IntoIterator<Item = &'a I>,
    indent: &str,
    mut format_leaf: impl FnMut(&'a I, &mut core::fmt::Formatter<'_>, &str) -> core::fmt::Result,
) -> core::fmt::Result {
    let mut iter = leafs.into_iter().enumerate().peekable();

    while let Some((i, leaf)) = iter.next() {
        let is_last = iter.peek().is_none();
        let branch = if is_last { "└── " } else { "├── " };

        write!(f, " {}{}{}: ", indent, branch, i)?;

        let extension = if is_last { "    " } else { "│   " };
        let next_indent = format!("{}{}", indent, extension);

        // Delegate to the provided closure
        format_leaf(leaf, f, &next_indent)?;

        if !is_last {
            writeln!(f)?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn collection_threshold_is_strict_and_saturating() {
        assert!(!use_outer_parallel(2, COLLECTION_RAYON_THRESHOLD - 1, 1));
        assert!(!use_outer_parallel(2, COLLECTION_RAYON_THRESHOLD, 1));
        assert!(use_outer_parallel(2, COLLECTION_RAYON_THRESHOLD + 1, 1));
        assert!(use_outer_parallel(2, usize::MAX, usize::MAX));
    }

    #[test]
    fn collection_requires_multiple_direct_children() {
        assert!(!use_outer_parallel(0, usize::MAX, usize::MAX));
        assert!(!use_outer_parallel(1, usize::MAX, usize::MAX));
    }
}
