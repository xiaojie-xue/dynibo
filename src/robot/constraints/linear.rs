//! Reusable row-equilibrated LU with partial pivoting. Unlike Cholesky this
//! also handles the indefinite KKT system and nonsymmetric closure Jacobian.
use super::Model;
use crate::{Error, Result};

#[derive(Debug)]
pub(super) struct LinearSystem {
    lu: Vec<f64>,
    original: Vec<f64>,
    rhs: Vec<f64>,
    scale: Vec<f64>,
    swaps: Vec<usize>,
}
impl LinearSystem {
    pub fn new(n: usize) -> Self {
        Self {
            lu: vec![0.; n * n],
            original: vec![0.; n * n],
            rhs: vec![0.; n],
            scale: vec![0.; n],
            swaps: vec![0; n],
        }
    }

    pub fn factor(
        &mut self,
        operation: &'static str,
        entry: impl Fn(usize, usize) -> f64,
    ) -> Result<()> {
        let n = self.scale.len();
        let a = &mut self.lu;
        for i in 0..n {
            let mut max = 0.0_f64;
            for j in 0..n {
                let x = entry(i, j);
                if !x.is_finite() {
                    return Err(Error::NumericalFailure { operation });
                }
                max = max.max(x.abs());
                a[i * n + j] = x;
            }
            if max == 0. {
                return Err(Error::ConstraintSingular { operation });
            }
            self.scale[i] = max;
            for x in &mut a[i * n..(i + 1) * n] {
                *x /= max;
            }
        }
        self.original.copy_from_slice(a);
        for k in 0..n {
            let mut pivot = k;
            for i in k + 1..n {
                if a[i * n + k].abs() > a[pivot * n + k].abs() {
                    pivot = i;
                }
            }
            if a[pivot * n + k].abs() <= f64::EPSILON.sqrt() {
                return Err(Error::ConstraintSingular { operation });
            }
            self.swaps[k] = pivot;
            if pivot != k {
                for j in 0..n {
                    a.swap(k * n + j, pivot * n + j);
                }
            }
            for i in k + 1..n {
                a[i * n + k] /= a[k * n + k];
                for j in k + 1..n {
                    a[i * n + j] -= a[i * n + k] * a[k * n + j];
                }
            }
        }
        Model::validate_numerical_result(operation, a.iter())
    }

    pub fn solve(&mut self, b: &mut [f64]) -> Result<()> {
        let n = self.scale.len();
        debug_assert_eq!(n, b.len());
        for (x, s) in b.iter_mut().zip(&self.scale) {
            *x /= s;
        }
        self.rhs.copy_from_slice(b);
        for (k, &p) in self.swaps.iter().enumerate() {
            b.swap(k, p);
        }
        for i in 0..n {
            for j in 0..i {
                b[i] -= self.lu[i * n + j] * b[j];
            }
        }
        for i in (0..n).rev() {
            for j in i + 1..n {
                b[i] -= self.lu[i * n + j] * b[j];
            }
            b[i] /= self.lu[i * n + i];
        }
        Model::validate_numerical_result("constraint solve", b.iter())?;
        // Check backward error in the equilibrated system, before exposing
        // reactions or using the solution for a Newton step.
        let x_norm = b.iter().map(|x| x.abs()).fold(0., f64::max);
        for (row, &rhs) in self.original.chunks_exact(n).zip(&self.rhs) {
            let residual = row
                .iter()
                .zip(b.iter())
                .fold(-rhs, |r, (&a, &x)| a.mul_add(x, r));
            let scale = rhs.abs() + row.iter().map(|a| a.abs()).sum::<f64>() * x_norm;
            if !residual.is_finite()
                || !scale.is_finite()
                || residual.abs() > 128. * n as f64 * f64::EPSILON * scale
            {
                return Err(Error::NumericalFailure {
                    operation: "constraint solve residual",
                });
            }
        }
        Ok(())
    }
}
