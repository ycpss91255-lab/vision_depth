//! 3x3 symmetric eigen-decomposition (cyclic Jacobi), no external crates.

use crate::vec3::norm;
use crate::Point3;

/// Symmetric 3x3 matrix, stored full for simple Jacobi rotations.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Sym3 {
    pub(crate) a: [[f64; 3]; 3],
}

impl Sym3 {
    /// `self += v vᵀ`.
    pub(crate) fn add_outer(&mut self, v: Point3) {
        let v = [v.x, v.y, v.z];
        for (i, row) in self.a.iter_mut().enumerate() {
            for (j, e) in row.iter_mut().enumerate() {
                *e += v[i] * v[j];
            }
        }
    }
}

/// Maximum number of Jacobi sweeps; a 3x3 matrix converges in far fewer.
const MAX_SWEEPS: usize = 50;

/// Result of [`eigen`].
#[derive(Debug, Clone, Copy)]
pub(crate) struct SymEigen {
    /// All three eigenvalues, ascending.
    pub(crate) values: [f64; 3],
    /// Unit eigenvector of `values[0]` (the smallest).
    pub(crate) smallest_vector: Point3,
}

/// Eigenvalues of the symmetric matrix `m` and the unit eigenvector of the
/// smallest one.
pub(crate) fn eigen(m: &Sym3) -> SymEigen {
    let mut a = m.a;
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _sweep in 0..MAX_SWEEPS {
        let off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
        if off == 0.0 {
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q] == 0.0 {
                continue;
            }
            // Rotation angle that zeroes a[p][q] (Numerical Recipes form).
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            // a <- Jᵀ a J
            for row in a.iter_mut() {
                let akp = row[p];
                let akq = row[q];
                row[p] = c * akp - s * akq;
                row[q] = s * akp + c * akq;
            }
            for k in 0..3 {
                let apk = a[p][k];
                let aqk = a[q][k];
                a[p][k] = c * apk - s * aqk;
                a[q][k] = s * apk + c * aqk;
            }
            // v <- v J (columns are eigenvectors)
            for row in v.iter_mut() {
                let vp = row[p];
                let vq = row[q];
                row[p] = c * vp - s * vq;
                row[q] = s * vp + c * vq;
            }
        }
    }
    // `a` is now (numerically) diagonal: pick the smallest eigenvalue's column.
    let mut k = 0;
    for i in 1..3 {
        if a[i][i] < a[k][k] {
            k = i;
        }
    }
    let n = Point3 {
        x: v[0][k],
        y: v[1][k],
        z: v[2][k],
    };
    let len = norm(n);
    let mut values = [a[0][0], a[1][1], a[2][2]];
    values.sort_by(f64::total_cmp);
    SymEigen {
        values,
        smallest_vector: Point3 {
            x: n.x / len,
            y: n.y / len,
            z: n.z / len,
        },
    }
}
